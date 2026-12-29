"""C 진단 도구의 입력 보존, 상태 구분, 출력 필드 검증. ROS 연결 없이 실행한다."""
import json
from pathlib import Path
import sys

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parent))

from p1_diagnostic import summarize  # noqa: E402


def write_log(path, *rows):
    log = path / 'events.jsonl'
    log.write_text(''.join(json.dumps(row) + '\n' for row in rows), encoding='utf-8')
    return log


def test_delayed_receipt_and_recovery_are_separate(tmp_path):
    write_log(tmp_path, {
        'sim': 56.248, 'mid': 'm1', 'phase': 'receipt', 'event': 'stale_blocked',
        'decision': {'mission_id': 'm1', 'api': 'unavailable', 'internet_ok': True,
                     'camera': 'stale', 'action': 'hold', 'local_requests': 0},
        'refusal': 'refused: input_lost', 'battery': {'mode': 'ready', 'level': 0.98},
    }, {
        'sim': 56.445, 'mid': 'm1', 'phase': 'receipt', 'event': 'restored',
        'decision': {'mission_id': 'm1', 'api': 'unavailable', 'internet_ok': True,
                     'camera': 'ok', 'action': 'proceed', 'local_requests': 0},
        'battery': {'mode': 'ready', 'level': 0.98},
    })
    report = summarize(tmp_path)
    assert report['samples'] == 2
    assert report['mission_ids'] == ['m1']
    assert isinstance(report['warnings'], list)
    blocked, restored = report['timeline']
    assert (blocked['sim'], blocked['phase'], blocked['camera']) == (56.248, 'receipt', 'stale')
    assert (blocked['api'], blocked['action']) == ('unavailable', 'hold')
    assert blocked['refusal'] == 'refused: input_lost'
    assert blocked['battery'] == 'ready'
    assert blocked['local_requests'] == 0
    assert (restored['sim'], restored['camera'], restored['action']) == (56.445, 'ok', 'proceed')
    assert restored['refusal'] is None


def test_no_sample_yet_is_not_zero_or_a_healthy_status(tmp_path):
    write_log(tmp_path, {'event': 'sample', 'sim': 0.0, 'mid': None, 'decision': {}})
    report = summarize(tmp_path)
    assert report['mission_ids'] == []
    first, = report['timeline']
    assert first['sim'] == 0.0
    for key in ('phase', 'camera', 'api', 'action', 'refusal', 'battery', 'local_requests'):
        assert first[key] is None


def test_read_only_and_private_fields_not_exported(tmp_path):
    log = write_log(tmp_path, {
        'event': 'sample', 'sim': 3.0, 'mid': 'm1', 'phase': 'moving',
        'token': 'private-token-value',
        'decision': {'mission_id': 'm1', 'api_key': 'private-api-value',
                     'headers': {'Authorization': 'private-header-value'}},
        'battery': {'mode': 'ready', 'secret': 'private-battery-value'},
    })
    before = (log.read_bytes(), log.stat().st_mtime_ns)
    output = json.dumps(summarize(tmp_path))
    assert 'private-' not in output
    assert (log.read_bytes(), log.stat().st_mtime_ns) == before
    assert list(tmp_path.iterdir()) == [log]


@pytest.mark.parametrize('raw', ['', '   \n', '{', '{"sim": 1}\n{"api_key":"private-value"'])
def test_invalid_input_raises_without_modifying_log(tmp_path, raw):
    log = tmp_path / 'events.jsonl'
    log.write_text(raw, encoding='utf-8')
    with pytest.raises(ValueError) as exc:
        summarize(tmp_path)
    assert 'private-value' not in str(exc.value)
    assert log.read_text(encoding='utf-8') == raw


def test_no_completion_without_terminal_marker_or_database(tmp_path):
    from p1_diagnostic import diagnose
    write_log(tmp_path, {'sim': 10, 'event': 'sample', 'phase': 'completed', 'decision': {}})
    data = diagnose(tmp_path)
    assert data['outcome'] == '미확인' and data['trial_exit'] is None
    assert '종료 시점 기록 없음' in data['warnings']
    (tmp_path / 'result').write_text('130')
    assert diagnose(tmp_path)['outcome'] == '시험 중단'


def test_snapshot_does_not_replace_existing_file(tmp_path):
    pytest.importorskip('PyQt5')
    from p1_snapshot import render
    from p1_diagnostic import diagnose
    write_log(tmp_path, {'sim': 12, 'event': 'timeout', 'decision': {}})
    image = tmp_path / 'diagnostic.png'
    report = diagnose(tmp_path)
    render(report, image, 'timeout')
    assert image.read_bytes().startswith(b'\x89PNG')
    with pytest.raises(FileExistsError):
        render(report, image)


def test_json_survives_renderer_failure(monkeypatch, tmp_path, capsys):
    import p1_diagnostic
    from types import SimpleNamespace

    def fail(*args):
        raise OSError('render failed')

    monkeypatch.setitem(sys.modules, 'p1_snapshot', SimpleNamespace(render=fail))
    monkeypatch.setattr(sys, 'argv', ['diag', str(tmp_path), '--png', 'unused.png'])
    monkeypatch.setattr(p1_diagnostic, 'diagnose', lambda _: {'outcome': '미확인'})
    with pytest.raises(OSError, match='render failed'):
        p1_diagnostic.main()
    assert json.loads(capsys.readouterr().out) == {'outcome': '미확인'}
