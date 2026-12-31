from html.parser import HTMLParser
import json
import re

import pytest
from sync_dashboard import publish


def result(directory):
    """Published payload, checking that data.js and index.html carry the same one."""
    publish(directory)
    script = (directory/'data.js').read_text(encoding='utf-8')
    data = script.removeprefix('window.syncUpdate(').removesuffix(');\n')
    assert script == f'window.syncUpdate({data});\n'
    page = (directory/'index.html').read_text(encoding='utf-8')
    assert f'window.syncUpdate({data});' in page and '__DATA__' not in page
    assert {p.name for p in directory.iterdir()} <= {
        'data.js', 'index.html', 'trace.jsonl', 'advice.jsonl', 'run.log'}
    return json.loads(data)


def trace(directory, *rows, tail=''):
    text = ''.join(json.dumps(row) + '\n' for row in rows)
    (directory/'trace.jsonl').write_text(text + tail, encoding='utf-8')


def row(seq, phase='forward', **extra):
    return dict(seq=seq, phase=phase, x=seq/10, y=0., **extra)


def test_waiting(tmp_path):
    directory = tmp_path/'new'
    empty = dict(row=dict(peak_speed=None), path=[], advice={}, updated=None)
    assert result(directory) == empty
    trace(directory, tail='[INFO] launch started\n')
    assert result(directory) == empty


def test_partial_trace_keeps_last_complete_row(tmp_path):
    no_pose = dict(seq=2, phase='forward', x=None, y=0., odom=[None, 0.])
    trace(tmp_path, row(0, 'ready'), row(1, odom=[.03, -.04, 9.]), no_pose, dict(seq=3),
          tail='[INFO] ROS message\n{"seq":4,"phase":"stop","x":NaN,"y":0}\n{"seq":5,"pha')
    data = result(tmp_path)
    assert data['row'] == dict(no_pose, peak_speed=pytest.approx(.05))
    assert data['path'] == [[0., 0.], [.1, 0.]]
    assert data['updated'] == int((tmp_path/'trace.jsonl').stat().st_mtime*1000)


def test_huge_integer_is_ignored(tmp_path):
    trace(tmp_path, dict(row(1), x=int('9'*400)), row(2))
    data = result(tmp_path)
    assert data['row'] == dict(row(2), peak_speed=None)
    assert data['path'] == [[.2, 0.]]


@pytest.mark.parametrize('error, fault', [
    ('RuntimeError: HIL temperature', 'Pi 온도 보호 작동'),
    ('TimeoutError: peer', '통신 기한 초과'),
    ('Traceback (most recent call last)', '시험 오류 · 실행 로그 확인')])
def test_fault_before_completion(tmp_path, error, fault):
    (tmp_path/'run.log').write_text(error)
    trace(tmp_path, row(1))
    assert result(tmp_path)['row']['fault'] == fault


@pytest.mark.parametrize('log, fault', [
    ('[INFO] process has finished cleanly\n', None),
    ('[ERROR] process has died\n', '종료 확인 실패 · 실행 로그 확인'),
    ('RuntimeError: HIL temperature\n', '종료 확인 실패 · 실행 로그 확인'),
    ('TimeoutError: clock/odom stalled\n', '종료 확인 실패 · 실행 로그 확인'),
    ('Traceback (most recent call last):\n'
     'TimeoutError: peer shutdown unconfirmed, local PID 123\n', '종료 확인 실패 · 실행 로그 확인')])
def test_fault_after_completion(tmp_path, log, fault):
    trace(tmp_path, row(1), row(2, 'finish', done=True))
    assert 'fault' not in result(tmp_path)['row']
    (tmp_path/'run.log').write_text(log)
    data = result(tmp_path)['row']
    assert data['done'] is True and data.get('fault') == fault


def test_original_fault_is_kept_after_completion(tmp_path):
    trace(tmp_path, row(1), row(2, 'fault', done=True, fault='battery'))
    (tmp_path/'run.log').write_text('RuntimeError: battery\n')
    assert result(tmp_path)['row']['fault'] == 'battery'


def test_completed_trace_and_latest_advice(tmp_path):
    trace(tmp_path, row(1, odom=[.06, 0., 0.]), row(2, 'finish', done=True, odom=[0., 0., 0.]))
    old, new = (dict(model='api', reason=text) for text in ('old', '</script>'))
    (tmp_path/'advice.jsonl').write_text(
        '\n'.join(map(json.dumps, (old, new, dict(model='other')))))
    data = result(tmp_path)
    assert data['row']['done'] is True and data['path'] == [[.1, 0.], [.2, 0.]]
    assert data['row']['peak_speed'] == .06
    assert data['advice'] == dict(api=new)
    assert '</script>' not in (tmp_path/'data.js').read_text()


def test_html_ids(tmp_path):
    publish(tmp_path)
    page = (tmp_path/'index.html').read_text(encoding='utf-8')
    ids = []

    class Parser(HTMLParser):
        def handle_starttag(self, tag, attrs):
            ids.extend(value for key, value in attrs if key == 'id')

    Parser().feed(page)
    assert len(ids) == len(set(ids))
    assert {'speed', 'dx', 'dy', 'peakSpeed'} <= set(ids)
    assert set(re.findall(r"\b(?:el|set)\('(\w+)'", page)) <= set(ids)
