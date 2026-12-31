"""Advisory scenarios never access network, devices or models in these tests."""
import json
import signal
from types import SimpleNamespace

import pytest
import sync_advice as sync


class Fake:
    local_requests = 0
    closed = False

    def update(self, context, *, simulated_internet, api_enabled):
        assert context['stopped'] and context['cctv_ok'] is False
        assert simulated_internet is api_enabled
        if api_enabled:
            assert context['at_base'] and not context['mission_id'] and context['phase'] == 'none'
            return dict(api='hold', api_reason='CCTV 입력이 없어 대기')
        assert not context['at_base'] and context['mission_id'] and context['advice_allowed']
        assert context['phase'] == 'operator_wait'
        self.local_requests += 1
        return dict(local='hold', local_reason='인터넷과 CCTV 입력 확인 필요')

    def close(self):
        self.closed = True


def test_explicit_advice(monkeypatch, capsys):
    judge = Fake()
    original = sync.local_process.subprocess
    monkeypatch.setattr(sync.ai, 'pi_inference', lambda: judge)
    with pytest.raises(SystemExit):
        sync.main([])
    assert sync.main(['--api', '--local']) == 0
    records = [json.loads(line) for line in capsys.readouterr().out.splitlines()]
    assert [r['model'] for r in records] == ['api', 'local']
    assert all(r['passed'] and r['simulated_inputs'] and not r['motion_output'] for r in records)
    assert judge.closed and sync.local_process.subprocess is original


@pytest.mark.parametrize('verdict,reason', [
    ('unavailable', 'API 중계 키 없음'), ('hold', '대상 후보가 없어 대기'),
    ('unavailable', '판단을 기다리는 중')])
def test_no_false_model_success(verdict, reason):
    judge = SimpleNamespace(local_requests=0, update=lambda *a, **k: dict(api=verdict, api_reason=reason))
    clock = iter([0., .1, 20.])
    result = sync.check(judge, 'api', clock=lambda: next(clock), sleep=lambda _: None)
    assert not result['passed']
    assert result['accepted_model_response'] == (verdict != 'unavailable')


def test_trial_cleanup_never_escalates():
    events = []
    child = SimpleNamespace(pid=1, send_signal=events.append, wait=lambda: events.append('wait'))
    sync._TrialServer.terminate(child)
    sync._TrialServer.kill(child)
    assert events == [signal.SIGINT, 'wait']
