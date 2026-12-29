from unittest.mock import Mock

from robot_mission import p0_runtime


def context():
    return dict(mission_id='', candidate_id='cctv/a/1', at_base=True, cctv_ok=True)


def test_offline_default_and_distinct_faults(monkeypatch):
    def unexpected(*args, **kwargs):
        raise AssertionError('network worker')

    monkeypatch.setattr(p0_runtime.inference, 'OnboardInference', unexpected)
    sim = p0_runtime.Simulation()
    assert sim.update(context())['api'] == 'proceed'
    sim.api_up = False
    degraded = sim.update(context())
    assert degraded['internet_ok'] and degraded['api'] == 'unavailable'
    assert degraded['local'] == 'proceed'
    sim.internet = False
    assert sim.update(context())['local'] == 'hold'
    assert sim.update(dict(context(), at_base=False))['local'] == 'return_base'
    sim.local_up = False
    assert sim.update(context())['local'] == 'unavailable'


def test_silence_cancels_once_and_disables_dispatch():
    sim = p0_runtime.Simulation()
    bridge = Mock()
    assert not sim.link_ok(0)
    sim.link(True, 0)
    assert sim.link_ok(p0_runtime.NS - 1)
    sim.check_link(bridge, 123, p0_runtime.NS)
    sim.check_link(bridge, 124, p0_runtime.NS + 1)
    assert not sim.link_ok(p0_runtime.NS + 1)
    bridge.auto_off.assert_called_once_with(123, p0_runtime.NS)
    bridge.cancel.assert_called_once_with(123, p0_runtime.NS)


def test_local_llm_uses_only_actual_responses(monkeypatch):
    import time
    calls = []

    def ask(facts, call, port, *, actions):
        assert actions
        calls.append((facts, port))
        return '{"choice":"proceed"}'

    monkeypatch.setattr(p0_runtime.inference, 'local_completion', ask)
    monkeypatch.setenv('ONBOARD_LOCAL_PORT', '18090')
    monkeypatch.setenv('ANTHROPIC_API_KEY', 'must-not-be-read')
    sim = p0_runtime.Simulation(local_llm=True)
    try:
        deadline = time.monotonic() + 2
        while time.monotonic() < deadline:
            result = sim.update(context())
            assert result['api'] == 'unavailable'
            if result['local'] == 'proceed':
                break
            time.sleep(.01)
        assert result['local'] == 'proceed'
        assert calls[0][1] == 18090
        assert sim.last_local['verdict'] == 'proceed'
        sim.internet = False
        switched = sim.update(dict(context(), at_base=False))
        assert switched['local'] == 'unavailable'
        assert switched['internet_ok'] is False
    finally:
        sim.close()


def test_disagreeing_model_cannot_override_offline_return(monkeypatch):
    import pytest
    monkeypatch.setattr(p0_runtime.inference, 'local_completion',
                        lambda *a, **kw: '{"choice":"proceed"}')
    sim = p0_runtime.Simulation(local_llm=True)
    try:
        with pytest.raises(p0_runtime.inference._Failed):
            sim._local(dict(internet_ok=False, at_base=False), Mock(aborted=False))
        assert sim.last_local is None
    finally:
        sim.close()
