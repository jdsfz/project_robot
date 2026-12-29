"""Adversarial opinions, out-of-order messages and the on-demand model gate."""
import json
import threading
import time

import pytest

from robot_mission import onboard_inference as oi

STATE = dict(internet_ok=True, cctv_ok=True, at_base=False, has_mission=True,
             has_candidate=True, phase='moving')
WAIT = dict(phase='operator_wait', mission_id='m', cctv_ok=True, at_base=False,
            advice_allowed=True)


@pytest.mark.parametrize('phase', [
    'cancelling', 'halting', 'operator_wait', 'failed', 'await_stop', 'unknown', 'none'])
def test_blocked_missions_never_get_proceed(phase):
    facts = dict(STATE, phase=phase)
    assert oi.expected_choice(facts) == 'hold_uncertain'
    for name in ('proceed_candidate', 'proceed_mission'):
        with pytest.raises(oi._Failed):
            oi._choice(json.dumps({'choice': name}), facts)


@pytest.mark.parametrize('phase', ['pending', 'sent', 'moving', 'loading', 'receipt'])
def test_current_mission_beats_new_candidate(phase):
    facts = dict(STATE, phase=phase)
    assert oi.expected_choice(facts) == 'proceed_mission'
    with pytest.raises(oi._Failed):
        oi._choice('{"choice":"proceed_candidate"}', facts)


@pytest.mark.parametrize('raw', ['{"choice":"A","choice":"B"}', '{"choice":"A"}',
                                 '{"choice":"B","command":"go"}', '[]', '{"choice":2}',
                                 '{"choice":"return_base"}', '{"choice":"proceed"}', ''])
def test_reject_local_advice_when_both_links_lost(monkeypatch, raw):
    monkeypatch.setattr(oi, 'local_completion', lambda *args, **kw: raw)
    with pytest.raises(oi._Failed):
        oi.operator_advice(dict(WAIT, cctv_ok=False), None, 0)


def test_duplicate_choice_in_api_answer():
    with pytest.raises(oi._Failed):
        oi._choice('{"choice":"hold_uncertain","choice":"proceed_mission"}', STATE)


@pytest.mark.parametrize('camera', [False, True])
def test_return_without_model_even_if_advice_flag_is_stuck(monkeypatch, camera):
    monkeypatch.setattr(oi, 'WAIT_SEC', 0)
    calls = []
    judge = oi.OnboardInference(environ={}, probe=lambda: False,
                                local=lambda *_: calls.append(True))
    try:
        for phase in ('cancelling', 'await_stop', 'pending', 'sent', 'moving', 'halting'):
            for online in (False, True, False):
                out = judge.update(dict(WAIT, phase=phase, cctv_ok=camera),
                                   simulated_internet=online, api_enabled=False)
                assert out['local'] == oi.UNAVAILABLE
        assert not calls and judge.local_requests == 0
    finally:
        judge.close()


@pytest.mark.parametrize('change', [dict(cctv_ok=False), dict(phase='moving'),
                                    dict(at_base=True), dict(advice_allowed=False)])
def test_late_local_response_discarded(monkeypatch, change):
    monkeypatch.setattr(oi, 'WAIT_SEC', 0)
    gate, started = threading.Event(), threading.Event()

    def ask(facts, call):
        started.set()
        gate.wait(1)
        return 'hold', 'obsolete'

    judge = oi.OnboardInference(environ={}, probe=lambda: False, local=ask)
    try:
        judge.update(WAIT, simulated_internet=False)
        assert started.wait(1)
        judge.update(WAIT | change, simulated_internet=False)
        gate.set()
        deadline = time.monotonic() + 1
        while judge._local._call is not None:
            assert time.monotonic() < deadline
            time.sleep(.001)
        assert judge.update(WAIT, simulated_internet=False)['local'] == oi.UNAVAILABLE
        assert judge.local_requests == 1
    finally:
        gate.set()
        judge.close()
