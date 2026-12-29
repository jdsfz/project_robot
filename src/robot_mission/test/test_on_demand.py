"""No live network. Optional real EXAONE test uses loopback and injected link states."""
import os
import threading
import time

import pytest

from robot_mission import onboard_inference as oi


WAIT = dict(phase='operator_wait', mission_id='m1', cctv_ok=True, at_base=False,
            advice_allowed=True)


def tick(judge, online=False, **changes):
    return judge.update(dict(WAIT, **changes), simulated_internet=online, api_enabled=False)


def test_gate_and_cancellation(monkeypatch):
    calls = []
    started = threading.Event()

    def ask(facts, call):
        calls.append(call)
        started.set()
        while not call.aborted:
            time.sleep(.005)
        return 'hold', 'stale'

    judge = oi.OnboardInference(environ={}, probe=lambda: False, local=ask)
    try:
        tick(judge)
        assert judge.local_requests == 0
        monkeypatch.setattr(oi, 'WAIT_SEC', 0)
        for change in [dict(online=True), dict(phase='moving'), dict(at_base=True),
                       dict(mission_id=''), dict(advice_allowed=False), dict(at_base=None)]:
            tick(judge, **change)
        assert judge.local_requests == 0
        tick(judge)
        assert started.wait(1)
        assert tick(judge, online=True)['local'] == 'unavailable'
        assert calls[0].aborted
        for _ in range(20):
            assert tick(judge)['local'] == 'unavailable'
        assert judge.local_requests == 1
    finally:
        judge.close()


@pytest.mark.parametrize('reply', ['{"choice":"proceed"}', '{"choice":"B"}', '{}'])
def test_invalid_advice(monkeypatch, reply):
    monkeypatch.setattr(oi, 'local_completion', lambda *a, **kw: reply)
    with pytest.raises(oi._Failed):
        oi.operator_advice(WAIT, None, 18081)


def test_no_failure_loop(monkeypatch):
    monkeypatch.setattr(oi, 'WAIT_SEC', 0)
    monkeypatch.setattr(oi, 'LOCAL_GAP_SEC', .001)
    calls = []

    def fail(*_):
        calls.append(1)
        raise OSError

    judge = oi.OnboardInference(environ={}, probe=lambda: False, local=fail)
    try:
        for _ in range(30):
            assert tick(judge)['local'] == 'unavailable'
            time.sleep(.005)
        assert calls == [1]
    finally:
        judge.close()


@pytest.mark.skipif(os.getenv('TEST_REAL_EXAONE') != '1', reason='optional local GGUF')
def test_real_lifecycle(monkeypatch):
    from robot_mission import local_process
    children = []
    popen = local_process.subprocess.Popen

    def observe(*args, **kw):
        assert 'ANTHROPIC_API_KEY' not in kw['env']
        children.append(popen(*args, **kw))
        return children[-1]

    monkeypatch.setattr(local_process.subprocess, 'Popen', observe)
    judge = oi.OnboardInference(probe=lambda: False)
    try:
        for change in [dict(online=True), dict(phase='moving'), dict(at_base=True)]:
            tick(judge, **change)
        assert not children and not judge.local_requests
        print('Online / offline moving / at base   starts = 0')
        for i in range(5):
            start = time.monotonic()
            while time.monotonic() - start < 21:
                out = tick(judge, mission_id=str(i), cctv_ok=i % 2 == 0)
                if i == 4 and len(children) == 5:
                    tick(judge, online=True)
                    judge.close()
                    break
                if judge._local.done and out['local'] == 'unavailable':
                    print('failure', out['local_reason'])
                    break
                if out['local'] == 'hold':
                    break
                time.sleep(.02)
            assert len(children) == i+1 and children[-1].poll() is not None, out
            if i < 4:
                assert out['local'] == 'hold', out
                for _ in range(10):
                    tick(judge, mission_id=str(i), cctv_ok=i % 2 == 0)
                assert judge.local_requests == i+1
            print('mission', i, 'pid', children[-1].pid, 'reaped after',
                  round(time.monotonic()-start, 2), 's incl debounce',
                  out['local_reason'] if i < 4 else 'cancel on recovery')
    finally:
        judge.close()


def test_rule_decision_independent_of_advice(monkeypatch):
    from robot_mission import onboard_control as oc
    from unittest.mock import Mock

    monkeypatch.setattr(oi, 'WAIT_SEC', 0)
    judge = oi.OnboardInference(environ={}, probe=lambda: False,
                                local=lambda *_: ('hold', 'operator checklist'))
    monkeypatch.setattr(judge._net, 'ok', lambda: False)
    control = oc.OnboardControl(judge, Mock(), base_xy=(0, 0), start_mono=0)
    try:
        def update(i, *, xy=(2, 1), allowed=True):
            return control.update((20+i)*oc.SEC, mission_id='one', phase='operator_wait',
                                  robot_xy=xy, advice_allowed=allowed)

        first = update(0)
        update(1, allowed=False)
        update(2, xy=None)
        update(3, xy=(0, 0))
        assert judge.local_requests == 0
        for i in range(4, 104):
            event = update(i)
            if event['local'] == 'hold':
                break
            time.sleep(.005)
        assert judge.local_requests == 1 and event['local_reason'] == 'operator checklist'
        assert first['action'] == event['action'] == 'return_base'
        assert control.lost == oc.INTERNET_LOST
    finally:
        control.close()
