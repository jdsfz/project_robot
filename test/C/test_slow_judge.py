"""느린 시뮬 비교 판정 시험 (slow_judge.py). ROS 없이 돈다."""

import json
import pathlib
import sys

import pytest

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))

import slow_judge as sj  # noqa: E402

DONE = {'phase': 'receipt', 'reason': '', 'recovering': False}
HALT = {'phase': 'halting', 'reason': 'input_lost', 'recovering': False}
SLOW = {'kind': 'tick_cause', 'to': 'slow_receipt', 'receipt_limit_ms': 2000.0}
LOST = {'kind': 'mission_reason', 'reason': 'input_lost', 'receipt_cause': 'no_receipt',
        'last_status': 'CAMERA_OK', 'age_ms': 1096.6, 'age_ros_ms': 160.0,
        'receipt_limit_ms': 1000.0}


def run(arm, gap=1.33, status=1, rtf=0.17, final=DONE, events=(SLOW,)):
    frames = [(i * gap, status) for i in range(8)] + [(11 + i * 0.2, 1) for i in range(20)]
    return sj.judge(arm, frames=frames, start=0.0, slow_end=10.0, end=15.0, rtf=rtf,
                    final=final, events=list(events))[0]


def test_demo_limit_rides_through():
    assert run('demo') == 0
    assert run('demo', final=HALT, events=(SLOW, LOST | {'receipt_limit_ms': 2000.0})) == 1


@pytest.mark.parametrize('kw', [
    {'gap': 0.3}, {'gap': 2.1}, {'status': 2}, {'rtf': 0.9}, {'rtf': None}, {'events': ()},
    {'events': (SLOW | {'receipt_limit_ms': 1000.0},)}])
def test_demo_without_the_stress_proves_nothing(kw):
    assert run('demo', **kw) == 2


def test_strict_limit_halts_on_the_receipt_gap():
    assert run('strict', final=HALT, events=(LOST,)) == 0


@pytest.mark.parametrize('change', [
    {'receipt_cause': 'status:STALE', 'last_status': 'STALE'}, {'age_ms': 2500.0},
    {'age_ms': 300.0}, {'age_ros_ms': 1200.0}, {'age_ros_ms': None},
    {'receipt_limit_ms': 2000.0}])
def test_strict_halt_for_another_reason_proves_nothing(change):
    assert run('strict', final=HALT, events=(LOST | change,)) == 2


def test_strict_that_does_not_halt():
    seen = {'kind': 'tick_cause', 'to': 'ok', 'receipt_limit_ms': 1000.0}
    assert run('strict', events=(seen,)) == 1
    assert run('strict', gap=0.3, events=(seen,)) == 2


def test_log_lines():
    line = '[INFO] [1.0] [mission_node]: obs_rx_diag event ' + json.dumps(LOST)
    assert sj.diag_events([line, line[:-9], 'obs_rx_diag final {}', 'x']) == [LOST]
