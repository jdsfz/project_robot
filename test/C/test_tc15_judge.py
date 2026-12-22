"""tc15_judge.py 시험. 좋은 경우 하나와, 통과시키면 안 되는 경우들. ROS 없이 돈다."""

import pathlib
import sys

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))

import tc15_judge as tj  # noqa: E402

KILL, DEAD_END, END = 10.0, 40.0, 60.0


def run(stop=11.5, status=tj.CANCELED, again=None, new_goal=None, cut=None, speed=0.18,
        restart=True):
    """stop 까지 speed 로 달리다 선 기록을 만들어 판정한다."""
    odom, pose, cmd, x = [], [], [], -1.6
    for i in range(int(END * 10) + 1):
        t = i / 10
        v = speed if 5 <= t <= stop or (again and again <= t <= again + 1) else 0.0
        x += v * 0.1
        if cut and cut[0] < t < cut[1]:
            continue
        odom.append((t, v, 0.0))
        cmd.append((t, v, 0.0))
        pose.append((t, x, 2.9))
    goals = [(5.0, 'a', tj.EXECUTING)]
    if status:
        goals.append((11.1, 'a', status))
    if new_goal:
        goals.append((new_goal, 'b', tj.EXECUTING))
    return tj.judge(kill=KILL, dead_end=DEAD_END, handover=(0.2, 2.9), odom=odom, pose=pose,
                    cmd=cmd, goals=goals, end=END if restart else None)


def failed(word, **kw):
    fail = run(**kw)[1]
    assert any(word in f for f in fail), fail


def test_canceled_and_still_passes():
    m, fail = run()
    assert fail == []
    assert m['odom_stop_sec'] == 1.5 and m['new_goals'] == 0
    assert 0.2 < m['moved_after_kill_m'] < 0.3


def test_drove_on_to_the_handover_fails():
    failed('arrived', stop=15.0, status=tj.SUCCEEDED)
    failed('goal:', stop=15.0, status=tj.SUCCEEDED)
    failed('odom_stop_sec', stop=15.0, status=tj.SUCCEEDED)


def test_goal_left_open_fails():
    failed('goal:', status=None)


def test_late_stop_fails():
    failed('odom_stop_sec', stop=12.5)


def test_moving_again_fails():
    failed('hold', again=30.0)
    failed('restart', again=50.0)


def test_second_goal_fails():
    failed('second_goal', new_goal=50.0)


def test_missing_samples_are_not_a_stop():
    failed('evidence', cut=(20.0, 30.0))


def test_not_moving_at_the_kill_is_not_a_test():
    failed('precondition', speed=0.0)
