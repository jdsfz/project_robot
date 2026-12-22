"""판정 시험 (tc15_judge.py). 좋은 경우 하나와, 통과시키면 안 되는 경우들. ROS 없이 돈다."""

import argparse
import json
import math
import pathlib
import sys

import pytest

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))

import tc15_judge as tj  # noqa: E402

KILL, DEAD_END, END = 10.0, 40.0, 60.0


def run(stop=11.5, status=tj.CANCELED, again=None, new_goal=None, cut=None, speed=0.18,
        restart=True):
    """기록을 만들어 판정한다: stop 까지 speed 로 달리다 선다."""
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


# ---- 증거가 없거나 경계에 걸린 기록 (12-22 보강)

def samples(stop=11.5):
    """0.1 s 간격으로 stop 까지 달리다 선 기록."""
    ts = [i / 10 for i in range(int(END * 10) + 1)]
    vel = [(t, 0.18 if 5 <= t <= stop else 0.0, 0.0) for t in ts]
    pose = [(t, -1.6 + 0.18 * (min(max(t, 5), stop) - 5), 2.9) for t in ts]
    return {'odom': list(vel), 'cmd': list(vel), 'pose': pose,
            'goals': [(5.0, 'a', tj.EXECUTING), (11.1, 'a', tj.CANCELED)]}


def judge(d, **kw):
    return tj.judge(**({'kill': KILL, 'dead_end': DEAD_END, 'end': END,
                        'handover': (0.2, 2.9)} | d | kw))


def code(d, **kw):
    return tj.verdict(*judge(d, **kw))[0]


def test_reference_record_passes():
    assert judge(samples())[1] == [] and code(samples()) == 0


@pytest.mark.parametrize('name', ['odom', 'cmd', 'pose'])
def test_no_samples_in_the_stop_window_is_not_a_stop(name):
    d = samples()
    d[name] = [s for s in d[name] if not KILL < s[0] < KILL + 2]
    assert code(d) == 2


@pytest.mark.parametrize('name', ['odom', 'cmd', 'pose'])
def test_a_stream_that_never_came_is_not_a_stop(name):
    assert code(samples() | {name: []}) == 2


def test_limit_is_compared_before_rounding():
    for name in ('odom', 'cmd'):
        d = samples()
        d[name] = sorted(d[name] + [(KILL + 2.004, 0.18, 0.0)])
        m, fail = judge(d)
        assert m[f'{"odom_stop" if name == "odom" else "cmd_zero"}_sec'] == 2.0
        assert tj.verdict(m, fail)[0] == 1


def test_handover_distance_is_compared_before_rounding():
    def left(x):
        return [f for f in judge(samples(), handover=(samples()['pose'][-1][1] + x, 2.9))[1]
                if f.startswith('arrived')]
    assert left(0.2996) and not left(0.3004)


def test_stop_between_two_samples_around_the_limit_is_undecided():
    d = samples(stop=11.8)
    d['odom'] = [s for s in d['odom'] if not 11.85 < s[0] < 12.25]
    assert code(d) == 2


@pytest.mark.parametrize('bad', [math.nan, math.inf])
@pytest.mark.parametrize('name', ['odom', 'cmd', 'pose'])
def test_non_finite_sample_is_not_standing_still(name, bad):
    d = samples()
    d[name][300] = (d[name][300][0], bad, 0.0)
    assert code(d) == 2


def test_old_position_and_a_stop_just_before_the_kill_are_not_a_test():
    d = samples()
    d['pose'] = [p for p in d['pose'] if not 8 < p[0] <= KILL]
    assert code(d) == 2
    assert code(samples(stop=9.8)) == 2


@pytest.mark.parametrize('kw', [
    {'dead_end': 13.0}, {'dead_end': 9.0}, {'end': 40.1}, {'end': math.nan},
    {'dead_end': math.inf}])
def test_bad_windows_are_not_a_test(kw):
    assert code(samples(), **kw) == 2


def test_durations():
    hold, restart = tj.seconds(10), tj.seconds(10, zero_ok=True)
    assert hold('10') == 10 and restart('0') == 0 and restart('60') == 60
    for parse, text in ((hold, '0'), (hold, 'nan'), (hold, 'inf'), (hold, '-1'), (hold, '9.9'),
                        (hold, 'x'), (restart, '-1'), (restart, '3'), (restart, 'nan')):
        with pytest.raises(argparse.ArgumentTypeError):
            parse(text)


# ---- 대조 실행 (감시 끔)

def control(**kw):
    m, fail = run(**({'stop': 15.0, 'status': tj.SUCCEEDED, 'restart': False} | kw))
    return tj.verdict(m, fail, control=True)[0]


def test_control_must_drive_on_and_arrive():
    assert control() == 0
    assert control(stop=11.5, status=tj.CANCELED) == 1     # 감시 없이도 멈춤
    assert control(status=tj.CANCELED) == 1                # 도착했지만 성공이 아님


def test_control_does_not_hide_other_failures():
    assert control(new_goal=30.0) == 1
    assert control(restart=True) == 0
    assert control(restart=True, again=50.0) == 1
    assert control(cut=(20.0, 30.0)) == 2


# ---- A 의 기록

LOST = ('[mission_watchdog-9] [WARN] [1.0] [mission_watchdog]: Nav2 목표 전체 취소: C 신호 끊김 '
        '1.02 s (세션 a, 마지막 번호 3) (진행 중 1개, 단조 {:.3f}, 벽시계 1.0)')
DONE = '[mission_watchdog-9] [WARN] [1.0] [mission_watchdog]: 취소 응답: 코드 0, 취소된 목표 {}개'


def log(*lines, **kw):
    return tj.judge_log(lines, kill=KILL, **kw)


def test_a_log_must_belong_to_this_kill():
    ok = LOST.format(11.1), DONE.format(1)
    assert log(*ok) == []
    assert log(LOST.format(6.0), DONE.format(1), *ok) == []
    assert log(LOST.format(6.0), DONE.format(1))[0].startswith('a_log')      # 끊기 전
    assert log(LOST.format(45.0), DONE.format(1))[0].startswith('a_log')     # 한참 뒤
    assert log()[0].startswith('a_log')
    assert log(DONE.format(1), LOST.format(11.1))[0].startswith('a_log')     # 응답이 먼저
    assert log(LOST.format(11.1), DONE.format(0))[0].startswith('a_log')
    assert log(LOST.format(11.1), DONE.format(10))[0].startswith('a_log')


def test_a_log_without_a_readable_time_is_undecided():
    assert log(LOST.replace('단조', '시각').format(11.1),
               DONE.format(1))[0].startswith('evidence')


def test_control_with_a_running_watchdog_is_not_a_control():
    assert log(watchdog=False) == []
    assert log('[mission_watchdog]: 감시 시작', watchdog=False)[0].startswith('precondition')


# ---- C 가 정말 끊겼는지, 다시 뜬 C

LOCKED = {'phase': 'cancelling', 'recovering': True, 'auto_on': False, 'mission_id': 'm1'}


def c_fail(after=None, dead=(), before='m1', **kw):
    after = [(t, LOCKED) for t in range(42, 61)] if after is None else after
    states = [(9.0, {'mission_id': before})] + list(dead) + after
    return tj.judge_c(**({'kill': KILL, 'dead_end': DEAD_END, 'end': END, 'states': states,
                          'stopped': True} | kw))[1]


def test_locked_restart_passes():
    assert c_fail() == [] and c_fail(after=[], end=None) == []


def test_c_must_really_be_gone():
    assert c_fail(stopped=False)[0].startswith('precondition')
    assert c_fail(dead=[(20.0, LOCKED)])[0].startswith('precondition')
    assert c_fail(dead=[(10.2, LOCKED)]) == []             # 이미 보낸 것이 늦게 옴


@pytest.mark.parametrize('kind,kw', [
    ('restart', {'alive': False}),                         # 한 번 알리고 죽음
    ('evidence', {'after': [(42.0, LOCKED)]}),             # 오래된 상태
    ('evidence', {'after': []}),
    ('evidence', {'before': ''}),
    ('restart', {'before': 'm0'}),                         # 다른 임무
    ('restart', {'after': [(59.0, LOCKED | {'recovering': False})]}),
    ('restart', {'after': [(59.0, LOCKED | {'auto_on': None})]}),
    ('restart', {'after': [(50.0, LOCKED | {'auto_on': True}), (59.0, LOCKED)]})])
def test_bad_restart_reports(kind, kw):
    fail = c_fail(**kw)
    assert fail and fail[0].startswith(kind), fail


def test_resumed_c_reports_without_an_expected_phase():
    assert c_fail(sig='STOP', after=[(59.0, {'phase': 'moving', 'mission_id': 'm1'})]) == []
    assert c_fail(sig='STOP', after=[(59.0, {'phase': ''})])[0].startswith('restart')


# ---- 승인 전 Nav2 준비 확인

def test_nav_readiness_fails_closed(tmp_path):
    f = tmp_path / 'nav_ready.json'
    assert '결과 없음' in tj.nav_problem(0, f) and tj.nav_problem(2, f)
    f.write_text('{"ok": tr')
    assert tj.nav_problem(0, f)
    f.write_text(json.dumps({'ok': False, 'report': ['bt_navigator: inactive']}))
    assert 'inactive' in tj.nav_problem(1, f) and tj.nav_problem(0, f)
    f.write_text(json.dumps({'ok': True}))
    assert tj.nav_problem(0, f) == ''
    assert tj.nav_problem(1, f) and tj.nav_problem(None, f)
