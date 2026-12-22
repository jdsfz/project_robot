"""
T-C-15 판정 (ROS 없이 시험할 수 있게 분리). 측정·실행은 tc15_probe.py.

시한(감지 1.0 s + 정지 1.0 s = 2.0 s)은 협업요청 C-A3.3 #4·#5의 **C 제안이며 A 미합의**다.
정지 문턱 0.02 m/s·0.05 rad/s 와 움직임 문턱 0.02 m 도 **C 가 시험을 위해 임의로 정한 값**이다.

모든 시각은 시험 프로세스의 단조 시계(s). 입력:
  odom      [(t, 선속도 m/s, 각속도 rad/s)]
  pose      [(t, x, y)]           /robot/status 의 map 위치 (/odom 거리는 시뮬에서 ~15 % 크게 셈)
  cmd       [(t, 선속도 크기, 각속도 크기)]   /cmd_vel_safe
  goals     [(t, goal_id, status)] /navigate_to_pose 상태가 바뀔 때마다
"""

import math

STOP_LIMIT_SEC = 2.0
SPEED, TURN, MOVE_M = 0.02, 0.05, 0.02
SHORT_M = 0.3                      # 인계점에서 이만큼 넘게 떨어져 서야 '도착 전에 멈춤'
MAX_GAP_SEC = 1.0                  # 관찰 중 표본이 이보다 오래 비면 '멈춰 있었다'고 말할 수 없음
EXECUTING, SUCCEEDED, CANCELED, ABORTED = 2, 4, 5, 6


def _gap(samples, start, end):
    """[start, end] 에서 표본이 가장 오래 빈 시간."""
    times = [start] + [s[0] for s in samples if start <= s[0] <= end] + [end]
    return max(b - a for a, b in zip(times, times[1:]))


def _spread(pose, start, end):
    pts = [(x, y) for t, x, y in pose if start <= t <= end]
    return max((math.dist(pts[0], p) for p in pts), default=0.0) if pts else None


def judge(*, kill, dead_end, handover, odom, pose, cmd, goals, end=None,
          limit=STOP_LIMIT_SEC):
    """
    C 를 끊은 때(kill)부터 C 가 죽어 있는 동안(dead_end 까지) A 혼자 멈췄는지.

    end 를 주면 dead_end~end(C 재시작 뒤)도 움직임 0·새 목표 0 인지 본다.
    반환 (측정값 dict, 실패 사유 list). 사유가 없으면 통과.
    """
    fail, m = [], {}
    live = {}
    for t, gid, st in goals:
        if t <= kill:
            live[gid] = st
    running = [g for g, st in live.items() if st == EXECUTING]
    if len(running) != 1:
        fail.append(f'precondition: 끊을 때 실행 중 목표가 {len(running)}개')
    before = [o for o in odom if kill - 0.5 <= o[0] <= kill]
    if not before or max(o[1] for o in before) <= SPEED:
        fail.append('precondition: 끊을 때 움직이고 있지 않음')

    final = {}
    for t, gid, st in goals:
        if gid in running and kill < t <= dead_end and st in (SUCCEEDED, CANCELED, ABORTED):
            final[gid] = (t - kill, st)
    m['goal_end'] = [{'after_sec': round(dt, 2), 'status': st} for dt, st in final.values()]
    if len(final) != len(running) or any(st == SUCCEEDED for _, st in final.values()):
        fail.append('goal: C 가 죽은 동안 목표가 취소·실패로 끝나지 않음')

    def last_moving(samples):
        after = [s[0] for s in samples
                 if kill < s[0] <= dead_end and (s[1] > SPEED or s[2] > TURN)]
        return max(after) - kill if after else 0.0
    m['odom_stop_sec'] = round(last_moving(odom), 2)
    m['cmd_zero_sec'] = round(last_moving(cmd), 2)
    for name in ('odom_stop_sec', 'cmd_zero_sec'):
        if m[name] > limit:
            fail.append(f'{name}: {m[name]} s > {limit} s')

    at = [p for p in pose if p[0] <= kill]
    rest = [p for p in pose if kill < p[0] <= dead_end]
    if not at or not rest:
        fail.append('evidence: 위치 표본 없음')
    else:
        m['moved_after_kill_m'] = round(math.dist(at[-1][1:], rest[-1][1:]), 3)
        m['left_to_handover_m'] = round(math.dist(rest[-1][1:], handover[:2]), 3)
        if m['left_to_handover_m'] <= SHORT_M:
            fail.append('arrived: 인계점까지 감')

    def still(name, start, stop):
        m[name + '_sec'] = round(stop - start, 1)
        moved = _spread(pose, start, stop)
        m[name + '_moved_m'] = None if moved is None else round(moved, 4)
        if moved is None or moved > MOVE_M:
            fail.append(f'{name}: 다시 움직임 또는 표본 없음 ({moved})')
        for label, data in (('odom', odom), ('cmd', cmd), ('pose', pose)):
            gap = _gap(data, start, stop)
            m[f'{name}_{label}_gap_sec'] = round(gap, 2)
            if gap > MAX_GAP_SEC:
                fail.append(f'evidence: {name} 중 {label} 표본이 {gap:.1f} s 비었음')
        if any(s[1] > SPEED or s[2] > TURN for s in odom + cmd if start < s[0] <= stop):
            fail.append(f'{name}: 속도 0 아님')

    # 시한이 지난 뒤부터 '멈춘 채 유지'
    still('hold', min(kill + limit, dead_end), dead_end)
    if end is not None:
        still('restart', dead_end, end)
    known = set(live)
    new = sorted({g for t, g, _ in goals if t > kill and g not in known})
    m['new_goals'] = len(new)
    if new:
        fail.append(f'second_goal: 새 목표 {len(new)}건')
    return m, fail
