"""
T-C-15 판정 (ROS 없이 시험할 수 있게 분리). 측정·실행은 tc15_probe.py.

시한(감지 1.0 s + 정지 1.0 s = 2.0 s)은 협업요청 C-A3.3 #4·#5의 **C 제안이며 A 미합의**다.
정지 문턱 0.02 m/s·0.05 rad/s, 움직임 문턱 0.02 m 등 아래 상수도 **C 가 시험을 위해 임의로 정한 값**이다
(다른 파트 미합의).

실패 사유의 머리말: precondition·evidence 는 시험이 성립하지 않음(판정 불가), 나머지는 기대와 다름.
비교는 반올림하지 않은 값으로 한다. 반올림은 보고할 때만.

모든 시각은 시험 프로세스의 단조 시계(s). 입력:
  odom      [(t, 선속도 m/s, 각속도 rad/s)]
  pose      [(t, x, y)]           /robot/status 의 map 위치 (/odom 거리는 시뮬에서 ~15 % 크게 셈)
  cmd       [(t, 선속도 크기, 각속도 크기)]   /cmd_vel_safe
  goals     [(t, goal_id, status)] /navigate_to_pose 상태가 바뀔 때마다
  states    [(t, dict)]           /mission_demo/mission_state
"""

import argparse
import json
import math
import re

STOP_LIMIT_SEC = 2.0
SPEED, TURN, MOVE_M = 0.02, 0.05, 0.02
SHORT_M = 0.3                      # 인계점에서 이만큼 넘게 떨어져 서야 '도착 전에 멈춤'
MAX_GAP_SEC = 1.0                  # 관찰 중 표본이 이보다 오래 비면 '멈춰 있었다'고 말할 수 없음
MIN_STILL_SEC = 5.0                # '멈춘 채 유지'를 말하려면 적어도 이만큼 관찰
MIN_HOLD_SEC, MIN_CONTROL_SEC = 10.0, 20.0   # 대조는 인계점 도착(약 12 s)까지 봐야 함
DEAD_GRACE_SEC = 1.0               # 끊은 직후 이미 보낸 mission_state 가 도착할 여유
STATE_FRESH_SEC = 3.0              # 끝날 때 마지막 mission_state 가 이보다 오래되면 안 됨
ACCEPT_SEC = 60.0                  # C-A3.4 #3·#4 의 관찰 시간
EXECUTING, SUCCEEDED, CANCELED, ABORTED = 2, 4, 5, 6
NOT_A_TEST = ('precondition', 'evidence')
CONTROL_EXPECTED = ('goal', 'odom_stop_sec', 'cmd_zero_sec', 'arrived', 'hold')


def seconds(minimum, zero_ok=False):
    """인자 검사: 유한하고 minimum 이상인 초. zero_ok 면 0(안 함)도 받는다."""
    def parse(text):
        try:
            v = float(text)
        except ValueError:
            v = math.nan
        if math.isfinite(v) and (v >= minimum or (zero_ok and v == 0)):
            return v
        raise argparse.ArgumentTypeError(
            f'{text}: {minimum:g} 이상의 유한한 초{" 또는 0" if zero_ok else ""}여야 함')
    return parse


def nav_problem(code, path):
    """nav_ready.py 의 종료 코드(안 끝났으면 None)와 결과 파일. 준비됐으면 '', 아니면 이유."""
    if code is None:
        return '확인이 시한 안에 끝나지 않음'
    try:
        with open(path, encoding='utf-8') as f:
            got = json.load(f)
    except (OSError, ValueError) as e:
        return f'종료 코드 {code}, 결과 없음 ({type(e).__name__}). nav_ready.log 확인'
    if code == 0 and isinstance(got, dict) and got.get('ok') is True:
        return ''
    return f'종료 코드 {code}: ' + ' / '.join(got.get('report', []) if isinstance(got, dict)
                                          else [str(got)])


def _gap(samples, start, end):
    """[start, end] 에서 표본이 가장 오래 빈 시간."""
    times = [start] + [s[0] for s in samples if start <= s[0] <= end] + [end]
    return max(b - a for a, b in zip(times, times[1:]))


def _spread(pose, start, end):
    pts = [(x, y) for t, x, y in pose if start <= t <= end]
    return max(math.dist(pts[0], p) for p in pts) if pts else None


def _moving(s):
    return s[1] > SPEED or s[2] > TURN


def judge(*, kill, dead_end, handover, odom, pose, cmd, goals, end=None,
          limit=STOP_LIMIT_SEC):
    """
    C 를 끊은 때(kill)부터 C 가 죽어 있는 동안(dead_end 까지) A 혼자 멈췄는지.

    end 를 주면 dead_end~end(C 재시작 뒤)도 움직임 0·새 목표 0 인지 본다.
    반환 (측정값 dict, 실패 사유 list). 사유가 없으면 통과.
    """
    fail, m = [], {}
    marks = [kill, kill + limit, dead_end] + ([] if end is None else [end])
    if not all(map(math.isfinite, marks)) or any(
            b - a < MIN_STILL_SEC for a, b in zip(marks[1:], marks[2:])):
        return m, [f'evidence: 관찰 구간이 짧거나 잘못됨 {marks}']

    def finite(name, data):
        ok = [s for s in data if all(map(math.isfinite, s))]
        if len(ok) != len(data):
            fail.append(f'evidence: {name} 에 유한하지 않은 값 {len(data) - len(ok)}개')
        return ok
    odom, pose, cmd = finite('odom', odom), finite('pose', pose), finite('cmd', cmd)

    live = {}
    for t, gid, st in goals:
        if t <= kill:
            live[gid] = st
    running = [g for g, st in live.items() if st == EXECUTING]
    if len(running) != 1:
        fail.append(f'precondition: 끊을 때 실행 중 목표가 {len(running)}개')
    before = [o for o in odom if kill - 0.5 <= o[0] <= kill]
    if not before or before[-1][1] <= SPEED:
        fail.append('precondition: 끊을 때 움직이고 있지 않음')

    final = {}
    for t, gid, st in goals:
        if gid in running and kill < t <= dead_end and st in (SUCCEEDED, CANCELED, ABORTED):
            final[gid] = (t - kill, st)
    m['goal_end'] = [{'after_sec': round(dt, 2), 'status': st} for dt, st in final.values()]
    if len(final) != len(running) or any(st == SUCCEEDED for _, st in final.values()):
        fail.append('goal: C 가 죽은 동안 목표가 취소·실패로 끝나지 않음')

    # 멈춘 때는 '마지막으로 움직인 표본'과 '그 다음 선 표본' 사이다. 둘이 시한을 사이에 두면 판정 불가.
    for name, label, data in (('odom_stop_sec', 'odom', odom), ('cmd_zero_sec', 'cmd', cmd)):
        after = [s for s in data if kill < s[0] <= dead_end]
        low = max((s[0] - kill for s in after if _moving(s)), default=0.0)
        high = min((s[0] - kill for s in after if s[0] - kill > low), default=math.inf)
        m[name] = round(low, 2)
        m[name + '_upper'] = round(high, 2) if after and math.isfinite(high) else None
        if low > limit:
            fail.append(f'{name}: {low:.4f} s > {limit} s')
        elif high > limit:
            fail.append(f'evidence: {label} 표본이 없어 {limit} s 안에 멈췄는지 알 수 없음')
    for label, data in (('odom', odom), ('cmd', cmd), ('pose', pose)):
        gap = _gap(data, kill, kill + limit)
        m[f'stop_{label}_gap_sec'] = round(gap, 2)
        if gap > MAX_GAP_SEC:
            fail.append(f'evidence: 정지 구간에서 {label} 표본이 {gap:.2f} s 비었음')

    at = [p for p in pose if kill - MAX_GAP_SEC <= p[0] <= kill]
    rest = [p for p in pose if kill < p[0] <= dead_end]
    if not at or not rest:
        fail.append('evidence: 끊을 때 또는 끊은 뒤의 위치 표본 없음')
    else:
        left = math.dist(rest[-1][1:], handover[:2])
        m['moved_after_kill_m'] = round(math.dist(at[-1][1:], rest[-1][1:]), 3)
        m['left_to_handover_m'] = round(left, 3)
        if left <= SHORT_M:
            fail.append('arrived: 인계점까지 감')

    def still(name, start, stop):
        m[name + '_sec'] = round(stop - start, 1)
        moved = _spread(pose, start, stop)
        m[name + '_moved_m'] = None if moved is None else round(moved, 4)
        if moved is not None and moved > MOVE_M:
            fail.append(f'{name}: 다시 움직임 ({moved:.4f} m)')
        for label, data in (('odom', odom), ('cmd', cmd), ('pose', pose)):
            gap = _gap(data, start, stop)
            m[f'{name}_{label}_gap_sec'] = round(gap, 2)
            if gap > MAX_GAP_SEC:
                fail.append(f'evidence: {name} 중 {label} 표본이 {gap:.2f} s 비었음')
        if any(_moving(s) for s in odom + cmd if start < s[0] <= stop):
            fail.append(f'{name}: 속도 0 아님')

    # 시한이 지난 뒤부터 '멈춘 채 유지'
    still('hold', kill + limit, dead_end)
    if end is not None:
        still('restart', dead_end, end)
    new = sorted({g for t, g, _ in goals if t > kill and g not in live})
    m['new_goals'] = len(new)
    if new:
        fail.append(f'second_goal: 새 목표 {len(new)}건')
    return m, fail


def judge_c(*, kill, dead_end, states, stopped, sig='KILL', end=None, alive=True):
    """
    C 가 정말 끊겼는지, 다시 뜬 C 가 살아서 잠긴 상태를 알리는지. 반환 (보고 dict, 사유 list).

    stopped 는 끊은 직후 C 프로세스가 끝났거나(KILL) 멈춘(STOP) 것을 확인했는지,
    alive 는 관찰이 끝날 때 다시 뜬(이어간) C 프로세스가 살아 있는지.
    """
    fail = []
    if not stopped:
        fail.append('precondition: 신호를 보냈는데 C 프로세스가 끊기지 않음')
    if any(kill + DEAD_GRACE_SEC < t <= dead_end for t, _ in states):
        fail.append('precondition: C 가 죽은 동안 mission_state 가 옴 (다른 C 가 있음)')
    if end is None:
        return None, fail
    if not alive:
        fail.append('restart: 관찰이 끝날 때 C 프로세스가 살아 있지 않음')
    seen = [(t, s) for t, s in states if dead_end < t <= end]
    if not seen:
        fail.append('evidence: 다시 뜬 C 의 mission_state 없음')
        return None, fail
    t, last = seen[-1]
    report = {k: last.get(k) for k in ('phase', 'recovering', 'reason', 'auto_on', 'a_result',
                                       'mission_id')}
    report['age_at_end_sec'] = round(end - t, 2)
    if end - t > STATE_FRESH_SEC:
        fail.append(f'evidence: 마지막 mission_state 가 {end - t:.1f} s 전 것')
    old = [s.get('mission_id') for u, s in states if u <= kill]
    if not old or not old[-1]:
        fail.append('evidence: 끊기 전 임무 ID 를 모름')
    elif sig == 'KILL' and last.get('mission_id') != old[-1]:
        fail.append(f'restart: 끊긴 임무를 이어받지 않음 {old[-1]} → {last.get("mission_id")}')
    if sig == 'KILL':
        if last.get('recovering') is not True or last.get('auto_on') is not False:
            fail.append(f'restart: 자동 꺼짐·복구 잠금이 아님 {report}')
        if any(s.get('auto_on') is True for _, s in seen):
            fail.append('restart: 다시 뜬 뒤 자동 모드가 켜진 적 있음')
    elif not last.get('phase'):
        fail.append('restart: 이어간 C 에 임무 단계가 없음')
    return report, fail


def judge_log(lines, *, kill, watchdog=True, limit=STOP_LIMIT_SEC):
    """nav.log 에서 A 가 '이번 끊김' 때문에 목표를 취소했는지. 대조면 감시가 정말 꺼져 있었는지."""
    dog = [ln for ln in lines if 'mission_watchdog' in ln]
    if not watchdog:
        return ['precondition: 대조인데 mission_watchdog 가 떠 있음'] if dog else []
    unread = False
    for i, ln in enumerate(dog):
        if 'C 신호 끊김' not in ln:
            continue
        at = re.search(r'단조 (\d+\.\d+)', ln)       # 시험 프로세스와 같은 단조 시계
        if not at:
            unread = True
        elif kill < float(at[1]) <= kill + limit:
            for reply in dog[i + 1:]:
                if 'C 신호 끊김' in reply:
                    break
                if re.search(r'\]: 취소 응답: 코드 0, 취소된 목표 1개', reply):
                    return []
            return ['a_log: A 의 취소 응답(목표 1개) 기록 없음']
    if unread:
        return ['evidence: A 의 끊김 기록에서 시각을 읽지 못함']
    return [f'a_log: 끊은 뒤 {limit} s 안에 A 의 끊김 감지 기록 없음']


def verdict(m, fail, *, control=False):
    """종료 코드: 0 기대대로, 1 기대와 다름, 2 시험이 성립하지 않음. 반환 (코드, 기대와 다른 사유)."""
    if any(f.startswith(NOT_A_TEST) for f in fail):
        return 2, [f for f in fail if f.startswith(NOT_A_TEST)]
    if not control:
        return (1 if fail else 0), list(fail)
    # 대조: 감시가 없으면 시한을 넘겨 달려 도착해야 '감시 덕분에 멈췄다'고 말할 수 있다
    kinds = {f.split(':')[0] for f in fail}
    bad = [f for f in fail if f.split(':')[0] not in CONTROL_EXPECTED]
    bad += [f'control: {k} 이(가) 나와야 함' for k in ('arrived', 'odom_stop_sec')
            if k not in kinds]
    if [g['status'] for g in m.get('goal_end', [])] != [SUCCEEDED]:
        bad.append('control: 목표가 성공으로 끝나야 함')
    return (1 if bad else 0), bad
