#!/usr/bin/env python3
"""
출동 전 준비 확인: Nav2 노드가 모두 active인지, C가 시연용 수신 한도로 떠 있는지 본다. 읽기만 한다.

  python3 nav_ready.py <c_yaml> <nav.log> <out.json> [since_monotonic] [limit_sec=60] \
      [--nav-only]

A 기록(test/A/시뮬_시험기록.md "Nav2가 켜지다 멈춤"): lifecycle manager가 change_state 응답을 놓치면
끝없이 기다린다. 그래서 각 노드의 /<노드>/get_state를 직접 물어 모두 active(3)이고 /navigate_to_pose
액션 서버가 보일 때만 통과시킨다. 이 파일은 다시 띄우거나 상태를 바꾸지 않는다.
nav.log에 Nav2 노드의 change_state 응답 전송 실패가 있으면 manager가 그 응답을 끝없이 기다리므로
시한 전에 바로 실패한다. get_state 등의 같은 경고는 성공한 실행에도 나와 보지 않는다.
시한은 단조 시계로 since(Nav2를 띄운 시각)부터 limit초이고 늘리지 않는다. 이미 지났으면 묻지 않고 실패.
--nav-only(맨 끝에만): Nav2 노드와 액션 서버만 보고 C 한도는 확인하지 않는다. c_yaml은 읽지 않는다
(다른 설정으로 C를 띄우는 test/C 시험용. run.sh는 쓰지 않음).
종료 코드 0 = 준비됨, 3 = Nav2가 준비 안 됨(run.sh가 1회 다시 띄움), 1 = 그 밖의 실패(C 한도,
증거 기록 등 Nav2를 다시 띄워도 그대로인 것), 2 = 인자 오류.
"""
import json
import math
import re
import sys
import time

# A nav.launch.py의 NAV_NODES와 같아야 한다 (test_nav_ready.py가 대조)
NAV_NODES = ('map_server', 'planner_server', 'controller_server', 'behavior_server',
             'velocity_smoother', 'bt_navigator')
ACTIVE = 3                 # lifecycle_msgs/State.PRIMARY_STATE_ACTIVE
LIMIT_SEC = 60.0           # A 기록의 대처 시한
ROUND_SEC = 2.0            # 한 번 묻고 기다리는 시간. 응답을 놓치면 다시 묻는다. C 임의
MIN_ROUND_SEC = 0.5        # 이보다 짧은 회차는 하지 않는다. C 임의
C_NODE = 'mission_node'
C_KEYS = ('sim_frame_timeout_ns', 'sim_frame_receipt_timeout_ns')
ANSI = re.compile(r'\x1b\[[0-9;]*m')
HINT = re.compile(r'lifecycle_manager|change_state|\[ERROR\]|\[FATAL\]|process has died', re.I)
LOST = re.compile(r'failed to send response to \S*/(?:%s)/change_state \(timeout\)'
                  % '|'.join(NAV_NODES))


def not_active(states):
    """active가 아닌 노드 {이름: 이유}. states: {이름: (id, label)} 또는 이유 문자열."""
    bad = {}
    for name in NAV_NODES:
        got = states.get(name, '확인 못 함')
        if isinstance(got, str):
            bad[name] = got
        elif got[0] != ACTIVE:
            bad[name] = got[1] or f'state {got[0]}'
    return bad


def log_hints(path, count=6):
    """nav.log에서 원인을 볼 만한 마지막 몇 줄."""
    try:
        with open(path, encoding='utf-8', errors='replace') as f:
            lines = [ANSI.sub('', line).strip() for line in f]
    except OSError as e:
        return [f'nav.log 읽기 실패: {e}']
    return [line[:300] for line in lines if HINT.search(line)][-count:]


def lost_change_state(path):
    """nav.log에 change_state 응답 전송 실패가 있으면 그 문구, 없거나 못 읽으면 ''."""
    try:
        with open(path, encoding='utf-8', errors='replace') as f:
            found = LOST.search(f.read())
    except OSError:
        return ''
    return found[0] if found else ''


def expected_limits(path):
    """C 시연 YAML의 두 한도. 정수가 아니거나 없으면 ValueError."""
    import yaml
    with open(path, encoding='utf-8') as f:
        params = yaml.safe_load(f)['/**']['ros__parameters']
    want = {key: params.get(key) for key in C_KEYS}
    if any(type(value) is not int for value in want.values()):
        raise ValueError(f'{path}: {want}')
    return want


def limits_problem(want, got):
    """실행 중인 C의 값이 YAML과 다르면 이유, 같으면 ''."""
    if got is None:
        return f'/{C_NODE} 매개변수 응답 없음'
    wrong = [f'{k}={got.get(k)} (YAML {v})' for k, v in want.items() if got.get(k) != v]
    return ', '.join(wrong)


class Probe:
    """ROS 쪽: 서비스 호출만 한다."""

    def __init__(self):
        from lifecycle_msgs.srv import GetState
        from nav2_msgs.action import NavigateToPose
        from rcl_interfaces.srv import GetParameters
        import rclpy
        from rclpy.action import ActionClient
        self.rclpy = rclpy
        rclpy.init()
        self.node = rclpy.create_node('demo_nav_ready')
        self.state_type, self.param_type = GetState, GetParameters
        self.states = {n: self.node.create_client(GetState, f'/{n}/get_state')
                       for n in NAV_NODES}
        self.params = self.node.create_client(GetParameters, f'/{C_NODE}/get_parameters')
        self.action = ActionClient(self.node, NavigateToPose, '/navigate_to_pose')

    def ask(self, calls, end):
        """Return {이름: 응답 또는 이유 문자열} for calls {이름: (client, request)}."""
        futures, out = {}, {}
        while time.monotonic() < end and len(out) < len(calls):
            for name, (client, request) in calls.items():
                if name not in futures and client.service_is_ready():
                    futures[name] = client.call_async(request)
            self.rclpy.spin_once(self.node, timeout_sec=0.05)
            for name, future in futures.items():
                if name not in out and future.done():
                    out[name] = future.result()
        for name, (client, _) in calls.items():
            if name not in out:
                out[name] = '응답 없음' if name in futures else '서비스 없음'
                if name in futures:
                    client.remove_pending_request(futures[name])
        return out

    def nav(self, end):
        got = self.ask({n: (c, self.state_type.Request()) for n, c in self.states.items()}, end)
        return {n: r if isinstance(r, str) else (r.current_state.id, r.current_state.label)
                for n, r in got.items()}

    def limits(self, end):
        request = self.param_type.Request(names=list(C_KEYS))
        got = self.ask({C_NODE: (self.params, request)}, end)[C_NODE]
        if isinstance(got, str):
            return None
        # 형식 2 = PARAMETER_INTEGER. 선언되지 않은 매개변수가 있으면 values가 비어 온다
        values = [v.integer_value if v.type == 2 else None for v in got.values]
        return dict(zip(C_KEYS, values))

    def action_ready(self):
        return self.action.server_is_ready()

    def close(self):
        self.node.destroy_node()
        self.rclpy.try_shutdown()


def wait_ready(probe, want, since, limit, clock=time.monotonic, sleep=time.sleep,
               nav_log=None):
    """모두 준비될 때까지 시한 안에서 되풀이해 묻는다. want=None이면 C 한도는 보지 않는다."""
    end = since + limit
    while True:
        nav = probe.nav(min(end, clock() + ROUND_SEC)) if clock() < end else {}
        bad, action = not_active(nav), probe.action_ready()
        got = None
        if want is not None and not bad and action:
            got = probe.limits(min(end, clock() + ROUND_SEC))
        problem = '' if want is None or bad or not action else limits_problem(want, got)
        lost = lost_change_state(nav_log) if nav_log else ''
        ok = not bad and action and not problem and not lost
        # 값이 다르게 온 것은 기다려도 바뀌지 않는다
        # 남은 시간이 너무 짧으면 더 묻지 않는다: 잘린 회차는 멀쩡한 노드도 '응답 없음'으로 만든다
        if ok or lost or end - clock() < 0.5 + MIN_ROUND_SEC or (problem and got is not None):
            return {'ok': ok, 'nav_only': want is None, 'limit_s': limit,
                    'elapsed_s': round(clock() - since, 1),
                    'nav_not_active': bad, 'navigate_to_pose_server': action,
                    'c_limits': got, 'c_limits_expected': want, 'c_problem': problem,
                    'change_state_lost': lost}
        sleep(0.5)


def report(result, nav_log):
    """사람이 볼 줄 목록."""
    if result['ok']:
        c_text = ('C 수신 한도 확인 안 함 (--nav-only)' if result['nav_only'] else 'C 수신 한도 '
                  + ' '.join(f'{k}={v}' for k, v in result['c_limits'].items()))
        return [f'NAV_READY OK {result["elapsed_s"]} s: Nav2 {len(NAV_NODES)}개 active, {c_text}']
    if result['c_problem'] and not result['change_state_lost']:
        return [f'NAV_READY FAIL C 시연 설정이 적용되지 않음: {result["c_problem"]}',
                '  조치: colcon build --packages-select robot_mission 뒤 다시 실행. mission.log도 확인']
    out = [f'NAV_READY FAIL Nav2 준비 안 됨 (Nav2 시작 뒤 {result["elapsed_s"]} s, '
           f'시한 {result["limit_s"]:g} s)']
    if result['change_state_lost']:
        out.append(f'  시한 전에 끝냄: {result["change_state_lost"]}')
    out += [f'  {name}: {why}' for name, why in result['nav_not_active'].items()]
    if not result['navigate_to_pose_server']:
        out.append('  /navigate_to_pose: 액션 서버 안 보임')
    out += ['  nav.log 마지막 단서:'] + [f'    {line}' for line in log_hints(nav_log)]
    out.append('  조치: run.sh는 승인 전에 Nav2만 1회 다시 띄움. 그래도 실패하면 run.sh를 처음부터 다시 실행. '
               '되풀이되면 PC 부하(uptime)와 nav.log를 A에 전달')
    return out


def main(argv):
    nav_only = argv[-1] == '--nav-only'
    if nav_only:
        argv = argv[:-1]
    try:
        if len(argv) > 6 or any(a.startswith('--') for a in argv[1:]):
            raise ValueError(f'알 수 없는 인자 {argv[1:]} (--nav-only는 맨 끝에만)')
        c_yaml, nav_log, out = argv[1:4]
        since = float(argv[4]) if len(argv) > 4 else time.monotonic()
        limit = float(argv[5]) if len(argv) > 5 else LIMIT_SEC
        if not math.isfinite(since) or since > time.monotonic() or not 0 < limit <= LIMIT_SEC:
            raise ValueError(f'since={since} limit={limit} (limit은 0 초과 {LIMIT_SEC:g} 이하)')
        want = None if nav_only else expected_limits(c_yaml)
    except (ValueError, KeyError, TypeError, OSError) as e:
        print(f'nav_ready.py: 인자·설정 오류: {e}', file=sys.stderr)
        return 2
    probe = Probe()
    try:
        result = wait_ready(probe, want, since, limit, nav_log=nav_log)
    finally:
        probe.close()
    lines = report(result, nav_log)
    print('\n'.join(lines), flush=True)
    try:
        with open(out, 'w', encoding='utf-8') as f:
            json.dump(result | {'report': lines}, f, ensure_ascii=False, indent=1)
    except OSError as e:
        print(f'NAV_READY FAIL 증거 기록 실패 {out}: {e}', flush=True)
        return 1
    if result['ok']:
        return 0
    # 유실이 있으면 C 응답이 없었더라도 Nav2 실패다
    return 3 if result['change_state_lost'] or not result['c_problem'] else 1


if __name__ == '__main__':
    sys.exit(main(sys.argv))
