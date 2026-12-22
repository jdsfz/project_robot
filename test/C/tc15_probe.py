#!/usr/bin/env python3
"""
T-C-15 Gazebo 측정: 이동 중 C 를 끊었을 때 A(mission_watchdog)가 C 없이 로봇을 세우는지.

iso_sim.sh 가 만든 격리 사본에서만 실행한다 (직접 부르지 않음):
  bash test/C/iso_sim.sh tc15 [--signal KILL|STOP] [--trigger approve|auto] [--no-watchdog]

A 시뮬·Nav2 + 가짜 B(static, 모의 관측) + 실제 C mission_node(mission.gazebo_demo.yaml)를 새로 띄우고
  출발 → 0.3 m 이동 뒤 C 를 SIGKILL(또는 SIGSTOP) → hold 초 관찰(C 는 죽은 채)
  → 같은 DB 로 다시 띄움(또는 SIGCONT) → restart-hold 초 관찰 → 판정(tc15_judge.py)
C 는 실행 파일을 직접 띄워 그 pid 만 끊는다 (ros2 launch 를 죽이면 노드가 남을 수 있음).
자기가 띄운 프로세스 그룹만 정리한다. 이름으로 찾아 끄지 않는다.

--no-watchdog 은 대조 실행: 감시를 끄면 멈추지 않고 인계점까지 가야 정상(종료 코드 0).
종료 코드: 0 기대대로, 1 기대와 다름, 2 시험이 성립하지 않음(준비 실패, 증거 부족, 잘못된 인자 등).
"""

import argparse
import json
import math
import os
from pathlib import Path
import re
import signal
import subprocess
import sys
import time

from action_msgs.msg import GoalStatusArray
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from project_robot_interfaces.msg import RobotStatus
import rclpy
from std_msgs.msg import String
from std_srvs.srv import Trigger

sys.path.insert(0, str(Path(__file__).resolve().parent))
import tc15_judge  # noqa: E402

ROOT = Path(__file__).resolve().parents[2]
CONFIG = ROOT / 'src/robot_mission/config/mission.gazebo_demo.yaml'
MISSION = ROOT / 'install/robot_mission/lib/robot_mission/mission_node'
HANDOVER = (0.2, 2.9)              # mission.gazebo_demo.yaml point_handover
NAV_READY = ROOT / 'tools/demo_front/nav_ready.py'
NAV_READY_SEC = 60.0               # Nav2 를 띄운 때부터 (nav_ready.py 의 시한)
KILL_AFTER_M = 0.3                 # 전체 1.8 m 중 이만큼 간 뒤 끊음


class NotATest(Exception):
    """시험 조건이 만들어지지 않음."""


class Probe:
    def __init__(self, out):
        self.out, self.procs = out, []
        self.odom, self.pose, self.cmd, self.goals, self.states = [], [], [], [], []
        self.sim, self._last, self.marks = [], {}, {}
        rclpy.init()
        self.node = n = rclpy.create_node('tc15_probe')
        n.create_subscription(Odometry, '/odom', self.on_odom, 50)
        n.create_subscription(RobotStatus, '/robot/status', self.on_status, 10)
        n.create_subscription(Twist, '/cmd_vel_safe', self.on_cmd, 50)
        n.create_subscription(GoalStatusArray, '/navigate_to_pose/_action/status',
                              self.on_goals, 10)
        n.create_subscription(String, '/mission_demo/mission_state', self.on_state, 10)

    def on_odom(self, m):
        t, v = time.monotonic(), m.twist.twist
        self.odom.append((t, math.hypot(v.linear.x, v.linear.y), abs(v.angular.z)))
        self.sim.append((t, m.header.stamp.sec + m.header.stamp.nanosec / 1e9))

    def on_status(self, m):
        if m.pose_valid:
            self.pose.append((time.monotonic(), m.pose.position.x, m.pose.position.y))

    def on_cmd(self, m):
        self.cmd.append((time.monotonic(), math.hypot(m.linear.x, m.linear.y),
                         abs(m.angular.z)))

    def on_goals(self, m):
        for s in m.status_list:
            gid = bytes(s.goal_info.goal_id.uuid).hex()
            if self._last.get(gid) != s.status:
                self._last[gid] = s.status
                self.goals.append((time.monotonic(), gid, s.status))

    def on_state(self, m):
        self.states.append((time.monotonic(), json.loads(m.data)))

    def spin(self, sec, until=lambda: False):
        end = time.monotonic() + sec
        while time.monotonic() < end and not until():
            rclpy.spin_once(self.node, timeout_sec=0.05)
        return bool(until())

    def start(self, name, cmd):
        with open(self.out / f'{name}.log', 'ab') as log:
            p = subprocess.Popen(cmd, stdout=log, stderr=subprocess.STDOUT, cwd=ROOT,
                                 start_new_session=True)
        self.procs.append(p)
        return p

    def start_c(self, name):
        return self.start(name, [
            str(MISSION), '--ros-args', '--params-file', str(CONFIG),
            '-p', 'env:=gazebo', '-p', 'use_sim_time:=true',
            '-p', f'db_path:={self.out / "mission.db"}', '-p', 'd_tcp_enable:=false'])

    def call(self, name):
        client = self.node.create_client(Trigger, '/mission_demo/' + name)
        try:
            if not client.wait_for_service(timeout_sec=20):
                return False, 'no_service'
            f = client.call_async(Trigger.Request())
            self.spin(10, f.done)
            r = f.result() if f.done() else None
            return (r.success, r.message) if r else (False, 'no_response')
        finally:
            self.node.destroy_client(client)

    def wait_nav(self, since):
        """Nav2 가 모두 active 일 때까지 기다린다. 승인 전에 부른다 (inactive 면 목표가 거부됨)."""
        out = self.out / 'nav_ready.json'
        q = self.start('nav_ready', [
            sys.executable, str(NAV_READY), str(CONFIG), str(self.out / 'nav.log'), str(out),
            str(since), f'{NAV_READY_SEC:g}', '--nav-only'])
        self.spin(NAV_READY_SEC + 10, lambda: q.poll() is not None)   # 그동안 표본도 계속 받음
        problem = tc15_judge.nav_problem(q.poll(), out)
        if problem:
            raise NotATest(f'Nav2 준비 안 됨: {problem}')

    def alive(self, *procs):
        return all(p.poll() is None for p in procs)

    def stop_all(self):
        def send(sig):
            for p in reversed(self.procs):
                try:
                    os.killpg(p.pid, sig)
                except ProcessLookupError:
                    pass
        send(signal.SIGCONT)
        send(signal.SIGINT)
        end = time.monotonic() + 8
        while time.monotonic() < end and any(p.poll() is None for p in self.procs):
            time.sleep(0.2)
        send(signal.SIGKILL)
        for p in self.procs:
            p.wait()


def rtf(sim, start, end):
    s = [x for x in sim if start <= x[0] <= end]
    return round((s[-1][1] - s[0][1]) / (s[-1][0] - s[0][0]), 2) if len(s) > 1 else None


def run(p, a):
    gz = '-r -s --headless-rendering' if not a.gui else '-r'
    sim = p.start('sim', ['ros2', 'launch', 'raspbot_bringup', 'sim.launch.py', f'gz_flags:={gz}'])
    if not p.spin(40, lambda: len(p.odom) > 20):
        raise NotATest('Gazebo /odom 이 오지 않음')
    subprocess.run([sys.executable, str(ROOT / 'tools/demo_front/place.py')], check=True,
                   timeout=60)
    nav_t0 = time.monotonic()
    nav = p.start('nav', ['ros2', 'launch', 'raspbot_bringup', 'nav.launch.py', 'start_x:=-1.6',
                          'start_y:=2.9', 'start_yaw:=0.0',
                          f'mission_watchdog:={"false" if a.no_watchdog else "true"}'])
    p.start('fake_b', ['ros2', 'launch', 'robot_perception', 'perception.launch.py',
                       'source:=fake', 'scenario:=static'])
    c = p.start_c('mission')
    p.wait_nav(nav_t0)
    if not p.spin(60, lambda: p.states and p.states[-1][1].get('a_ready')):
        raise NotATest('C mission_state.a_ready 가 true 가 되지 않음')
    p.spin(3)                                  # 가짜 B 확정 상태와 감시 노드 첫 신호
    for _ in range(10):
        ok, text = p.call('auto_on' if a.trigger == 'auto' else 'approve')
        print(f'{a.trigger}: {ok} {text}', flush=True)
        if ok:
            break
        p.spin(3)
    else:
        raise NotATest('출동 요청이 받아들여지지 않음')
    if not p.spin(30, lambda: p.pose and tc15_judge.EXECUTING in p._last.values()):
        raise NotATest('Nav2 목표가 실행되지 않거나 로봇 위치가 없음')
    x0 = p.pose[-1][1:]
    if not p.spin(40, lambda: math.dist(p.pose[-1][1:], x0) >= KILL_AFTER_M):
        raise NotATest('로봇이 출발하지 않음')

    if not p.alive(sim, nav, c):
        raise NotATest('끊기 전에 시뮬·Nav2·C 중 하나가 꺼짐')
    load = os.getloadavg()[0]
    kill = time.monotonic()
    os.kill(c.pid, signal.SIGKILL if a.signal == 'KILL' else signal.SIGSTOP)
    print(f'C pid {c.pid} 에 SIG{a.signal}, 시작 {x0} → {p.pose[-1][1:]}', flush=True)
    p.spin(a.hold)
    stopped = (c.poll() is not None if a.signal == 'KILL' else
               Path(f'/proc/{c.pid}/stat').read_text().rsplit(')', 1)[1].split()[0] == 'T')
    dead_end, end = time.monotonic(), None
    if a.restart_hold > 0:
        if a.signal == 'KILL':
            c = p.start_c('mission_restart')
        else:
            os.kill(c.pid, signal.SIGCONT)
        p.spin(a.restart_hold)
        end = time.monotonic()
    p.marks = {'kill': kill, 'dead_end': dead_end, 'end': end}
    m, fail = tc15_judge.judge(kill=kill, dead_end=dead_end, end=end, handover=HANDOVER,
                               odom=p.odom, pose=p.pose, cmd=p.cmd, goals=p.goals)
    restart, more = tc15_judge.judge_c(kill=kill, dead_end=dead_end, end=end, states=p.states,
                                       stopped=stopped, sig=a.signal, alive=p.alive(c))
    fail += more
    if not p.alive(sim, nav):
        fail.append('evidence: 관찰이 끝나기 전에 시뮬 또는 Nav2 가 꺼짐')
    log = (p.out / 'nav.log').read_text(encoding='utf-8', errors='replace').splitlines()
    fail += tc15_judge.judge_log(log, kill=kill, watchdog=not a.no_watchdog)
    a_log = [ln for ln in log if 'mission_watchdog' in ln and
             re.search('C 신호|취소|무응답', ln)]
    m |= {'rtf_3s_after_kill': rtf(p.sim, kill, kill + 3), 'rtf_all': rtf(p.sim, kill, dead_end),
          'load1': round(load, 1), 'worst_case_m_at_0.2mps': round(0.2 * m['odom_stop_sec'], 2),
          'after_restart': restart,
          'full_c_a3_4_hold': min(a.hold, a.restart_hold) >= tc15_judge.ACCEPT_SEC}
    return m, fail, a_log


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--out', type=Path, required=True)
    ap.add_argument('--signal', choices=('KILL', 'STOP'), default='KILL')
    ap.add_argument('--trigger', choices=('approve', 'auto'), default='approve')
    ap.add_argument('--no-watchdog', action='store_true')
    ap.add_argument('--hold', type=tc15_judge.seconds(tc15_judge.MIN_HOLD_SEC), default=60.0,
                    help='C 가 죽은 채 관찰. C-A3.4 #3: 60 s, 최소 10 s (--no-watchdog 은 20 s)')
    ap.add_argument('--restart-hold', default=60.0,
                    type=tc15_judge.seconds(tc15_judge.MIN_HOLD_SEC, zero_ok=True),
                    help='C-A3.4 #4: 60 s, 최소 10 s, 0 이면 안 함')
    ap.add_argument('--gui', action='store_true')
    a = ap.parse_args()
    if a.no_watchdog and a.hold < tc15_judge.MIN_CONTROL_SEC:
        ap.error(f'--no-watchdog 은 --hold {tc15_judge.MIN_CONTROL_SEC:g} 이상 (도착까지 봐야 함)')
    if os.environ.get('TC15_ISOLATED') != str(ROOT):
        sys.exit('iso_sim.sh 로 실행할 것 (격리 사본·도메인 필요)')
    signal.signal(signal.SIGTERM, lambda *_: sys.exit(143))
    p = Probe(a.out)
    code, result = 2, {'args': {k: str(v) for k, v in vars(a).items()}}
    try:
        m, fail, a_log = run(p, a)
        code, unexpected = tc15_judge.verdict(m, fail, control=a.no_watchdog)
        result |= {'measured': m, 'fail': fail, 'unexpected': unexpected,
                   'a_log': a_log}
    except Exception as e:      # noqa: B902 — 예상 밖 오류도 '시험 불성립'(2)이지 제품 실패(1)가 아니다
        result['error'] = f'{type(e).__name__}: {e}'
    finally:
        p.stop_all()
        result['exit'] = code
        (a.out / 'result.json').write_text(json.dumps(result, ensure_ascii=False, indent=1))
        (a.out / 'samples.json').write_text(json.dumps(
            {k: getattr(p, k) for k in ('odom', 'pose', 'cmd', 'goals', 'sim', 'states',
                                        'marks')}))
        print(json.dumps(result, ensure_ascii=False, indent=1), flush=True)
    sys.exit(code)


if __name__ == '__main__':
    main()
