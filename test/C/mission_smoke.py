#!/usr/bin/env python3
"""
C 임무 노드 모의 ROS 스모크 시험. 로봇, Nav2, Gazebo를 쓰지 않는다.

설치된 mission_demo.launch.py를 격리된 ROS_DOMAIN_ID에서 띄우고 토픽과 서비스로만
관찰한다. 실행 방법은 같은 폴더의 README.md를 본다.

  모든 시나리오는 demo_clock:=true로 띄운다. launch가 /mission_demo/clock(단조 시계
  파생)을 내고 mock A·임무 노드·가짜 B가 이를 쓴다. 이 시험의 합성 관측은 같은 시계로
  찍고, 대기 시간 판정은 time.monotonic()으로 한다. 전역 /clock은 쓰지 않는다.

  static    가짜 B + 1회 자동 승인: move 1건, accepted → success → stopped,
            cancel 0건, recovering=true 0줄, trace가 phase=receipt recovering=false에 도달
  external  외부 B: no_tf·미확정은 승인해도 move 0건, 같은 실행에서 유효 관측은
            승인 후 move 1건, 이어서 취소 → canceled → stopped
  no-self   외부 B + demo_approve_once:=true: 승인 전 move 0건, 승인 후 move 1건,
            static과 같은 로그 검사 (상태 토픽만 맞고 내부가 복구 잠금인 가짜 통과 방지)

종료 코드: 0 전부 통과, 1 실패, 2 판정 불가(발견 지연 등으로 관찰을 놓침)

관찰 실패와 제품 실패를 나눈다. 통과 조건은 바꾸지 않는다.
  - 고른 ROS_DOMAIN_ID에 이미 다른 노드(남의 ros2 daemon 등)가 있으면 그 도메인을
    버리고 다른 도메인을 고른다(DOMAIN_TRIES회까지). 모두 막히면 판정 불가.
  - 관찰자가 상태 이벤트(accepted 등)를 못 봤어도 launch 로그에 mock_a가 그 이벤트를
    냈다고 남아 있으면 관찰 누락이므로 판정 불가로 다시 띄운다(ATTEMPTS회까지).
    로그에도 없으면 기존대로 실패다.
"""

import argparse
from datetime import datetime
import json
import os
from pathlib import Path
import random
import re
import signal
import subprocess
import sys
import tempfile
import time

CLOCK_TOPIC = '/mission_demo/clock'
READY_TIMEOUT = 30.0
NAME_TIMEOUT = 10.0  # 발행자 노드 이름이 확정될 때까지
ATTEMPTS = 3  # 판정 불가(관찰 누락)일 때만 다시 띄운다. 실패는 재시도하지 않는다.
DOMAIN_TRIES = 12  # 다른 노드가 있는 도메인을 건너뛰는 최대 횟수 (시도마다)
STEP_TIMEOUT = 15.0
QUIET_SEC = 4.0
STATIC_ID = re.compile(r'fake_cctv_0-[^-\s]+-s0-t1-\d+')


def audit_log(text, goal, *, cancels, final):
    """
    Launch 로그가 임무의 실제 끝까지 정상이었는지 검사하고 문제 목록을 돌려준다.

    cancels: 로그에 있어야 하는 cancel 명령 수. final: 도달해야 하는 trace 문구.
    상태 토픽만 보면 놓치는 복구 잠금(recovering=true)과 숨은 cancel을 잡는다.
    같은 목표의 마지막 trace가 final이어야 한다. receipt 뒤의 operator_wait도 실패다.
    """
    lines = [line for line in text.splitlines() if goal in line]
    traces = [line for line in lines if 'trace' in line]
    problems = []
    found = sum('command kind=cancel' in line for line in text.splitlines())
    if found != cancels:
        problems.append(f'로그의 cancel 명령 {found}건 (기대 {cancels}건)')
    locked = [line for line in text.splitlines() if 'recovering=true' in line]
    if locked:
        problems.append(f'recovering=true {len(locked)}줄: '
                        + locked[0].split(']: ', 1)[-1][:160])
    if not traces:
        problems.append('trace 없음')
    elif final not in traces[-1]:
        # 중간에 한 번 도달해도 이후 operator_wait 등으로 벗어나면 실패다.
        problems.append(f'마지막 trace가 {final!r}이 아님: '
                        + traces[-1].split('phase=', 1)[-1][:120])
    return problems


class Failed(Exception):
    pass


class Inconclusive(Exception):
    pass


class DomainBusy(Exception):
    """고른 도메인에 이미 다른 노드가 있다. 시험 대상이 아니라 환경 문제다."""


def check(ok, what):
    print(f'    {"PASS" if ok else "FAIL"}  {what}', flush=True)
    if not ok:
        raise Failed(what)


class Run:
    """launch 프로세스 하나와 그것을 관찰하는 rclpy 노드 하나."""

    def __init__(self, name, domain, out_dir, **launch_args):
        import rclpy
        from project_robot_interfaces.msg import TargetObservationArray
        from rclpy.context import Context
        from rclpy.executors import SingleThreadedExecutor
        from rclpy.qos import QoSProfile, ReliabilityPolicy
        from rosgraph_msgs.msg import Clock
        from std_msgs.msg import String
        from std_srvs.srv import Trigger

        self.name, self.Trigger = name, Trigger
        self.commands, self.statuses, self.bad = [], [], []
        self.frame_kind, self.seq, self.proc = None, 0, None
        self.clock_ns = None  # /mission_demo/clock의 최신 값. 받기 전에는 프레임을 내지 않는다.
        self.context = Context()
        rclpy.init(context=self.context, domain_id=domain)
        self.node = rclpy.create_node('mission_smoke', context=self.context)
        self.executor = SingleThreadedExecutor(context=self.context)
        self.executor.add_node(self.node)
        self.log_path = out_dir / f'{name}.launch.log'
        self.log = None
        try:
            self.spin(2.0)
            others = [n for n in self.node.get_node_names() if n != 'mission_smoke']
            if others:
                raise DomainBusy(f'domain {domain}에 다른 노드 {others}')
            check(True, f'domain {domain}에 다른 노드 없음')
            # 첫 명령을 놓치지 않도록 launch 전에 구독한다.
            self.node.create_subscription(
                Clock, CLOCK_TOPIC, self._on_clock,
                QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))  # clock QoS
            self.node.create_subscription(
                String, '/mission_demo/command',
                lambda m: self._json(self.commands, m), 100)
            self.node.create_subscription(
                String, '/mission_demo/status', lambda m: self._json(self.statuses, m), 500)
            self.approve_client = self.node.create_client(Trigger, '/mission_demo/approve')
            self.cancel_client = self.node.create_client(Trigger, '/mission_demo/cancel')
            if launch_args['use_fake_b'] == 'false':
                self.pub = self.node.create_publisher(
                    TargetObservationArray, '/perception/observations', 10)
                self.node.create_timer(0.2, self._publish_frame)

            env = dict(os.environ, ROS_DOMAIN_ID=str(domain), PYTHONUNBUFFERED='1')
            cmd = ['ros2', 'launch', 'robot_mission', 'mission_demo.launch.py',
                   'db_path:=:memory:', 'demo_clock:=true'
                   ] + [f'{k}:={v}' for k, v in launch_args.items()]
            self.log = open(self.log_path, 'w', encoding='utf-8')
            self.log.write(f'# 모의. ROS_DOMAIN_ID={domain} {" ".join(cmd)}\n')
            self.log.flush()
            self.proc = subprocess.Popen(cmd, env=env, stdout=self.log,
                                         stderr=subprocess.STDOUT, start_new_session=True)
            self.wait(lambda: self.clock_ns is not None, READY_TIMEOUT,
                      f'{CLOCK_TOPIC} 수신')
            check(self.node.count_publishers('/clock') == 0,
                  '전역 /clock 발행자 없음 (데모 시계는 /mission_demo/clock뿐)')
            self.wait(lambda: self.events('heartbeat'), READY_TIMEOUT, 'mock A heartbeat 수신')
            self.wait(lambda: self.approve_client.service_is_ready()
                      and self.cancel_client.service_is_ready(),
                      READY_TIMEOUT, 'approve·cancel 서비스 준비')
            beat = self.events('heartbeat')[0]
            check(beat.get('goal') == '' and beat.get('session')
                  and type(beat.get('stamp_ns')) is int, 'heartbeat 형식')
            self.session = beat['session']
            # 발견 직후에는 발행자 이름이 아직 _NODE_NAME_UNKNOWN_일 수 있다. 이름이 확정될
            # 때까지 정해진 시간만 기다리고, 그 뒤의 검사는 그대로 엄격하다.
            self.wait(lambda: not any(
                '_NODE_NAME_UNKNOWN_' in i.node_name for i in
                self.node.get_publishers_info_by_topic('/mission_demo/status')),
                NAME_TIMEOUT, '/mission_demo/status 발행자 이름 확정')
            owners = {i.node_name for i in
                      self.node.get_publishers_info_by_topic('/mission_demo/status')}
            check(owners == {'mock_a'}, f'/mission_demo/status 발행자는 mock_a뿐 {owners}')
            # 준비 단계: 시나리오의 관찰·조작 전에 관찰자가 상대를 모두 발견할 때까지 기다린다.
            # 임무 노드의 명령 발행자와 (외부 B일 때) 관측 구독자가 보여야 한다.
            self.wait(lambda: self.node.count_publishers('/mission_demo/command') > 0,
                      READY_TIMEOUT, '관찰자가 /mission_demo/command 발행자 발견')
            if launch_args['use_fake_b'] == 'false':
                self.wait(lambda: self.pub.get_subscription_count() > 0, READY_TIMEOUT,
                          '임무 노드가 /perception/observations 구독 (발견 완료)')
            for topic in ('/cmd_vel', '/cmd_vel_safe'):
                check(not self.node.count_publishers(topic), f'{topic} 발행자 없음')
        except BaseException:
            self.close()
            raise

    def _json(self, sink, msg):
        try:
            data = json.loads(msg.data)
        except ValueError:
            data = None
        (sink if isinstance(data, dict) else self.bad).append(
            data if isinstance(data, dict) else msg.data)

    def _on_clock(self, msg):
        self.clock_ns = msg.clock.sec * 10**9 + msg.clock.nanosec

    def _publish_frame(self):
        if self.frame_kind is None or self.clock_ns is None:
            return
        from project_robot_interfaces.msg import TargetObservation, TargetObservationArray
        now = self.clock_ns  # 벽시계가 아니라 데모 시계로 찍는다 (WSL 벽시계 점프 회피)
        msg = TargetObservationArray()
        msg.header.frame_id = 'map'
        msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(now, 10**9)
        msg.camera_id, msg.session_id, msg.source_status = 'smoke_cam', 'smoke-s0', 1
        ob = TargetObservation()
        self.seq += 1
        ob.observation_id = f'smoke-{self.frame_kind}-{self.seq}'
        ob.track_id, ob.track_state = 1, 1
        ob.helmet.state, ob.helmet.confidence, ob.helmet.confirmed_state = 2, 0.9, 2
        for item in (ob.vest, ob.gloves):
            item.reason = 'not_in_scope'
        ob.last_seen.sec, ob.last_seen.nanosec = divmod(now, 10**9)
        ob.valid_until.sec, ob.valid_until.nanosec = divmod(now + 10**9, 10**9)
        if self.frame_kind == 'no_tf':
            # B가 TF를 못 구했을 때: position_valid=false
            ob.position_valid = False
        else:
            ob.position_valid = True
            ob.position.x, ob.position.y = 2.5, -2.5
        if self.frame_kind == 'unconfirmed':
            ob.helmet.confirmed_state = 0
        msg.observations.append(ob)
        self.pub.publish(msg)

    def spin(self, seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            self.executor.spin_once(timeout_sec=0.05)

    def wait(self, ready, timeout, what):
        end = time.monotonic() + timeout
        while not ready():
            if time.monotonic() > end or (self.proc and self.proc.poll() is not None):
                check(False, f'{what} (로그: {self.log_path})')
            self.executor.spin_once(timeout_sec=0.05)
        check(True, what)

    def events(self, event, goal=None):
        return [s for s in self.statuses
                if s.get('event') == event and goal in (None, s.get('goal'))]

    def moves(self):
        return [c for c in self.commands if c.get('kind') == 'move']

    def call(self, client):
        future = client.call_async(self.Trigger.Request())
        end = time.monotonic() + STEP_TIMEOUT
        while not future.done():
            if time.monotonic() > end:
                check(False, f'{client.srv_name} 응답')
            self.executor.spin_once(timeout_sec=0.05)
        return future.result()

    def approve_until_move(self):
        """유효 관측이 도착하는 시간을 고려해 승인을 재시도하고 move 1건을 기다린다."""
        end = time.monotonic() + STEP_TIMEOUT
        response = None
        while time.monotonic() < end:
            response = self.call(self.approve_client)
            if response.success:
                break
            self.spin(0.5)
        check(response is not None and response.success,
              f'유효 관측 승인 성공 ({getattr(response, "message", "")})')
        self.wait(self.moves, STEP_TIMEOUT, '승인 후 move 발행')
        return self.check_move()

    def check_move(self):
        moves = self.moves()
        check(len(moves) == 1, f'move 정확히 1건 (관찰 {len(moves)})')
        move = moves[0]
        check(move.get('point') == 'handover', 'move.point == handover')
        check(move.get('session') == self.session, 'move.session == mock A session')
        for key in ('goal', 'mission_id', 'observation_id'):
            check(isinstance(move.get(key), str) and move[key], f'move.{key} 있음')
        return move

    def log_text(self):
        return self.log_path.read_text(encoding='utf-8', errors='replace')

    def check_trace(self, move, final):
        """관측·임무·목표 ID와 phase가 한 줄에 있고, final(예: phase=receipt ...)에 도달."""
        ids = (move['observation_id'], move['mission_id'], move['goal'])
        self.wait(lambda: any(all(i in line for i in ids) and 'phase' in line
                              for line in self.log_text().splitlines()),
                  STEP_TIMEOUT, 'observation_id·mission_id·goal·phase가 한 로그 줄에 있음')
        self.wait(lambda: any(all(i in line for i in ids) and final in line
                              for line in self.log_text().splitlines()),
                  STEP_TIMEOUT, f'trace가 {final}에 도달')

    def check_clean(self, move, *, cancels, final):
        """토픽의 cancel 수와 launch 로그를 함께 본다. 상태만 맞고 내부가 복구 잠금이면 실패."""
        sent = [c for c in self.commands if c.get('kind') == 'cancel']
        check(len(sent) == cancels, f'토픽의 cancel 명령 {len(sent)}건 (기대 {cancels}건)')
        problems = audit_log(self.log_text(), move['goal'], cancels=cancels, final=final)
        check(not problems, '로그 정상: cancel 수 일치, recovering=true 없음, '
              + final + ('' if not problems else ' / ' + '; '.join(problems)))

    def logged_event(self, name, goal):
        """mock_a가 launch 로그에 goal의 name 이벤트를 냈다고 남겼는가."""
        mark = f'goal={goal} phase={name} '
        return any('[mock_a]' in line and mark in line
                   for line in self.log_text().splitlines())

    def check_order(self, goal, names):
        first = []
        for name in names:
            end = time.monotonic() + STEP_TIMEOUT
            while not self.events(name, goal) and time.monotonic() < end:
                if self.proc and self.proc.poll() is not None:
                    break
                self.executor.spin_once(timeout_sec=0.05)
            if not self.events(name, goal) and self.logged_event(name, goal):
                # 제품은 이벤트를 냈고 관찰자만 놓쳤다 (발견 지연). 실패가 아니라 판정 불가.
                raise Inconclusive(f'mock_a는 {name}을 냈지만 관찰자가 놓침 (로그: {self.log_path})')
            self.wait(lambda name=name: self.events(name, goal), 0, f'{name} 수신')
            first.append(self.events(name, goal)[0])
        order = [self.statuses.index(e) for e in first]
        check(order == sorted(order), ' → '.join(names) + ' 수신 순서')
        stamps = [e.get('stamp_ns') for e in first]
        check(all(type(s) is int for s in stamps) and stamps == sorted(set(stamps)),
              'stamp_ns가 int이고 순증가')
        check(all(e.get('session') == self.session for e in first), '모든 상태가 같은 session')

    def close(self):
        import rclpy
        if self.proc and self.proc.poll() is None:
            for sig, patience in ((signal.SIGINT, 10), (signal.SIGTERM, 5), (signal.SIGKILL, 5)):
                try:
                    # SIGINT는 launch에만 보낸다. 자식 노드에는 launch가 전달한다.
                    if sig == signal.SIGINT:
                        self.proc.send_signal(sig)
                    else:
                        os.killpg(self.proc.pid, sig)
                except ProcessLookupError:
                    break
                try:
                    self.proc.wait(timeout=patience)
                    break
                except subprocess.TimeoutExpired:
                    continue
        if self.log:
            self.log.close()
        self.executor.shutdown()
        self.node.destroy_node()
        rclpy.try_shutdown(context=self.context)


def scenario_static(domain, out):
    travel = 1.0
    run = Run('static', domain, out, use_fake_b='true', demo_approve_once='true',
              travel_sec=str(travel))
    try:
        end = time.monotonic() + STEP_TIMEOUT
        while not run.moves() and time.monotonic() < end:
            run.spin(0.2)
        if not run.moves() and (run.events('accepted') or 'phase=sent' in
                                run.log_path.read_text(encoding='utf-8', errors='replace')):
            raise Inconclusive('launch는 move를 냈지만 관찰자의 발견이 늦어 놓침')
        check(run.moves(), f'1회 자동 승인으로 move 발행 (로그: {run.log_path})')
        move = run.check_move()
        # B 가짜 노드는 실행마다 새 session_tag 를 넣는다: fake_cctv_0-<태그>-s0-t1-<번호>
        check(STATIC_ID.fullmatch(move['observation_id']),
              'observation_id가 static 가짜 B 관측')
        run.check_order(move['goal'], ('accepted', 'success', 'stopped'))
        run.check_trace(move, 'phase=receipt recovering=false')
        run.spin(max(QUIET_SEC, 3 * travel))
        check(len(run.moves()) == 1, '정지 이후에도 추가 move 0건')
        run.check_clean(move, cancels=0, final='phase=receipt recovering=false')
        check(not run.bad, '모든 명령·상태가 JSON object')
    finally:
        run.close()


def scenario_external(domain, out):
    travel = 8.0
    run = Run('external', domain, out, use_fake_b='false', demo_approve_once='false',
              travel_sec=str(travel))
    try:
        for kind in ('no_tf', 'unconfirmed'):
            run.frame_kind = kind
            run.spin(2.0)
            for _ in range(3):
                response = run.call(run.approve_client)
                check(not response.success, f'{kind}: 승인 거부 ({response.message})')
                run.spin(0.7)
            check(not run.commands, f'{kind}: move 0건')

        # 양성 대조: 같은 프로세스에서 유효 관측은 나가야 위의 0건에 의미가 있다.
        run.frame_kind = 'valid'
        move = run.approve_until_move()
        check(move['observation_id'].startswith('smoke-valid-'),
              'move의 observation_id가 유효 관측')
        goal = move['goal']
        run.wait(lambda: run.events('accepted', goal), STEP_TIMEOUT, 'accepted 수신')
        check(not [c for c in run.commands if c.get('kind') == 'cancel'],
              '운영자 취소 전 cancel 0건')
        check(not run.events('success', goal), '취소 시점에 아직 이동 중')

        response = run.call(run.cancel_client)
        check(response.success, f'취소 요청 성공 ({response.message})')
        run.wait(lambda: [c for c in run.commands
                          if c.get('kind') == 'cancel' and c.get('goal') == goal
                          and c.get('session') == run.session],
                 STEP_TIMEOUT, '같은 goal·session의 cancel 발행')
        run.check_order(goal, ('accepted', 'canceled', 'stopped'))
        run.check_trace(move, 'phase=cancelled recovering=false')
        run.spin(travel + 2.0)
        check(not run.events('success', goal), '원래 도착 시각이 지나도 success 0건')
        check(len(run.moves()) == 1, '취소 후 새 move 0건')
        run.check_clean(move, cancels=1, final='phase=cancelled recovering=false')
        check(not run.bad, '모든 명령·상태가 JSON object')
    finally:
        run.close()


def scenario_no_self(domain, out):
    run = Run('no-self', domain, out, use_fake_b='false', demo_approve_once='true',
              travel_sec='1.0')
    try:
        run.frame_kind = 'valid'
        run.spin(8.0)
        check(not run.commands, '외부 B + demo_approve_once:=true: 승인 전 move 0건')
        move = run.approve_until_move()
        run.check_order(move['goal'], ('accepted', 'success', 'stopped'))
        run.check_trace(move, 'phase=receipt recovering=false')
        run.spin(QUIET_SEC)
        check(len(run.moves()) == 1, '정지 이후에도 추가 move 0건')
        run.check_clean(move, cancels=0, final='phase=receipt recovering=false')
    finally:
        run.close()


SCENARIOS = {'static': scenario_static, 'external': scenario_external,
             'no-self': scenario_no_self}


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('scenario', nargs='*', help='static external no-self (기본: 전부)')
    parser.add_argument('--evidence-dir', type=Path,
                        help='launch 로그와 summary.json을 남길 폴더 (기본: 새 임시 폴더)')
    args = parser.parse_args()
    names = args.scenario or list(SCENARIOS)
    unknown = set(names) - set(SCENARIOS)
    if unknown:
        parser.error(f'unknown scenario: {sorted(unknown)}')

    os.environ['ROS_AUTOMATIC_DISCOVERY_RANGE'] = 'LOCALHOST'
    os.environ.pop('ROS_LOCALHOST_ONLY', None)
    os.environ.pop('ROS_STATIC_PEERS', None)
    try:
        from project_robot_interfaces.msg import PpeState
    except ImportError:
        sys.exit('project_robot_interfaces를 import할 수 없음. install/setup.bash를 source할 것')
    if not hasattr(PpeState(), 'confirmed_state'):
        sys.exit('PpeState.confirmed_state 없음. 모든 패키지를 다시 빌드하고 source할 것')

    out = args.evidence_dir or Path(tempfile.mkdtemp(prefix='mission_smoke_'))
    out.mkdir(parents=True, exist_ok=True)
    results, skipped = {}, []
    pool = random.sample(range(20, 102), 82)  # 한 번 쓴(또는 막힌) 도메인은 다시 고르지 않는다

    def run_free_domain(name, attempt):
        """다른 노드가 없는 도메인을 찾을 때까지 다시 고른다. 다 막히면 판정 불가."""
        for _ in range(DOMAIN_TRIES):
            if not pool:
                break
            domain = pool.pop()
            print(f'[모의] {name} 시도 {attempt} (ROS_DOMAIN_ID={domain})', flush=True)
            try:
                return SCENARIOS[name](domain, out)
            except DomainBusy as e:
                skipped.append(domain)
                print(f'  .. 도메인 건너뜀: {e}', flush=True)
        raise Inconclusive(f'다른 노드가 없는 도메인을 찾지 못함 (건너뜀 {len(skipped)}개)')

    for name in names:
        for attempt in range(1, ATTEMPTS + 1):
            try:
                run_free_domain(name, attempt)
                results[name] = '통과' if attempt == 1 else f'통과 (관찰 누락 {attempt - 1}회 뒤)'
            except Failed as e:
                results[name] = f'실패: {e}'
            except Inconclusive as e:
                results[name] = f'판정 불가: {e}'
                print(f'  .. {results[name]}', flush=True)
                continue
            except Exception as e:  # noqa: B902 - 다음 시나리오는 계속 돌린다
                results[name] = f'실패: {type(e).__name__}: {e}'
            break
        print(f'  => {results[name]}', flush=True)

    summary = {'environment': '모의', 'time': datetime.now().astimezone().isoformat(),
               'results': results, 'skipped_busy_domains': skipped}
    (out / 'summary.json').write_text(
        json.dumps(summary, ensure_ascii=False, indent=2) + '\n', encoding='utf-8')
    print(f'evidence: {out}')
    if any(r.startswith('실패') for r in results.values()):
        sys.exit(1)
    if any(r.startswith('판정 불가') for r in results.values()):
        sys.exit(2)


if __name__ == '__main__':
    main()
