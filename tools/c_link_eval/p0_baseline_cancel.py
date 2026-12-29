#!/usr/bin/env python3
"""
Gazebo 전용: 기본(비 P0) 임무 노드의 주행 중 취소 시험. C 임의, 다른 파트 미합의.

    python3 tools/c_link_eval/p0_stack.py <새 폴더>/live        # 먼저, 다른 터미널
    python3 tools/c_link_eval/p0_baseline_cancel.py <새 폴더>/cancel

저장소 루트에서, 스택과 같은 격리 환경(LOCALHOST, GZ_IP=127.0.0.1, GZ_PARTITION, ROS_DOMAIN_ID)으로
돌린다. 다른 mission_node 가 있으면 시작하지 않는다. 이 도구가 p0 옵션 없는 mission_node 를 띄우고,
승인 → 0.3 m 이상 움직이는 중 취소 → 정지 → 관찰 시간 동안 다시 움직이지 않음을 확인한다.

기본 구성과 다른 점: 관측 입력만 /perception/cctv/observations 로 바꾼다 (스택의 고정 CCTV).

남기는 것: mission.log, mission.db, events.jsonl(1초 표본과 단계), result.json. 종료 코드 0 은 통과.
"""
import argparse
import json
import math
import os
from pathlib import Path
import signal
import sqlite3
import subprocess
import sys
import time

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'src' / 'robot_mission'))

from robot_mission.onboard_control import ros_local_only  # noqa: E402,I100

ROOT = Path(__file__).resolve().parents[2]
PARAMS = ROOT / 'src' / 'robot_mission' / 'config' / 'mission.gazebo_demo.yaml'
# 모두 C 임의
MOVED_M = 0.3           # 이만큼 움직인 뒤 취소한다
MOVING_MPS = 0.05
HOLD_SIM_SEC = 15.0     # 취소 뒤 다시 움직이지 않는지 보는 시뮬레이션 시간
DRIFT_M = 0.05          # 그동안 허용하는 위치 변화


def database_checks(path):
    """Return the named checks of what the mission database recorded."""
    db = sqlite3.connect(Path(path).resolve().as_uri() + '?mode=ro', uri=True)
    try:
        events = [(e, json.loads(s)) for e, s in db.execute(
            'SELECT event, snapshot FROM events ORDER BY seq')]
        kinds = [k for k, in db.execute('SELECT kind FROM dispatch_log ORDER BY seq')]
    finally:
        db.close()
    labels = [e for e, _ in events]
    last = events[-1][1] if events else {}
    return {
        'one_mission': len({s['mid'] for _, s in events}) == 1,
        'one_claim_to_handover': [s['point'] for e, s in events if e == 'claim'] == ['handover'],
        'one_cancel_request': kinds.count('cancel') == 1,
        'canceled_then_stopped': ('canceled' in labels and 'stopped' in labels
                                  and labels.index('canceled') < len(labels) - 1
                                  - labels[::-1].index('stopped')),
        'final_cancelled': last.get('phase') == 'cancelled' and not last.get('recovering'),
        'auto_never_on': 'on' not in kinds,
    }


def stop_process(proc):
    """Stop the mission node this tool started, and only its process group."""
    for sig, grace in ((signal.SIGINT, 10), (signal.SIGTERM, 5), (signal.SIGKILL, 5)):
        if proc.poll() is not None:
            return
        try:
            os.killpg(proc.pid, sig)
            proc.wait(grace)
        except (ProcessLookupError, subprocess.TimeoutExpired):
            pass


def isolated(environ):
    return (ros_local_only(environ) and environ.get('GZ_IP') == '127.0.0.1'
            and bool(environ.get('GZ_PARTITION')) and environ.get('ROS_DOMAIN_ID', '0') != '0')


class Trial:
    """One approve, cancel in motion and hold, observed from outside the node."""

    def __init__(self, out, log):
        from action_msgs.msg import GoalStatusArray
        from geometry_msgs.msg import Twist
        from nav_msgs.msg import Odometry
        from project_robot_interfaces.msg import RobotStatus
        import rclpy
        from rclpy.parameter import Parameter
        from rclpy.qos import DurabilityPolicy, qos_profile_sensor_data, QoSProfile
        from std_msgs.msg import String
        from std_srvs.srv import Trigger
        self.rclpy, self.Trigger, self.out, self.log = rclpy, Trigger, out, log
        self.node = rclpy.create_node(
            'p0_baseline_cancel', parameter_overrides=[Parameter('use_sim_time', value=True)])
        self.info, self.goals = {}, set()
        sub, fresh = self.node.create_subscription, qos_profile_sensor_data
        sub(String, '/mission_demo/mission_state',
            lambda m: self.info.update(state=json.loads(m.data)), 10)
        sub(RobotStatus, '/robot/status', lambda m: self.info.update(
            x=m.pose.position.x, y=m.pose.position.y, valid=m.pose_valid,
            status_at=time.monotonic()), fresh)
        sub(Odometry, '/odom', lambda m: self.info.update(
            speed=math.hypot(m.twist.twist.linear.x, m.twist.twist.linear.y),
            turn=m.twist.twist.angular.z, odom_at=time.monotonic()), fresh)
        sub(Twist, '/cmd_vel_safe', lambda m: self.info.update(
            v=m.linear.x, w=m.angular.z, velocity_at=time.monotonic()), fresh)
        # Latched: goals of earlier runs arrive too, so the caller takes a baseline.
        sub(GoalStatusArray, '/navigate_to_pose/_action/status',
            lambda m: self.goals.update(bytes(s.goal_info.goal_id.uuid).hex()
                                        for s in m.status_list),
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.clients = {k: self.node.create_client(Trigger, '/mission_demo/' + k)
                        for k in ('approve', 'cancel')}

    def state(self):
        return self.info.get('state', {})

    def now(self):
        return self.node.get_clock().now().nanoseconds / 1e9

    def record(self, event, **extra):
        row = dict({k: v for k, v in self.info.items() if not k.endswith('_at')},
                   event=event, mono=round(time.monotonic(), 3), sim=round(self.now(), 3), **extra)
        self.log.write(json.dumps(row, ensure_ascii=False) + '\n')
        self.log.flush()
        print(event, self.state().get('phase'), flush=True)

    def spin(self, test, seconds, what):
        end, sample = time.monotonic() + seconds, 0.0
        while time.monotonic() < end:
            self.rclpy.spin_once(self.node, timeout_sec=0.05)
            if time.monotonic() >= sample:
                self.record('sample')
                sample = time.monotonic() + 1
            if test():
                return
        raise TimeoutError(what)

    def invoke(self, key):
        future = self.clients[key].call_async(self.Trigger.Request())
        self.spin(future.done, 5, key + ' answer')
        answer = future.result()
        self.record(key, success=answer.success, message=answer.message)
        if not answer.success:
            raise RuntimeError(f'{key} refused: {answer.message}')

    def stopped(self):
        i, now = self.info, time.monotonic()
        return (bool(i.get('valid'))
                and all(now - i.get(k, -1e9) < 1 for k in ('status_at', 'odom_at', 'velocity_at'))
                and i['speed'] < .02 and abs(i['turn']) < .05
                and abs(i['v']) < .02 and abs(i['w']) < .05)

    def preflight(self):
        """Refuse a graph without the stack or with another mission node."""
        # Discovery may lag behind /clock and odometry on a busy graph.
        start = time.monotonic()
        while time.monotonic() - start < 20:
            self.rclpy.spin_once(self.node, timeout_sec=0.1)
            names = self.node.get_node_names()
            if 'mission_node' in names or 'raspbot_driver' in names:
                raise RuntimeError('unexpected mission or driver node')
            owners = [p.node_name for p in self.node.get_publishers_info_by_topic('/cmd_vel')]
            if any(owner not in ('p0_link', '_NODE_NAME_UNKNOWN_') for owner in owners):
                raise RuntimeError(f'unexpected /cmd_vel publishers: {owners}')
            if owners == ['p0_link'] and self.stopped() and self.now() > 0 and time.monotonic() - start >= 3:
                return
        raise RuntimeError(f'P0 graph not ready: /cmd_vel from {owners}')

    def run(self, mission):
        def alive(test):
            def check():
                if mission.poll() is not None:
                    raise RuntimeError('mission_node exited, see mission.log')
                return test()
            return check

        self.spin(alive(lambda: self.state().get('phase') == 'idle' and self.state().get('a_ready')
                        and self.state().get('estop') == 'released' and self.stopped()
                        and self.clients['approve'].service_is_ready()), 60, 'ready')
        before = set(self.goals)
        start = (self.info['x'], self.info['y'])

        def travelled():
            return math.hypot(self.info['x'] - start[0], self.info['y'] - start[1])

        # The frame may not have reached the node yet: a refused approve opens nothing.
        end = time.monotonic() + 30
        while True:
            try:
                self.invoke('approve')
                break
            except RuntimeError:
                if time.monotonic() >= end:
                    raise
                wait = time.monotonic() + 1
                self.spin(lambda: time.monotonic() >= wait, 3, 'approve retry')

        def moving():
            phase = self.state().get('phase')
            if phase not in ('pending', 'sent', 'moving', 'idle'):
                raise RuntimeError(f'mission left the approach by itself: {phase} '
                                   f'{self.state().get("reason")}')
            return (phase == 'moving' and travelled() >= MOVED_M
                    and self.info.get('speed', 0) >= MOVING_MPS)

        self.spin(alive(moving), 60, 'moving')
        mid, goal = self.state()['mission_id'], self.state()['goal']
        self.record('cancel_point', travelled=round(travelled(), 3))
        self.invoke('cancel')
        self.spin(alive(lambda: self.state().get('phase') == 'cancelled' and self.stopped()),
                  40, 'cancelled and stopped')
        rest, since = (self.info['x'], self.info['y']), self.now()
        self.record('held_from')
        worst = {'drift_m': 0.0, 'always_stopped': True, 'same_mission': True}

        def held():
            state = self.state()
            worst['drift_m'] = max(worst['drift_m'], math.hypot(
                self.info['x'] - rest[0], self.info['y'] - rest[1]))
            worst['always_stopped'] &= self.stopped()
            worst['same_mission'] &= (state.get('mission_id'), state.get('goal'),
                                      state.get('phase')) == (mid, goal, 'cancelled')
            return self.now() - since >= HOLD_SIM_SEC

        self.spin(alive(held), 120, 'hold')
        self.record('held')
        new = self.goals - before
        return {'mission_id': mid, 'goal': goal, 'drift_m': round(worst['drift_m'], 4),
                'nav_goals': sorted(new)}, {
            'stayed_stopped': worst['always_stopped'] and worst['drift_m'] <= DRIFT_M,
            'no_new_mission_or_goal': worst['same_mission'],
            'one_nav2_goal': len(new) == 1}


def main(argv=None):
    parser = argparse.ArgumentParser(description='Gazebo cancel in motion, default mission node.')
    parser.add_argument('output_dir', help='new folder for the evidence')
    out = Path(parser.parse_args(argv).output_dir).resolve()
    if not isolated(os.environ):
        parser.error('use isolated localhost ROS and Gazebo (see the file header)')
    out.mkdir(parents=True)
    import rclpy
    rclpy.init(args=[])
    result, checks, mission = {}, {}, None
    try:
        with (out / 'events.jsonl').open('w') as log, (out / 'mission.log').open('w') as mlog:
            trial = Trial(out, log)
            try:
                trial.preflight()
                mission = subprocess.Popen(
                    ['ros2', 'run', 'robot_mission', 'mission_node', '--ros-args',
                     '--params-file', str(PARAMS), '-p', 'env:=gazebo', '-p', 'use_sim_time:=true',
                     '-p', f'db_path:={out / "mission.db"}', '-p', 'd_tcp_enable:=false',
                     '-r', '/perception/observations:=/perception/cctv/observations'],
                    stdout=mlog, stderr=subprocess.STDOUT, start_new_session=True)
                result, checks = trial.run(mission)
            finally:
                trial.node.destroy_node()
    except (RuntimeError, TimeoutError, KeyError) as error:
        result['error'] = f'{type(error).__name__}: {error}'
    except KeyboardInterrupt:
        result['error'] = 'interrupted'
    finally:
        if mission is not None:
            stop_process(mission)      # it cancels a goal that is still live when it ends
        rclpy.try_shutdown()
    try:
        checks |= database_checks(out / 'mission.db')
    except (sqlite3.Error, KeyError, ValueError) as error:
        result.setdefault('error', f'database: {error}')
    passed = 'error' not in result and bool(checks) and all(checks.values())
    result = {'passed': passed, 'checks': checks, **result}
    (out / 'result.json').write_text(json.dumps(result, ensure_ascii=False, indent=2) + '\n')
    print(json.dumps(result, ensure_ascii=False))
    return 0 if passed else 1


if __name__ == '__main__':
    sys.exit(main())
