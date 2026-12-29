#!/usr/bin/env python3
"""
돌고 있는 P0 Gazebo 의 시계를 멈추거나 느리게 하거나 되감고 /clock 으로 확인한다 (Gazebo 전용).

  python3 tools/c_link_eval/p0_clock.py pause [--seconds 3]
  python3 tools/c_link_eval/p0_clock.py speed [--seconds 8] [--factor 0.5]
  python3 tools/c_link_eval/p0_clock.py reset [--seconds 3]

p0_stack 을 띄운 것과 같은 격리 환경 변수를 준 다른 셸에서 실행한다. 결과는 JSON 한 줄이다. 종료 코드는
0 확인됨, 1 확인 실패, 2 환경이나 인자가 맞지 않음이다. 실패하거나 SIGINT·SIGTERM 을 받아도 끝내기 전에
시계를 다시 흐르게 하거나(pause, reset) 월드 파일의 배속으로 되돌린다(speed). SIGKILL 이면 못 되돌린다.

  pause   멈춘 동안 /clock 이 나아가지 않고, 풀면 다시 나아가는가
  speed   잰 배속이 요청의 ±20% 안이고, 되돌리면 처음 배속에 더 가까운가
  reset   /clock 이 뒤로 갔다가 다시 나아가는가. 모델도 월드 파일의 처음 자리로 돌아가므로 이어서
          시험하려면 tools/demo_front/place.py 로 다시 놓는다

p0_link 는 /clock 이 5초 끊기면 끝나므로 pause 를 길게 하지 않는다. 시간·배속·허용 오차는 시험용으로 고른
값이다 (C 임의, 다른 파트 미합의).
"""
import argparse
import json
import os
from pathlib import Path
import re
import shlex
import signal
import subprocess
import sys
import time

from robot_mission.onboard_control import ros_local_only

WORLD = Path(__file__).resolve().parents[2] / 'simulation/examples/classroom/classroom.sdf'
SECONDS = {'pause': 3.0, 'speed': 8.0, 'reset': 3.0}
WAIT_SEC = 10.0         # /clock 이 기대대로 바뀌기를 기다리는 한도
SETTLE_SEC = 0.3        # 요청 직전에 나온 /clock 이 마저 들어올 시간
RATE_SEC = 3.0          # 바꾸기 전과 되돌린 뒤의 배속을 재는 시간
TOLERANCE = 0.2
STOP = (signal.SIGINT, signal.SIGTERM)


class Failed(Exception):
    """확인하지 못한 까닭."""


class World:
    """월드 파일의 이름과 물리 값으로 gz service 에 요청한다."""

    def __init__(self, path=WORLD):
        text = path.read_text(encoding='utf-8')     # 선언 안 된 gz: 접두사가 있어 XML 로는 못 읽는다
        self.name, step, factor = (re.search(pattern, text)[1] for pattern in (
            '<world name="([^"]+)"', '<max_step_size>([^<]+)<', '<real_time_factor>([^<]+)<'))
        self.step, self.factor = float(step), float(factor)

    def control(self, text):
        self._request('control', 'WorldControl', text)

    def speed(self, factor):
        # 두 값을 함께 보낸다. 빠진 값은 0 으로 전달된다
        self._request('set_physics', 'Physics',
                      f'max_step_size: {self.step}, real_time_factor: {factor}')

    def _request(self, service, kind, text):
        cmd = ['gz', 'service', '-s', f'/world/{self.name}/{service}',
               '--reqtype', 'gz.msgs.' + kind, '--reptype', 'gz.msgs.Boolean',
               '--timeout', '3000', '--req', text]
        try:    # 새 세션: 터미널의 Ctrl+C 가 되돌리는 요청까지 끊지 않게 한다
            done = subprocess.run(cmd, capture_output=True, text=True, timeout=10,
                                  start_new_session=True)
        except (OSError, subprocess.TimeoutExpired) as error:
            raise Failed(f'gz service 실행 실패: {error}') from None
        if 'data: true' not in done.stdout:
            raise Failed(f'{shlex.join(cmd)}: {(done.stdout + done.stderr).strip()}')


class SimClock:
    """받은 /clock 의 흐름. spin(초) 은 그동안 온 메시지를 on_clock 에 넘긴다."""

    def __init__(self, spin):
        self.spin, self.stamp, self.moved, self.rewinds, self.count = spin, None, None, 0, 0

    def on_clock(self, stamp_ns):
        if self.stamp is not None and stamp_ns > self.stamp:
            self.moved = time.monotonic()
        elif self.stamp is not None and stamp_ns < self.stamp:
            self.rewinds += 1
        self.stamp = stamp_ns
        self.count += 1

    def run(self, seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            self.spin(0.05)

    def wait(self, test, problem):
        end = time.monotonic() + WAIT_SEC
        while not test():
            if time.monotonic() >= end:
                raise Failed(problem)
            self.spin(0.05)

    def moved_since(self, mono):
        return self.moved is not None and self.moved > mono

    def flows(self, problem):
        """지금부터 /clock 이 나아갈 때까지 기다린다."""
        start = time.monotonic()
        self.wait(lambda: self.moved_since(start), problem)

    def rate(self, seconds):
        """Seconds 동안 잰 배속 (시뮬 시간 / 실제 시간)."""
        stamp, start = self.stamp, time.monotonic()
        self.run(seconds)
        return round((self.stamp - stamp) / 1e9 / (time.monotonic() - start), 3)


def check_pause(world, clock, seconds, factor, result):
    world.control('pause: true')
    clock.run(SETTLE_SEC)
    start, count = time.monotonic(), clock.count
    clock.run(seconds - SETTLE_SEC)
    result['clock_messages_while_paused'] = clock.count - count
    if clock.moved_since(start):
        raise Failed('멈춘 동안 /clock 이 나아감')


def check_speed(world, clock, seconds, factor, result):
    world.speed(factor)
    clock.run(1)            # 새 배속이 자리 잡을 시간
    result['changed'] = clock.rate(seconds)
    if abs(result['changed'] - factor) > TOLERANCE * factor:
        raise Failed(f"배속 {factor} 을 요청했지만 {result['changed']}")


def check_reset(world, clock, seconds, factor, result):
    rewinds, result['before_sec'] = clock.rewinds, round(clock.stamp / 1e9, 3)
    world.control('pause: false, reset: {all: true}')
    clock.wait(lambda: clock.rewinds > rewinds, '초기화했지만 /clock 이 뒤로 가지 않음')
    result['after_sec'] = round(clock.stamp / 1e9, 3)


CHECKS = {'pause': check_pause, 'speed': check_speed, 'reset': check_reset}


def restore(world, clock, mode):
    """다시 흐르게 하거나 배속을 되돌린다. 끝내 안 되면 까닭을 돌려준다."""
    for _ in range(3):
        try:
            if mode == 'speed':
                world.speed(world.factor)
            else:
                world.control('pause: false')
            clock.flows('되돌린 뒤 /clock 이 흐르지 않음')
            return []
        except Failed as error:
            problem = f'되돌리지 못함: {error}'
    return [problem]


def run(mode, world, clock, seconds, factor):
    """바꾸고 확인한 결과. 바꾼 뒤에는 실패하거나 중단돼도 되돌린다."""
    result, errors = {'mode': mode, 'seconds': seconds}, []
    clock.flows('처음부터 /clock 이 흐르지 않음: Gazebo 가 없거나 이미 멈춰 있음')
    if mode == 'speed':
        result.update(factor=factor, before=clock.rate(RATE_SEC))
        if abs(result['before'] - factor) <= 2 * TOLERANCE * factor:
            raise Failed(f"지금 배속 {result['before']} 이 {factor} 과 비슷해 비교할 수 없음")
    try:
        CHECKS[mode](world, clock, seconds, factor, result)
    except Failed as error:
        errors.append(str(error))
    except KeyboardInterrupt:
        errors.append('중단됨')
    finally:
        for number in STOP:
            signal.signal(number, signal.SIG_IGN)       # 되돌리는 동안은 끊지 않는다
        errors += restore(world, clock, mode)
    if not errors and mode != 'pause':
        result['after'] = clock.rate(RATE_SEC if mode == 'speed' else seconds)
        if mode == 'speed' and (abs(result['after'] - result['before'])
                                >= abs(result['after'] - result['changed'])):
            errors.append(f"배속이 돌아오지 않음: {result['after']}")
    return dict(result, ok=not errors, errors=errors)


def _interrupt(*_):
    for number in STOP:
        signal.signal(number, signal.SIG_IGN)
    raise KeyboardInterrupt


def main(argv=None):
    parser = argparse.ArgumentParser(description='P0 Gazebo 시계를 바꾸고 /clock 으로 확인한다')
    parser.add_argument('mode', choices=SECONDS)
    parser.add_argument('--seconds', type=float, help='바꾼 채로 두는 시간 (1~60)')
    parser.add_argument('--factor', type=float, default=0.5, help='speed 의 배속 (0.05~5)')
    args = parser.parse_args(argv)
    seconds = SECONDS[args.mode] if args.seconds is None else args.seconds
    if not (1 <= seconds <= 60 and 0.05 <= args.factor <= 5):
        parser.error('--seconds 는 1~60, --factor 는 0.05~5')
    if (not ros_local_only(os.environ) or os.getenv('GZ_IP') != '127.0.0.1'
            or not os.getenv('GZ_PARTITION') or os.getenv('ROS_DOMAIN_ID', '0') == '0'):
        parser.error('p0_stack 과 같은 격리 환경이 필요함 (LOCALHOST, GZ_IP=127.0.0.1, '
                     'GZ_PARTITION, 0 이 아닌 ROS_DOMAIN_ID)')
    import rclpy
    from rclpy.qos import QoSProfile, ReliabilityPolicy
    from rclpy.signals import SignalHandlerOptions
    from rosgraph_msgs.msg import Clock

    for number in STOP:
        signal.signal(number, _interrupt)
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node('p0_clock')
    clock = SimClock(lambda sec: rclpy.spin_once(node, timeout_sec=sec))
    # 깊이 1: 밀린 옛 시각이 아니라 가장 새 시각만 본다
    node.create_subscription(
        Clock, '/clock', lambda m: clock.on_clock(m.clock.sec * 10**9 + m.clock.nanosec),
        QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))
    try:
        result = run(args.mode, World(), clock, seconds, args.factor)
    except (Failed, KeyboardInterrupt) as error:        # 아직 아무것도 바꾸지 않았다
        result = {'mode': args.mode, 'ok': False, 'errors': [str(error) or '중단됨']}
    finally:
        node.destroy_node()
        rclpy.shutdown()
    print(json.dumps(result, ensure_ascii=False))
    return 0 if result['ok'] else 1


if __name__ == '__main__':
    sys.exit(main())
