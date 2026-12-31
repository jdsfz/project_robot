"""Sync 01. PC writes only to Gazebo. Pi defaults to calculation only."""
# gazebo_pi_01의 영상·출동 시험과 섞이지 않도록 CCTV를 뺀 입력(SYNC_INPUT)만 받는 Sync 01 진입점이다.
# PC는 Gazebo 가상 차량에만 쓰고, Pi는 A의 safety_monitor.decide를 그대로 거쳐 바퀴 목표·회전수·가상 배터리를 계산해 기록한다.
# 실물 쪽 출력은 --a-input mock|lifted를 명시한 도메인 219에서만 sync_hil로 나가고 --detour와 함께 쓸 수 없다. 실측 회전수(physical_turns)는 항상 비운다.
import argparse
import json
import math
import os
from pathlib import Path
import runpy
import sys
import time

import yaml

import gazebo_loop as link
from hil_receiver import ZERO, wheels
from hil_gate import Gate, follow
from sync_plan import Plan

A = link.ROOT/'src/raspbot_bringup'


def parameters(file, key):
    return yaml.safe_load((A/'config'/file).read_text())[key]['ros__parameters']


class Trace:
    def __init__(self, geometry):
        self.geometry = geometry
        self.origin = self.last = None
        self.speed = [0.] * 4
        self.turns = [0.] * 4
        self.signed = [0.] * 4
        self.distance = 0.

    def sample(self, now, x, y, target):
        if self.last is None:
            self.origin = self.last = (now, x, y)
        dt = now - self.last[0]
        self.distance += math.hypot(x-self.last[1], y-self.last[2])
        self.last = now, x, y
        for i, v in enumerate(self.speed):
            rotations = dt*v/math.tau
            self.turns[i] += abs(rotations)
            self.signed[i] += rotations
        self.speed = wheels(target, self.geometry)
        return dict(t=now-self.origin[0], x=x, y=y, target=target, wheels=self.speed,
                    signed_turns=self.signed.copy(), turns=self.turns.copy(),
                    distance=self.distance, displacement=math.hypot(
                        x-self.origin[1], y-self.origin[2]), physical_turns=None)


class Trial:
    def __init__(self, detour=False, speed=.06, *, driver=None):
        from raspbot_bringup.safety_monitor import decide
        self.decide = decide
        self.step = runpy.run_path(str(A/'raspbot_bringup/battery_sim.py'))['step']
        profile = runpy.run_path(str(Path(__file__).with_name('gazebo_peer.launch.py')))
        self.bat = parameters('battery.yaml', 'battery_sim')
        self.bat.update(profile['battery_parameters']())
        self.percent = self.bat['initial_percent']
        self.safety = parameters('safety.yaml', 'safety_monitor')
        config = parameters('raspbot.yaml', 'raspbot_driver')
        self.trace = Trace([config[k] for k in ('wheel_radius', 'half_wheelbase', 'half_track')])
        self.detour = detour
        if detour:
            from sync_detour import Detour
            self.plan = Detour(speed=speed)
        else:
            self.plan = Plan(driver=driver)
        self.clock = Gate()
        self.history = link.Samples(link.SYNC_INPUT)
        self.latest = {}
        self.safe, self.reason, self.previous_sim = ZERO, 0, None

    def process(self, batch, now, temp):
        if not 0 < temp < 65:
            raise RuntimeError('HIL temperature')
        if not {'/clock', '/odom'} <= batch.keys() or batch.keys() - link.SYNC_INPUT.keys():
            raise ValueError('unexpected sync inputs')
        for name, msg in batch.items():
            self.history.add(name, msg)
        self.history.pending.clear()
        self.latest.update(batch)
        if self.history.missing(time.monotonic()):
            raise RuntimeError('missing sensor')
        sim = self.history.stamps['/clock'] / 1e9
        dt = sim - self.previous_sim if self.previous_sim is not None else 0.
        if self.previous_sim is not None and dt <= 0:
            raise ValueError('clock not advancing')
        self.previous_sim = sim
        info = self.latest['/camera/camera_info']
        image = self.latest['/camera/image_raw']
        if (not (info.k[0] > 0 and info.k[4] > 0) or not image.width or not image.height
                or (info.width, info.height) != (image.width, image.height)
                or not self.latest['/scan'].ranges):
            raise ValueError('invalid onboard input')
        msg = batch['/odom']
        pos = msg.pose.pose.position
        q = msg.pose.pose.orientation
        yaw = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
        twist = msg.twist.twist
        odom = (twist.linear.x, twist.linear.y, twist.angular.z)
        if not all(math.isfinite(v) for v in (*odom, pos.x, pos.y, yaw)):
            raise ValueError('invalid odometry')
        # Classroom HIL stays by the base, outside the dock. Never simulate charging here.
        self.percent, _ = self.step(self.percent, dt/60, any(self.safe), False, self.bat)
        scan = self.latest['/ultrasonic']
        if not scan.ranges or all(math.isnan(v) for v in scan.ranges):
            raise ValueError('invalid ultrasonic')
        distance = min((v for v in scan.ranges if math.isfinite(v)
                        and scan.range_min <= v <= scan.range_max), default=math.inf)
        if self.detour:
            if any(math.isnan(v) or v < scan.range_min for v in scan.ranges):
                raise ValueError('invalid ultrasonic return')
            state = self.plan.step_scene(now, pos.x, pos.y, yaw, odom, self.safe, self.reason,
                                         self.percent/100, self.latest['/scan'], distance)
        else:
            state = self.plan.step(now, pos.x, odom, self.safe, self.reason, self.percent/100)
        self.safe, self.reason = self.decide(now, None, (now, state['cmd']), state['estop'],
                                            (self.history.times['/ultrasonic'], distance), self.safety)
        self.clock.update('clock', now, sim)
        target = follow(odom, self.safe, self.clock.rate) if not self.reason else ZERO
        record = self.trace.sample(now, pos.x, pos.y, target)
        if self.detour:
            record['detour'] = self.plan.info.copy()
        record.update(sim=sim, phase=state['phase'], yaw=yaw, odom=odom,
                      done=state['done'], fault=self.plan.fault, temp=temp,
                      battery=self.percent/100, camera=[image.width, image.height])
        return dict(safe=self.safe, reason=self.reason, rx_ns=self.history.stamps, sync=record)


def peer(output=None, pipe=None, *, detour=False, speed=.06):
    if detour and (output is not None or os.environ.get('ROS_DOMAIN_ID') != '154'):
        raise RuntimeError('detour simulation only')
    thermal = Path('/sys/class/thermal/thermal_zone0/temp')
    driver = output.a_mode if output is not None else None
    trial = Trial(detour, speed, driver=driver)
    stream = link.Lines(sys.stdin.buffer)
    pipe = pipe or sys.stdout.buffer
    lease, hello = link.sync_profile(detour, driver)
    link.send(pipe, hello, time.monotonic()+lease)
    seq = 0
    while True:
        raw = stream.read(8 << 20, time.monotonic() + (lease if seq else 30))
        if not raw:
            return
        start = time.monotonic()
        seq += 1
        packet = json.loads(raw)
        if packet['seq'] != seq:
            raise ValueError('sequence')
        batch = {k: link.decode(k, v)[k] for k, v in link.sync_samples(packet['packed']).items()}
        result = trial.process(batch, time.monotonic(), int(thermal.read_text())/1000)
        if output is not None:
            report = result['sync']
            if time.monotonic()-start >= lease:
                raise TimeoutError('expired before HIL')
            report.update(output(report['target']))
        link.send(pipe, dict(seq=seq, **result), start+lease)
        if result['sync']['done']:
            return


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('side', choices=['pc', 'peer'])
    parser.add_argument('--sim-domain', required=True, type=int)
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument('--detour', action='store_true')
    mode.add_argument('--a-input', choices=['mock', 'lifted'])
    parser.add_argument('--detour-speed', type=float, choices=(.04, .06))
    parser.add_argument('--peer', nargs=argparse.REMAINDER)
    args = parser.parse_args()
    if args.detour_speed is not None and (not args.detour or args.side != 'peer'):
        parser.error('speed selection requires Gazebo detour peer')
    link.check_env(os.environ, args.sim_domain)
    if args.a_input and args.side == 'peer':
        if args.sim_domain != 219:
            parser.error('A HIL only on Pi domain 219')
        from sync_hil import stack
        pipe = os.fdopen(os.dup(1), 'wb', buffering=0)
        os.dup2(2, 1)
        with pipe, stack(args.a_input) as output:
            return peer(output, pipe)
    if args.side == 'peer':
        return peer(detour=args.detour, speed=args.detour_speed or .06)
    if not args.peer:
        parser.error('provide the simulation peer command')
    link.rclpy.init(args=[])
    node = link.rclpy.create_node('c_sync_01')
    try:
        link.pc(node, args.peer, 105. if args.detour else 35., sync=True,
                detour=args.detour, driver=args.a_input)
    finally:
        node.destroy_node()
        link.rclpy.try_shutdown()


if __name__ == '__main__':
    main()
