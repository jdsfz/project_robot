#!/usr/bin/env python3
"""Observe three simulated roles and A/B/C outputs. Replay faults on a private ROS topic only."""
import argparse
import json
import os
import time
import uuid

import p0_devices as p0
from p1_devices import topic_state

EXPECTED = {'robot-pi': '/cmd_vel_safe', 'sub-pi': '/odom', 'cctv-pi': p0.RAW_CCTV}
DECISION, BATTERY = '/p0/decision', '/p1/battery_state'
ROBOT, CCTV = '/robot/status', '/perception/cctv/observations'
RELATED = {'robot-pi': (ROBOT, BATTERY), 'sub-pi': (ROBOT,), 'cctv-pi': (CCTV, DECISION)}


def source_output(msg):
    """An explicit healthy empty frame differs from an unavailable observation count."""
    return dict(camera_id=msg.camera_id, source_status=msg.source_status,
                observation_count=len(msg.observations) if msg.source_status == msg.SOURCE_CAMERA_OK
                else None)


class Evidence:
    """The registry, watched topics and A/B/C output messages are independent evidence."""

    def __init__(self, clock=time.monotonic):
        self.clock = clock
        self.reports, self.status, self.outputs = {}, {}, {}
        self.status_at = None

    def snapshot(self, rows):
        # A conflict or expiry invalidates the previous report immediately.
        self.status = {name: row for name, row in rows.items() if name in EXPECTED
                       and isinstance(row, dict) and row.get('simulated') is True}
        self.status_at = self.clock()

    def report(self, data):
        if not isinstance(data, dict):
            return
        name = data.get('device_id')
        if isinstance(name, str) and name in EXPECTED and data.get('hostname') == p0.SIM_HOST:
            self.reports[name] = (self.clock(), data)

    def output(self, topic, data):
        self.outputs[topic] = (self.clock(), data)

    def matched(self, name, now):
        row = self.status.get(name, {})
        if name not in self.reports or row.get('state') != 'ONLINE':
            return False
        at, report = self.reports[name]
        age = row.get('age_sec')
        return (type(age) in (int, float) and 0 <= age + now - self.status_at < p0.TIMEOUT
                and 0 <= now - at < p0.TIMEOUT and report.get('board_id') == p0.ROLES[name]['board_id']
                and report.get('hardware_model') == p0.ROLES[name]['model_prefix'] + ' (SIMULATED)'
                and isinstance(report.get('rx'), dict)
                and row.get('report') == {k: v for k, v in report.items() if k != 'request'})

    def ready(self):
        now = self.clock()
        return (all(t in self.outputs and 0 <= now - self.outputs[t][0] < p0.PERIOD
                    for t in (DECISION, BATTERY, ROBOT, CCTV))
                and all(self.matched(n, now)
                        and topic_state(self.reports[n][1]['rx'].get(t)) == 'received'
                        for n, t in EXPECTED.items()))

    def describe(self):
        now = self.clock()
        outputs = {}
        for topic in (DECISION, BATTERY, ROBOT, CCTV):
            pair = self.outputs.get(topic)
            age = now - pair[0] if pair else None
            state = ('unobserved' if pair is None else
                     'observed' if 0 <= age < p0.PERIOD else 'expired')
            outputs[topic] = dict(state=state, age_sec=round(age, 3) if pair else None,
                                  value=pair[1] if state == 'observed' else None)
        roles = {}
        for name, cfg in p0.ROLES.items():
            row = self.status.get(name, {})
            report = row['report'] if self.matched(name, now) else {}
            rx = report.get('rx', {})
            response = row.get('state', 'UNOBSERVED')
            if response == 'ONLINE' and not report:
                response = 'UNVERIFIED'
            roles[name] = dict(role=cfg['role'], response=response,
                               last_registry_state=row.get('state'),
                               matched_fresh_report=bool(report), model=report.get('hardware_model'),
                               observation=rx or None,
                               topic_states={t: topic_state(rx.get(t)) for t in cfg['watch']},
                               board_processing='unverified', related_outputs=list(RELATED[name]))
        return dict(roles=roles, node_outputs=outputs,
                    handling={t: outputs[t]['value'] for t in (DECISION, BATTERY)})


def run(node, seconds):
    import rclpy
    from project_robot_interfaces.msg import RobotStatus, TargetObservationArray
    from rclpy.qos import qos_profile_sensor_data
    from rosgraph_msgs.msg import Clock
    from std_msgs.msg import String

    clock = p0.SimClock()
    node.create_subscription(Clock, '/clock', lambda m: clock.on_clock(
        m.clock.sec * 10**9 + m.clock.nanosec, time.monotonic()), qos_profile_sensor_data)
    evidence = Evidence()

    def receive(msg):
        evidence.report(json.loads(msg.data))

    def snapshot(msg):
        evidence.snapshot(json.loads(msg.data))

    def robot(msg):
        evidence.output(ROBOT, dict(nav_state=msg.nav_state, pose_valid=msg.pose_valid,
                                    stop_reason=msg.stop_reason, charging=msg.charging))

    def camera(msg):
        if msg.camera_id == p0.ROLES['cctv-pi']['camera_id']:
            evidence.output(CCTV, source_output(msg))

    node.create_subscription(RobotStatus, ROBOT, robot, qos_profile_sensor_data)
    node.create_subscription(TargetObservationArray, CCTV, camera, qos_profile_sensor_data)

    def result(msg, topic, fields):
        data = json.loads(msg.data)
        if topic == DECISION and data.get('sim') is not True:
            return
        if all(k in data for k in fields):
            evidence.output(topic, {k: data[k] for k in fields})

    node.create_subscription(String, p0.REPORT, receive, 20)
    node.create_subscription(String, p0.STATUS, snapshot, 10)
    for topic, fields in [(DECISION, ('sim', 'action', 'camera', 'link_ok')),
                          (BATTERY, ('mode', 'charging', 'level', 'dock'))]:
        node.create_subscription(String, topic, lambda m, t=topic, f=fields: result(m, t, f), 10)

    # Only this randomly namespaced report stream is written. No real inventory changes.
    injected = p0.SimMonitor()
    pub = node.create_publisher(String, 'report', 20)
    seen = []

    def replay(msg):
        if injected.accept(msg.data):
            seen.append(json.loads(msg.data)['device_id'])

    node.create_subscription(String, 'report', replay, 20)

    def spin(until, timeout):
        end = time.monotonic() + timeout
        while not until() and time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.05)
        return until()

    live = spin(lambda: clock.live(time.monotonic()) and evidence.ready(), seconds)
    output = dict(evidence.describe(), live=live, passed=False,
                  note='Shared domain only. Output observations do not prove board-local processing.',
                  private_replay=pub.topic_name)
    if not live:
        return output

    def send(items):
        request = injected.poll()
        seen.clear()
        for item in items:
            pub.publish(String(data=json.dumps(dict(item, request=request))))
        if not spin(lambda: len(seen) == len(items), 1.5):
            raise RuntimeError('private replay incomplete')
        return injected.snapshot()

    # Snapshot the actual response set before mutating the private copies.
    robot, sub, cam = (evidence.reports[n][1] for n in ('robot-pi', 'sub-pi', 'cctv-pi'))
    zero = dict(sub, rx=dict(sub['rx'], **{'/odom': 0}))
    a = send([robot, zero, cam])
    b = send([dict(sub, board_id=cam['board_id']), dict(cam, board_id=sub['board_id'])])
    reboot = dict(robot, instance=uuid.uuid4().hex, boot_id='simulated-' + uuid.uuid4().hex)
    c = send([sub, dict(sub, instance=uuid.uuid4().hex), reboot])
    # Let old instances and the missing CCTV responder expire under real monotonic time.
    spin(lambda: False, p0.TIMEOUT + 0.15)
    d = send([reboot])
    checks = dict(rx_zero=a['sub-pi']['state'] == 'ONLINE'
                  and a['sub-pi']['report']['rx']['/odom'] == 0,
                  pi4_swap=all(b[n]['state'] == 'BOARD_MISMATCH' for n in ('sub-pi', 'cctv-pi')),
                  duplicate=c['sub-pi']['state'] == 'DUPLICATE',
                  responder_stop=d['cctv-pi']['state'] == 'OFFLINE',
                  restart=c['robot-pi']['state'] == 'DUPLICATE'
                  and d['robot-pi']['state'] == 'ONLINE' and d['robot-pi']['boot_changes'] == 1)
    return dict(output, checks=checks, passed=all(checks.values()) and clock.live(time.monotonic()))


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--gazebo', action='store_true')
    parser.add_argument('--seconds', type=int, default=15)
    args = parser.parse_args()
    if (p0.start_problems(args.gazebo, os.environ) or not os.getenv('GZ_PARTITION')
            or os.getenv('GZ_IP') != '127.0.0.1' or os.getenv('ROS_DOMAIN_ID', '0') == '0'):
        parser.error('isolated Gazebo required')
    import rclpy
    rclpy.init(args=[])
    node = rclpy.create_node('p1_device_live', namespace='/p1/replay_' + uuid.uuid4().hex)
    try:
        data = run(node, args.seconds)
        print(json.dumps(data, ensure_ascii=False, indent=2))
        return 0 if data.get('passed') else 1
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    raise SystemExit(main())
