#!/usr/bin/env python3
"""Verify CTM1 direct ROS and CTM2 kind 9 routing in a Gazebo sandbox only.

No motor or safety node is the recipient. Every publisher is remapped to a
unique test topic. A test-only subscriber checks delivery, not physical stops.
"""
import argparse
from contextlib import ExitStack, closing
import json
import os
import socket
import sys
import time
import uuid

from p1_telemetry import isolated
from robot_mission import telemetry_server as server, telemetry_wire as wire


def run():
    if not isolated(os.environ) or not 1 <= int(os.environ['ROS_DOMAIN_ID']) <= 232:
        raise RuntimeError('isolated localhost Gazebo domain required')
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from rosgraph_msgs.msg import Clock
    from std_msgs.msg import Bool

    topic = '/p1/sandbox/check_' + uuid.uuid4().hex + '/estop'
    direct, relay = [], []
    clocks = set()
    with ExitStack() as stack:
        rclpy.init(args=['--ros-args', '-r', '/safety/estop:=' + topic,
                          '-p', 'camera_transport:=compressed'])
        stack.callback(rclpy.try_shutdown)
        node = rclpy.create_node('p1_sandbox_receiver')
        stack.callback(node.destroy_node)
        node.create_subscription(Clock, '/clock', lambda m: clocks.add(
            (m.clock.sec, m.clock.nanosec)), qos_profile_sensor_data)

        def wait(check, description, limit=5.0):
            deadline = time.monotonic() + limit
            while not check():
                if time.monotonic() >= deadline:
                    raise TimeoutError(description)
                rclpy.spin_once(node, timeout_sec=.05)

        wait(lambda: len(clocks) >= 2, 'Gazebo clock not advancing')
        if 'raspbot_driver' in node.get_node_names():
            raise RuntimeError('motor driver visible')
        if node.resolve_topic_name('/safety/estop') != topic:
            raise RuntimeError('estop remap missing')
        received = []
        node.create_subscription(Bool, topic, lambda m: received.append(m.data), 10)
        pub = node.create_publisher(Bool, topic, 10)

        def guard(publisher):
            if publisher.topic_name != topic or publisher.get_subscription_count() != 1:
                raise RuntimeError('unexpected sandbox endpoint')

        wait(lambda: pub.get_subscription_count() == 1, 'direct ROS discovery')
        with closing(server.TelemetryHub(host='127.0.0.1', port=0, version=1)) as v1:
            with socket.create_connection(('127.0.0.1', v1.port), timeout=2) as client:
                wait(lambda: v1.client_count() == 1, 'CTM1 accept')
                client.sendall(wire.encode_estop(True, 'r1'))
                client.shutdown(socket.SHUT_WR)
                wait(lambda: not v1.client_count(), 'CTM1 discard reverse packet')
            blocked = v1.estops['received'] == 0 and not received
            for value in (True, False):
                guard(pub)
                pub.publish(Bool(data=value))
                wait(lambda: len(received) > len(direct), 'direct ROS receive')
                direct.append(received[-1])
            if received != [True, False]:
                raise RuntimeError('unexpected direct ROS sequence')
            received.clear()
        v2 = stack.enter_context(closing(server.TelemetryHub(
            host='127.0.0.1', port=0, version=2, robots=('r1',))))
        bridge = server.make_node(v2)
        stack.callback(bridge.destroy_node)
        outputs = bridge.ros2.estop_pubs
        if set(outputs) != {'r1'} or outputs['r1'].topic_name != topic:
            raise RuntimeError('unsafe CTM2 route')
        sender = outputs['r1']
        wait(lambda: sender.get_subscription_count() == 1, 'CTM2 ROS discovery')
        with socket.create_connection(('127.0.0.1', v2.port), timeout=2) as client:
            for value in (True, False):
                guard(sender)
                client.sendall(wire.encode_estop(value, 'r1'))
                wait(lambda: len(received) > len(relay), 'CTM2 ROS receive')
                relay.append(received[-1])
            wait(lambda: v2.estops['delivered'] >= 2, 'CTM2 delivery counter')
        return dict(passed=blocked and relay == received == [True, False]
                    and v2.estops['received'] == v2.estops['delivered'] == 2,
                    sandbox_topic=topic, ctm1_reverse_blocked=blocked, ctm1_direct=direct,
                    ctm2_kind=wire.KIND_ESTOP, ctm2_received=relay, ctm2_counts=dict(v2.estops))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--gazebo', action='store_true', required=True)
    parser.parse_args()
    try:
        report = run()
    except Exception as exc:
        report = dict(passed=False, error=f'{type(exc).__name__}: {exc}')
    print(json.dumps(report, ensure_ascii=False))
    return 0 if report['passed'] else 1


if __name__ == '__main__':
    sys.exit(main())
