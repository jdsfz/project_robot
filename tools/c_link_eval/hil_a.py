"""Pi adapter for an independently managed A stack in the reserved /hil namespace."""
import os
import time

import rclpy
from geometry_msgs.msg import Twist
from std_msgs.msg import UInt8


class AInput:
    def __init__(self, expect_mock):
        if (os.environ.get('ROS_DOMAIN_ID') != '219'
                or os.environ.get('ROS_AUTOMATIC_DISCOVERY_RANGE') != 'LOCALHOST'
                or any(os.environ.get(k) for k in ('ROS_STATIC_PEERS', 'ROS_DISCOVERY_SERVER',
                       'CYCLONEDDS_URI', 'FASTRTPS_DEFAULT_PROFILES_FILE',
                       'FASTDDS_DEFAULT_PROFILES_FILE'))):
            raise RuntimeError('requires isolated A domain')
        rclpy.init(args=[])
        self.node = rclpy.create_node('hil_input', namespace='/hil', enable_rosout=False)
        self.pub = self.node.create_publisher(Twist, 'cmd_vel', 1)
        self.expected = expect_mock
        self.reason = None
        self.last = 0.
        self.node.create_subscription(UInt8, 'safety/stop_reason', self.status, 1)
        deadline = time.monotonic() + 4
        while time.monotonic() < deadline:
            rclpy.spin_once(self.node, timeout_sec=.05)
            if self.ready():
                self.check_driver(expect_mock)
                return
        raise RuntimeError('A graph unavailable or stopped')

    def check_driver(self, expect_mock):
        from rcl_interfaces.srv import GetParameters
        from rcl_interfaces.msg import ParameterType
        cli = self.node.create_client(GetParameters, 'raspbot_driver/get_parameters')
        if not cli.wait_for_service(timeout_sec=2):
            raise RuntimeError('missing driver parameters')
        future = cli.call_async(GetParameters.Request(names=['mock']))
        rclpy.spin_until_future_complete(self.node, future, timeout_sec=2)
        if not future.done():
            raise TimeoutError('driver mode')
        value, = future.result().values
        if value.type != ParameterType.PARAMETER_BOOL or value.bool_value != expect_mock:
            raise RuntimeError('wrong driver mode')

    def status(self, msg):
        if self.reason in (None, 0):
            self.reason = msg.data
        self.last = time.monotonic()

    def ready(self):
        n = self.node
        readers = sorted((p.node_namespace, p.node_name)
                         for p in n.get_subscriptions_info_by_topic('/hil/cmd_vel_safe'))
        allowed = [('/hil', 'raspbot_driver')]
        if self.expected:
            allowed.insert(0, ('/hil', 'battery_sim'))
        return (self.reason == 0 and time.monotonic()-self.last < .2
                and n.count_publishers('/hil/cmd_vel') == 1
                and n.count_publishers('/hil/cmd_vel_teleop') == 0
                and n.count_publishers('/hil/safety/stop_reason') == 1
                and readers == allowed
                and [(p.node_namespace, p.node_name) for p in
                     n.get_publishers_info_by_topic('/hil/cmd_vel_safe')] == [('/hil', 'safety_monitor')]
                and [(p.node_namespace, p.node_name) for p in
                     n.get_subscriptions_info_by_topic('/hil/cmd_vel')] == [('/hil', 'safety_monitor')])

    def __call__(self, v):
        msg = Twist()
        if any(v):
            rclpy.spin_once(self.node, timeout_sec=.004)
            if not self.ready():
                self.pub.publish(msg)
                raise RuntimeError(('A safety interlock', self.reason, time.monotonic()-self.last, self.node.get_node_names()))
            msg.linear.x, msg.linear.y, msg.angular.z = v
        else:
            rclpy.spin_once(self.node, timeout_sec=.004)
        self.pub.publish(msg)

    def close(self):
        self.pub.publish(Twist())
        self.node.destroy_node()
        rclpy.try_shutdown()
