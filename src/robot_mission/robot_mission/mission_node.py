"""
C mission node for the isolated mock rehearsal (simulation only, no Nav2, no motion).

Subscribes /perception/observations and /mission_demo/status, publishes
/mission_demo/command for mock_a, and serves /mission_demo/approve and
/mission_demo/cancel. All decisions are in mission_bridge and the Controller.
The default single-threaded executor serializes every callback.
"""

from dataclasses import asdict
import json
import time

from project_robot_interfaces.msg import TargetObservationArray
import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from robot_mission.mission_bridge import MissionBridge, SimConfig
from robot_mission.observation_reader import OBSERVATION_QOS
from std_msgs.msg import String
from std_srvs.srv import Trigger


class MissionNode(Node):
    """Thin ROS wrapper around MissionBridge."""

    def __init__(self):
        super().__init__('mission_node')
        db_path = self.declare_parameter('db_path', ':memory:').value
        once = self.declare_parameter('demo_approve_once', False).value
        config = SimConfig(**{
            name: self.declare_parameter('sim_' + name, default).value
            for name, default in asdict(SimConfig()).items()})
        self.get_logger().info(
            f'SIMULATION ONLY, mock A, no motion. db_path={db_path} '
            f'demo_approve_once={once} settings={asdict(config)}')

        self.pub = self.create_publisher(String, '/mission_demo/command', 10)
        self.bridge = MissionBridge(
            db_path, publish=self.publish_command, log=self.log,
            command_ready=lambda: self.pub.get_subscription_count() > 0,
            config=config, demo_approve_once=once)
        self.create_subscription(
            TargetObservationArray, '/perception/observations', self.on_frame,
            OBSERVATION_QOS)
        self.create_subscription(String, '/mission_demo/status', self.on_status, 50)
        self.create_service(Trigger, '/mission_demo/approve', self.on_approve)
        self.create_service(Trigger, '/mission_demo/cancel', self.on_cancel)
        self.create_timer(0.1, self.on_timer, clock=Clock(clock_type=ClockType.STEADY_TIME))

    def now(self):
        return self.get_clock().now().nanoseconds

    def log(self, level, text):
        # rclpy rejects one call site that logs at different severities.
        logger = self.get_logger()
        if level == 'error':
            logger.error(text)
        elif level == 'warn':
            logger.warning(text)
        else:
            logger.info(text)

    def publish_command(self, data):
        self.pub.publish(String(data=json.dumps(data)))

    def on_frame(self, msg):
        self.bridge.on_frame(msg, self.now(), time.monotonic_ns())

    def on_status(self, msg):
        self.bridge.on_status(msg.data, self.now(), time.monotonic_ns())

    def on_timer(self):
        self.bridge.tick(self.now(), time.monotonic_ns())

    def on_approve(self, request, response):
        response.success, response.message = self.bridge.approve(
            self.now(), time.monotonic_ns())
        return response

    def on_cancel(self, request, response):
        response.success, response.message = self.bridge.cancel(
            self.now(), time.monotonic_ns())
        return response


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = MissionNode()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except RuntimeError as error:
        # A SIGINT shuts the context down while a message is being taken, and rclpy
        # then fails to convert the call argument. Any other error is real.
        if rclpy.ok() or not str(error).startswith(
                "Unable to convert call argument '0' to Python object"):
            raise
    finally:
        try:
            if node is not None:
                node.bridge.close()
                node.destroy_node()
            rclpy.try_shutdown()
        except KeyboardInterrupt:  # ros2 launch can deliver a second SIGINT here
            pass


if __name__ == '__main__':
    main()
