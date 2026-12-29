"""Extra single-robot fault probes. Only instantiated on the isolated P0 graph."""
import os
import time

from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from std_msgs.msg import Bool, String
from rclpy.qos import qos_profile_sensor_data

MODES = {'cmd_up', 'sensor_up', 'estop', 'heartbeat', 'restart', 'nav', 'audit',
         'demand', 'idle', 'clock', 'rearm'}


class Probe:
    def __init__(self, node, mode, out, info, wait, stopped, capture, decision, phase, base, set_flag):
        wall = mode == 'wall' and os.getenv('P2_GAZEBO') == '1'
        if os.getenv('P0_RESILIENCE') != '1' or (mode not in MODES and not wall):
            raise ValueError('fault tests require P0_RESILIENCE=1')
        self.mode, self.out, self.info = mode, out, info
        self.wait, self.stopped, self.capture = wait, stopped, capture
        self.decision, self.phase, self.base, self.flag = decision, phase, base, set_flag
        self.watch = False
        self.peak = 0
        self.count = self.odom_count = 0
        self.odom_peak = 0
        self.last_motion = 0

        def observe(msg):
            mag = max(abs(msg.linear.x), abs(msg.linear.y), abs(msg.angular.z))
            if mag > .001:
                self.last_motion = time.monotonic()
            if self.watch:
                self.peak = max(self.peak, mag)
                self.count += 1

        def observe_odom(msg):
            if self.watch:
                velocity = msg.twist.twist
                self.odom_count += 1
                self.odom_peak = max(self.odom_peak, abs(velocity.linear.x),
                                     abs(velocity.linear.y), abs(velocity.angular.z))

        node.create_subscription(Odometry, '/odom', observe_odom, qos_profile_sensor_data)
        node.create_subscription(Twist, '/cmd_vel_safe', observe, qos_profile_sensor_data)
        node.create_subscription(Odometry, '/p0/odom',
                                 lambda _: info.update(relayed=time.monotonic()), 10)
        node.create_subscription(String, '/mission/heartbeat',
                                 lambda _: info.update(beat=time.monotonic()), 10)
        self.stop_pub = node.create_publisher(Bool, '/safety/estop', 10) if mode == 'estop' else None

    def state(self):
        return self.info.get('mission', {})

    def pause(self, seconds):
        end = time.monotonic() + seconds
        self.wait(lambda: time.monotonic() >= end, seconds + 2)

    def steady(self, seconds):
        self.wait(lambda: self.stopped() and time.monotonic() - self.last_motion > .4, 8)
        self.watch = True
        self.peak = self.count = self.odom_count = self.odom_peak = 0
        self.pause(seconds)
        self.watch = False
        self.info.update(peak_stopped=self.peak, velocity_samples=self.count,
                         odom_samples=self.odom_count, peak_odom=self.odom_peak)
        if (not self.stopped() or self.peak > .001 or self.count < 3
                or self.odom_count < 3 or self.odom_peak >= .02):
            self.capture('stop_failed')
            raise RuntimeError('motion or insufficient velocity evidence during stop')

    def standalone(self):
        self.wait(lambda: self.decision().get('sim') and self.stopped()
                  and self.phase() == 'idle' and self.info.get('beat'), 25)
        if self.mode == 'rearm':
            self.pause(1)
            self.flag('rearm', True)
            self.wait(lambda: self.decision()['link_ok'], 5)
            self.steady(1)
            self.capture('rearmed')
            return
        if self.mode == 'clock':
            self.capture('before')
            (self.out / 'ready').touch()
            self.wait(lambda: (self.out / 'finished').exists(), 80)
            self.steady(2)
            if self.info['valid'] is False and self.state().get('a_ready') is not False:
                raise RuntimeError('dispatch channel available without pose after reset')
            if self.phase() != 'idle':
                raise RuntimeError('unexpected mission across clock change')
            self.capture('after')
            return
        self.wait(lambda: self.decision().get('internet_ok') and
                  self.decision().get('cctv_ok') and self.state().get('a_ready'), 20)
        if self.decision()['at_base']:
            raise RuntimeError('idle return requires an away start')
        self.capture('away')
        self.flag('internet', False)
        self.wait(lambda: self.phase() == 'moving' and self.state().get('point') == 'base', 12)
        self.capture('return')
        self.wait(lambda: self.phase() == 'unreceived' and self.base()
                  and self.info.get('nav') == 2, 55)
        self.steady(1)
        self.capture('home')

    def interrupt(self):
        mode = self.mode
        if mode == 'audit':
            self.wait(lambda: (self.out / 'connected').exists(), 3)
            (self.out / 'shutdown_feed').touch()
            self.wait(lambda: (self.out / 'offline').exists(), 5)
            self.capture('server_off')
            return
        if mode == 'demand':
            # Deny new goals before loss. The safety path remains in charge.
            self.flag('nav_ready', False)
            self.wait(lambda: self.decision().get('nav_ready') is False, 3)
            self.flag('internet', False)
            self.wait(lambda: self.phase() == 'operator_wait' and self.stopped(), 10)
            self.capture('waiting')
            self.wait(lambda: self.decision().get('local') == 'hold'
                      and self.decision().get('local_requests') == 1, 22)
            self.steady(1)
            self.capture('advice')
            self.flag('nav_ready', True)
            return
        if mode in ('cmd_up', 'sensor_up'):
            self.wait(lambda: time.monotonic() - self.info.get('relayed', 0) < .3, 2)
            self.flag(mode, False)
            self.wait(lambda: not self.decision()['link_ok'] and self.stopped(), 8)
            self.steady(1)
            age = time.monotonic() - self.info['relayed']
            if (age < .5) != (mode == 'cmd_up'):
                raise RuntimeError('unexpected odometry forwarding')
            self.capture('interrupted')
            self.flag(mode, True)
            self.wait(lambda: time.monotonic() - self.info['relayed'] < .3, 4)
        elif mode == 'estop':
            self.wait(lambda: self.stop_pub.get_subscription_count() > 0, 3)
            self.stop_pub.publish(Bool(data=True))
            self.wait(lambda: self.state().get('estop') == 'active' and self.stopped(), 6)
            self.steady(1)
            self.capture('interrupted')
            self.stop_pub.publish(Bool(data=False))
            self.wait(lambda: self.state().get('estop') == 'released', 10)
        elif mode == 'heartbeat':
            self.wait(lambda: time.monotonic() - self.info.get('beat', 0) < .4, 3)
            self.flag('heartbeat_up', False)
            self.wait(lambda: time.monotonic() - self.info['beat'] > 3 and self.stopped(), 12)
            self.capture('interrupted')
            self.flag('heartbeat_up', True)
            self.wait(lambda: time.monotonic() - self.info['beat'] < .4, 5)
        elif mode == 'restart':
            if os.getenv('P2_GAZEBO') == '1' and self.out.parent.name == 'combined':
                live = self.out.parents[1] / 'live'
                (live / 'delay').touch()
                self.wait(lambda: (live / 'paused').stat().st_size > 0
                          if (live / 'paused').exists() else False, 4)
                self.pause(.25)
                self.capture('camera_paused')
            (self.out / 'restart').touch()
            self.wait(lambda: self.state().get('recovering') is True and self.stopped(), 24)
            self.capture('restarted')
            if os.getenv('P2_GAZEBO') == '1' and self.out.parent.name == 'combined':
                self.steady(7)
                self.capture('during_restart')
                self.wait(lambda: self.decision().get('camera') == 'ok'
                          and self.state().get('recovering') is True and self.stopped(), 65)
                self.capture('camera_recovered')
        elif mode == 'nav':
            (self.out / 'shutdown_nav').touch()
            self.wait(lambda: (self.out / 'nav_exited').exists()
                      and self.state().get('a_ready') is False and self.stopped(), 30)
            self.capture('nav_exited')
        self.steady(7)
        if mode in ('cmd_up', 'sensor_up') and self.decision()['link_ok']:
            raise RuntimeError('link automatically rearmed')
        self.capture('locked')
