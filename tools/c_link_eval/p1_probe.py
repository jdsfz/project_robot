"""Fault injection for the isolated single-robot P1 trial only."""
import json
import os
import time

from project_robot_interfaces.msg import TargetObservationArray
from robot_mission.observation_reader import OBSERVATION_QOS
from std_msgs.msg import String
from std_srvs.srv import Trigger


class P1Probe:
    def __init__(self, node, info, clients, wait, capture, stopped):
        self.node, self.info, self.clients = node, info, clients
        self.wait, self.capture, self.stopped = wait, capture, stopped
        self.stale = self.clear = False
        self.out = node.create_publisher(TargetObservationArray, '/p1/fixed', OBSERVATION_QOS)
        node.create_subscription(TargetObservationArray, '/perception/cctv/observations',
                                 self.forward, OBSERVATION_QOS)
        self.inject = node.create_publisher(String, '/p1/battery_inject', 10)
        self.cancel = node.create_publisher(String, '/p1/alert_cancel', 10)
        node.create_subscription(String, '/p1/battery_state',
                                 lambda m: info.update(battery=json.loads(m.data)), 10)

    def forward(self, frame):
        # Never turn a disconnected or invalid camera into a short delay.
        if self.stale and frame.source_status == frame.SOURCE_CAMERA_OK:
            frame.source_status = frame.SOURCE_STALE
            frame.observations = []
        if self.clear and frame.source_status == frame.SOURCE_CAMERA_OK:
            frame.observations = []
        self.out.publish(frame)

    def battery(self, mode, **data):
        self.wait(lambda: self.inject.get_subscription_count() == 1, 4)
        self.inject.publish(String(data=json.dumps(data)))
        self.wait(lambda: self.info.get('battery', {}).get('mode') == mode
                  and self.info['battery']['injected'] == data, 4)
        self.capture(mode)

    def refuse(self, key, reason):
        future = self.clients[key].call_async(Trigger.Request())
        self.wait(future.done, 3)
        result = future.result()
        self.info['refusal'] = result.message
        self.capture(reason)
        if result.success or not self.stopped():
            raise RuntimeError('unsafe acceptance or motion: ' + key)
        del self.info['refusal']

    def before_dispatch(self):
        self.wait(lambda: self.info.get('battery', {}).get('waiting'), 5)
        for mode, data in [('unknown', dict(level=None)), ('charging', dict(charging=True)),
                           ('insufficient_return', dict(level=0.04))]:
            self.battery(mode, **data)
            if os.getenv('P1_MISSION_PORT'):
                # D receives periodic state. Keep forwarding camera frames between updates.
                until = time.monotonic() + 1.4
                self.wait(lambda: time.monotonic() >= until, 3)
            self.refuse('approve', 'blocked_' + mode)
        self.battery('ready')
        # An alert must age out even when valid zero-person frames keep arriving.
        self.clear = True
        self.wait(lambda: not self.info['battery']['waiting']
                  and (self.info['battery']['dropped'] or [None])[-1] == 'expired', 12)
        self.wait(lambda: self.info['decision'].get('observation_count') == 0, 3)
        self.capture('alert_expired')
        self.clear = False
        self.wait(lambda: self.info['battery']['waiting'], 6)
        self.wait(lambda: self.cancel.get_subscription_count() == 1, 4)
        self.cancel.publish(String(data=json.dumps(self.info['battery']['waiting'][0])))
        self.wait(lambda: not self.info['battery']['waiting'], 4)
        self.refuse('approve', 'alert_cancelled')
        self.clear = True
        start = self.node.get_clock().now().nanoseconds
        self.wait(lambda: self.node.get_clock().now().nanoseconds - start > 3_500_000_000, 12)
        self.clear = False
        self.wait(lambda: self.info['battery']['waiting']
                  and self.info['decision'].get('candidate_id')
                  and self.info['decision']['api'] == 'proceed', 30)

    def receipt(self):
        self.stale = True
        self.wait(lambda: self.info['decision'].get('camera') == 'stale', 3)
        start = self.node.get_clock().now().nanoseconds
        if self.info['decision']['action'] != 'hold' or self.info['mission']['phase'] != 'receipt':
            raise RuntimeError('not held during stale observation')
        self.refuse('receive', 'stale_blocked')
        self.stale = False
        self.wait(lambda: self.info['decision'].get('camera') == 'ok'
                  and self.info['decision']['action'] == 'proceed'
                  and self.info['mission']['phase'] == 'receipt', 3)
        elapsed = self.node.get_clock().now().nanoseconds - start
        if not 0 <= elapsed < 1_000_000_000:
            raise RuntimeError('late recovery')
        self.info['recovery_ns'] = elapsed
        self.capture('restored')

    def verify_stop(self):
        self.capture('critical_stop')
        deadline = time.monotonic() + 7
        first = self.info['x'], self.info['y']

        def no_motion():
            if (not self.stopped() or self.info['mission']['phase'] == 'moving'
                    or abs(self.info['x'] - first[0]) > .02 or abs(self.info['y'] - first[1]) > .02):
                raise RuntimeError('motion after critical battery stop')
            return time.monotonic() >= deadline

        self.wait(no_motion, 9)
        self.capture('critical_held')
