"""Opt-in single-robot adapter for the Gazebo mission node.

Only restricts the existing dispatch path. All motion, stop and automatic return
checks stay in the controller. Values below are simulation assumptions.
"""
import json
import sqlite3
import time

from . import dispatch
from .fixed_mission import CLOSED, candidate
from .observation_intake import SOURCE_CAMERA_OK
from .p1_battery_policy import operating_mode, READY
from .p1_battery_queue import MissionQueue, valid_target

# 25% trip + 12% home + 1% waiting + 5% remaining. Home alone requires 17%.
BUDGET = dict(job=0.25, reserve=0.12, idle_per_sec=0.0001, wait_sec=100, margin=0.05)
TTL = 3_000_000_000
RETURN = 'return_only'


class BatteryAdapter:
    def __init__(self, node):
        if node.env != 'gazebo' or not node.p0:
            raise ValueError('P1 battery injection requires P0 Gazebo')
        self.node = node
        self.queue = MissionQueue(capacity=32, ttl_ns=TTL)
        self.muted = {}
        self.sim = {}
        self.last_event = ''
        self.original_block = node.bridge.onboard
        self.original_ready = node.bridge.command_ready
        node.bridge.onboard = self.block
        node.bridge.command_ready = self.ready
        self.connect(node)

    def connect(self, node):
        from rclpy.clock import Clock, ClockType
        from std_msgs.msg import String
        self.pub = node.create_publisher(String, '/p1/battery_state', 10)
        node.create_subscription(String, '/p1/battery_inject', self.inject, 10)
        node.create_subscription(String, '/p1/alert_cancel', self.cancel_alert, 10)
        node.create_timer(0.1, self.tick, clock=Clock(clock_type=ClockType.STEADY_TIME))

    def inject(self, msg):
        try:
            data = json.loads(msg.data)
            if not isinstance(data, dict) or data.keys() - {'level', 'charging'}:
                raise ValueError
            if 'charging' in data and type(data['charging']) is not bool:
                raise ValueError
            level = data.get('level')
            if level is not None and (type(level) not in (float, int) or not 0 <= level <= 1):
                raise ValueError
        except (ValueError, RecursionError):
            self.node.log('warn', 'invalid P1 battery injection ignored')
            return
        self.sim = data
        self.tick()

    def cancel_alert(self, msg):
        try:
            raw = json.loads(msg.data)
        except (ValueError, RecursionError):
            return
        if isinstance(raw, list) and valid_target(tuple(raw)):
            target = tuple(raw)
            if self.queue.cancel(target):
                self.muted[target] = self.node.now()
                self.last_event = 'cancelled'

    def sample(self, mono):
        a = self.node.link.readiness(mono)
        level = self.sim.get('level', a['battery'])
        charging = self.sim.get('charging', a['charging'])
        return operating_mode(level, charging, **BUDGET), level, charging

    def ready(self):
        # Preserve the underlying Nav2 and heartbeat checks even during injection.
        return self.original_ready() and self.sample(time.monotonic_ns())[0] in (READY, RETURN)

    def sync(self, now):
        m = self.node.bridge.controller.current()
        active = m if m and m.phase not in CLOSED else None
        self.queue.sync(active.target if active else None, now=now)
        self.muted = {k: t for k, t in self.muted.items() if 0 <= now - t < TTL}
        return active

    def observe(self, frame):
        now = self.node.now()
        try:
            self.sync(now)
        except sqlite3.Error:
            return
        if now <= 0 or frame.source_status != SOURCE_CAMERA_OK:
            return
        self.queue.replace_session(frame.camera_id, frame.session_id)
        for ob in frame.observations:
            target = (frame.camera_id, frame.session_id, ob.track_id)
            found = candidate(frame, target, now)
            if found is None or not dispatch.helmet_confirmed(found):
                continue
            if target in self.muted:
                self.muted[target] = now
                continue
            self.last_event = self.queue.add(target, now=now) or 'added'

    def block(self, mono):
        hold, block, lost = self.original_block(mono)
        mode = self.sample(mono)[0]
        now = self.node.now()
        try:
            active = self.sync(now)
        except sqlite3.Error:
            return hold, block or 'storage_failure', lost
        if mode != READY:
            block = block or 'battery_' + mode
            if mode == RETURN and active and active.point != 'base':
                lost = lost or 'battery_return_only'
        if not active and self.node.bridge.frame is not None:
            selected = self.node.bridge._select(now)[0]
            if selected and self.queue.waiting[:1] != (selected,):
                block = block or 'alert_not_first'
        return hold, block, lost

    def tick(self):
        mono, now = time.monotonic_ns(), self.node.now()
        mode, level, charging = self.sample(mono)
        bridge = self.node.bridge
        try:
            active = self.sync(now)
            if now > 0 and mode != READY and bridge.controller.auto['on']:
                bridge.auto_off(now, mono)
            if (now > 0 and mode not in (READY, RETURN) and active
                    and active.phase not in ('operator_wait', 'cancelling') and not active.recovering):
                bridge.cancel(now, mono)
        except sqlite3.Error:
            self.node.log('warn', 'P1 battery check storage failure')
            return
        dock = self.node.dock_state(mono)[0]
        data = dict(level=level, charging=charging, mode=mode, budget=BUDGET,
                    injected=self.sim, dock=dock, active=self.queue.active,
                    waiting=self.queue.waiting, event=self.last_event,
                    dropped=self.queue.dropped[-1] if self.queue.dropped else None)
        self.publish(data)

    def publish(self, data):
        from std_msgs.msg import String
        self.pub.publish(String(data=json.dumps(data, allow_nan=False)))
