"""C-side polling and device state, independent of ROS time and mission control."""
import json
import time
import uuid

from robot_mission.device_identity import ID, SIGNALS, TOKEN, matches, valid_text

PERIOD = 2.0
TIMEOUT = 6.0
LIMITS = {'temperature_c': (-100, 250), 'cpu_percent': (0, 100),
          'memory_percent': (0, 100), 'uptime_sec': (0, 1e11)}


def decode(raw):
    """Accept only known fields, finite readings and bounded identifiers."""
    if len(raw) > 2048:
        return None
    try:
        msg = json.loads(raw)
    except (ValueError, RecursionError):
        return None
    if not isinstance(msg, dict) or set(msg) - {'rx'} != set(LIMITS) | {
            'request', 'device_id', 'instance', 'hardware_model', 'hostname', 'boot_id',
            'board_id'}:
        return None
    if 'rx' in msg:
        rx = msg['rx']
        if (not isinstance(rx, dict) or not set(rx) <= SIGNALS.keys()
                or any(n is not None and (type(n) is not int or not 0 <= n <= 2**31)
                       for n in rx.values())):
            return None
    board = msg['board_id']
    if board is not None and (not isinstance(board, str) or not TOKEN.fullmatch(board)):
        return None
    for key, pattern in (('request', TOKEN), ('instance', TOKEN), ('device_id', ID)):
        if not isinstance(msg[key], str) or not pattern.fullmatch(msg[key]):
            return None
    if not valid_text(msg['hostname']):
        return None
    for key in ('hardware_model', 'boot_id'):
        if msg[key] is not None and not valid_text(msg[key]):
            return None
    for key, (low, high) in LIMITS.items():
        value = msg[key]
        if value is not None and (type(value) not in (int, float) or not low <= value <= high):
            return None
    return msg


class Registry:
    """Track the current request and independent responders per configured device."""

    def __init__(self, inventory, clock=time.monotonic):
        """Create an empty, in-memory monitor session."""
        self.inventory = inventory
        self.pinned = {item['board_id']: name for name, item in inventory.items()
                       if 'board_id' in item}
        self.clock = clock
        self.started = clock()
        self.request = None
        self.sent = self.started
        self.latest = {name: {} for name in inventory}
        self.last_seen = {}
        self.last_boot = {}
        self.reboots = dict.fromkeys(inventory, 0)

    def poll(self):
        """Supersede previous polls so delayed responses cannot revive an offline Pi."""
        self.sent = self.clock()
        self.request = uuid.uuid4().hex
        return self.request

    def _expire(self, now):
        for group in self.latest.values():
            for instance, (seen, _) in list(group.items()):
                if now - seen >= TIMEOUT:
                    del group[instance]

    def accept(self, raw):
        """Ignore malformed, unregistered, repeated and previous-session reports."""
        msg = decode(raw)
        now = self.clock()
        if not msg or msg['request'] != self.request or now - self.sent >= PERIOD:
            return False
        name = msg['device_id']
        if name not in self.inventory:
            return False
        self._expire(now)
        group = self.latest[name]
        instance = msg['instance']
        # Two live reporters suffice to flag a conflict. Bound memory per device.
        if instance in group and group[instance][1]['request'] == self.request:
            return False
        if instance not in group and len(group) >= 2:
            del group[min(group, key=lambda k: group[k][0])]
        group[instance] = (now, msg)
        self.last_seen[name] = now
        if len(group) == 1 and msg['boot_id']:
            if name in self.last_boot and self.last_boot[name] != msg['boot_id']:
                self.reboots[name] += 1
            self.last_boot[name] = msg['boot_id']
        return True

    def snapshot(self):
        """Keep connection state, assignment and reported hardware distinct."""
        now = self.clock()
        self._expire(now)
        result = {}
        owners = {}
        for name, group in self.latest.items():
            for _, msg in group.values():
                if msg['board_id']:
                    owners.setdefault(msg['board_id'], set()).add(name)
        for name, cfg in self.inventory.items():
            group = self.latest[name]
            seen = self.last_seen.get(name)
            age = None if seen is None else round(now - seen, 2)
            report = None
            if not group:
                state = 'WAITING' if seen is None and now - self.started < TIMEOUT else 'OFFLINE'
            elif len(group) > 1:
                state = 'DUPLICATE'
            else:
                _, msg = next(iter(group.values()))
                report = {k: v for k, v in msg.items() if k != 'request'}
                model = msg['hardware_model']
                board = msg['board_id']
                if board and len(owners[board]) > 1:
                    state = 'BOARD_CONFLICT'
                    report = None
                elif self.pinned.get(board, name) != name:
                    state = 'BOARD_MISMATCH'
                elif 'board_id' in cfg and cfg['board_id'] != board:
                    state = 'BOARD_MISMATCH' if msg['board_id'] else 'UNKNOWN_BOARD'
                elif not model:
                    state = 'UNKNOWN_MODEL'
                elif not matches(model, cfg['model_prefix']):
                    state = 'MODEL_MISMATCH'
                elif 'rx' in msg and set(msg['rx']) != set(cfg.get('watch', [])):
                    state = 'WATCH_MISMATCH'
                else:
                    state = 'ONLINE'
            result[name] = dict(**cfg, state=state, age_sec=age, report=report,
                                boot_changes=self.reboots[name])
        return result
