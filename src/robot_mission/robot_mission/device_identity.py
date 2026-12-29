"""Device inventory and read-only Linux measurements. No ROS or network startup."""
import hashlib
import json
import math
import re
import socket
import uuid
from pathlib import Path

import psutil

ID = re.compile(r'[A-Za-z0-9_][A-Za-z0-9_-]{0,47}')
TOKEN = re.compile(r'[a-f0-9]{32}')
REQUEST = '/mission/devices/request'
REPORT = '/mission/devices/report'
STATUS = '/mission/devices/status'
SIGNALS = {
    '/odom': 'nav_msgs/msg/Odometry',
    '/tf': 'tf2_msgs/msg/TFMessage',
    '/tf_static': 'tf2_msgs/msg/TFMessage',
    '/navigate_to_pose/_action/status': 'action_msgs/msg/GoalStatusArray',
    '/safety/stop_reason': 'std_msgs/msg/UInt8',
    '/cmd_vel_nav': 'geometry_msgs/msg/Twist',
    '/mission/heartbeat': 'std_msgs/msg/String',
    '/safety/estop': 'std_msgs/msg/Bool',
    '/cmd_vel': 'geometry_msgs/msg/Twist',
    '/cmd_vel_teleop': 'geometry_msgs/msg/Twist',
    '/cmd_vel_safe': 'geometry_msgs/msg/Twist',
    '/ultrasonic': 'sensor_msgs/msg/LaserScan',
    '/battery_state': 'sensor_msgs/msg/BatteryState',
    '/camera/image_raw/compressed': 'sensor_msgs/msg/CompressedImage',
    '/cctv/image_raw/compressed': 'sensor_msgs/msg/CompressedImage',
}


def valid_text(value):
    """Limit strings displayed in the monitor."""
    return isinstance(value, str) and 0 < len(value) <= 128 and value.isprintable()


def _unique_keys(pairs):
    result = {}
    for key, value in pairs:
        if key in result:
            raise ValueError(f'장비 설정에 중복 키가 있습니다 {key!r}')
        result[key] = value
    return result


def load_inventory(path):
    """Validate locally configured assignments without guessing missing fields."""
    with Path(path).open(encoding='utf-8') as stream:
        data = json.load(stream, object_pairs_hook=_unique_keys)
    if not isinstance(data, dict) or not data:
        raise ValueError('장비 목록이 비어 있습니다')
    boards = set()
    for name, item in data.items():
        if (not ID.fullmatch(name) or not isinstance(item, dict)
                or set(item) - {'board_id', 'watch'} != {
                    'role', 'model_prefix', 'camera_id', 'robot_id'}
                or ('board_id' in item and (not isinstance(item['board_id'], str)
                                            or not TOKEN.fullmatch(item['board_id'])))
                or not all(valid_text(item[k]) for k in ('role', 'model_prefix'))
                or any(item[k] is not None and not valid_text(item[k])
                       for k in ('robot_id', 'camera_id'))):
            raise ValueError(f'장비 설정 오류 {name!r}')
        if 'board_id' in item:
            if item['board_id'] in boards:
                raise ValueError(f'여러 장비에 같은 board_id가 등록되었습니다 {name!r}')
            boards.add(item['board_id'])
        watch = item.get('watch', [])
        if (not isinstance(watch, list) or not all(isinstance(t, str) and t in SIGNALS
                                                   for t in watch)
                or len(watch) != len(set(watch))):
            raise ValueError(f'수신 토픽 설정 오류 {name!r}')
    return data


def matches(model, prefix):
    """Match a model family while keeping Pi 4 distinct from e.g. Pi 400."""
    return model == prefix or (model or '').startswith(prefix + ' ')


def read_text(path):
    """Return None for absent, unreadable or invalid hardware metadata."""
    try:
        text = path.read_text(encoding='utf-8').strip('\x00 \t\n')
    except (OSError, UnicodeError):
        return None
    return text if valid_text(text) else None


def measure(read):
    """Leave missing or non-finite measurements unknown."""
    try:
        value = float(read())
        return round(value, 1) if math.isfinite(value) else None
    except (OSError, TypeError, ValueError, IndexError, psutil.Error):
        return None


class Device:
    """One Pi responder. Model is measured independently from its assigned role."""

    def __init__(self, inventory, device_id='', root=Path('/'), metrics=psutil,
                 hostname=socket.gethostname):
        """Resolve one local assignment and collect process-stable metadata."""
        self.root = root
        self.metrics = metrics
        self.model = (read_text(root / 'proc/device-tree/model')
                      or read_text(root / 'sys/firmware/devicetree/base/model'))
        serial = (read_text(root / 'proc/device-tree/serial-number')
                  or read_text(root / 'sys/firmware/devicetree/base/serial-number'))
        self.board_id = None
        if serial and re.fullmatch(r'[0-9a-fA-F]+', serial) and int(serial, 16):
            key = ('robot_mission:board:' + serial.lower()).encode()
            self.board_id = hashlib.sha256(key).hexdigest()[:32]
        pinned = [key for key, cfg in inventory.items()
                  if self.board_id and cfg.get('board_id') == self.board_id]
        if device_id and pinned and device_id not in pinned:
            raise ValueError(f'이 보드는 {pinned[0]}에 등록되어 있습니다')
        if not device_id:
            candidates = pinned or [key for key, cfg in inventory.items()
                                    if matches(self.model, cfg['model_prefix'])]
            if len(candidates) != 1:
                raise ValueError(f'모델로 장비를 특정할 수 없습니다. device_id를 지정하세요 '
                                 f'({", ".join(candidates or inventory)})')
            device_id = candidates[0]
        if device_id not in inventory:
            raise ValueError(f'등록되지 않은 장비 {device_id!r}')
        self.name = device_id
        self.instance = uuid.uuid4().hex
        self.boot = read_text(root / 'proc/sys/kernel/random/boot_id')
        self.hostname = hostname()
        self.last_request = None
        measure(metrics.cpu_percent)  # prime non-blocking sample

    def respond(self, request):
        """Only a fresh, well-formed C request produces a report."""
        if not TOKEN.fullmatch(request) or request == self.last_request:
            return None
        self.last_request = request
        temp = self.root / 'sys/class/thermal/thermal_zone0/temp'
        uptime = self.root / 'proc/uptime'
        return {
            'request': request, 'device_id': self.name, 'instance': self.instance,
            'hardware_model': self.model, 'hostname': self.hostname, 'boot_id': self.boot,
            'board_id': self.board_id,
            'temperature_c': measure(lambda: float(read_text(temp)) / 1000),
            'cpu_percent': measure(self.metrics.cpu_percent),
            'memory_percent': measure(lambda: self.metrics.virtual_memory().percent),
            'uptime_sec': measure(lambda: uptime.read_text().split()[0]),
        }
