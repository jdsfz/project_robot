"""One supervised A HIL stack. Explicit mock/lifted choice, no existing driver takeover."""
# Sync 01에서 A 드라이버(real.launch.py, 네임스페이스 hil)를 띄우는 유일한 파일이다. CCTV·출동 경로와 운영 도메인 40에는 닿지 않는다.
# mock은 하드웨어 없는 모의 드라이버, lifted는 차체를 공중에 고정한 실물 구동기다. 둘 다 명시 선택, 도메인 219, LOCALHOST일 때만 시작한다.
# 시작 전에 다른 드라이버, I2C 점유, 스로틀링, 65 °C를 확인하고 A 피드백(odom·초음파)이 0.25초 끊기면 멈춘다. 정지 판단은 A 안전 계층이 하며 도메인 40의 정지 버튼은 이 경로에 오지 않는다.
from contextlib import contextmanager
import os
from pathlib import Path
import signal
import subprocess
import sys
import time

from hil_receiver import ZERO


def separate_mock(pid):
    """A known mock launch on domain 40 has no hardware and no path to /hil."""
    import yaml
    proc = Path('/proc')/str(pid)
    if b'ROS_DOMAIN_ID=40' not in (proc/'environ').read_bytes().split(b'\0'):
        return False
    args = (proc/'cmdline').read_bytes().decode().split('\0')
    files = [Path(args[i+1]) for i, arg in enumerate(args) if arg == '--params-file']
    if not files or any(v.startswith('mock:=') for v in args):
        return False
    params = yaml.safe_load(files[-1].read_text())
    return params.get('/**', {}).get('ros__parameters', {}).get('mock') is True


def launch(mode):
    from ament_index_python.packages import get_package_share_directory
    from gazebo_launch import (graceful_only, LaunchDescription, LaunchService,
                               IncludeLaunchDescription, PythonLaunchDescriptionSource)
    if mode not in ('mock', 'lifted') or os.environ.get('ROS_DOMAIN_ID') != '219':
        raise RuntimeError('requires explicit HIL mode and domain')
    if os.getenv('ROS_AUTOMATIC_DISCOVERY_RANGE') != 'LOCALHOST':
        raise RuntimeError('HIL requires localhost')
    others = subprocess.run(['pgrep', '-x', 'raspbot_driver'], capture_output=True, text=True)
    if others.returncode not in (0, 1) or not all(
            separate_mock(pid) for pid in others.stdout.split()):
        raise RuntimeError('another driver not verified as separate mock')
    if subprocess.run(['fuser', '/dev/i2c-1']).returncode != 1:
        raise RuntimeError('board in use')
    if subprocess.check_output(['vcgencmd', 'get_throttled']).strip() != b'throttled=0x0':
        raise RuntimeError('Pi throttling')
    if not 0 < int(Path('/sys/class/thermal/thermal_zone0/temp').read_text()) < 65000:
        raise RuntimeError('HIL temperature')
    path = Path(get_package_share_directory('raspbot_bringup'))/'launch/real.launch.py'
    args = dict(namespace='hil', camera='false', mock='true' if mode == 'mock' else 'false')
    with graceful_only():
        service = LaunchService(noninteractive=True)
        service.include_launch_description(LaunchDescription([IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(path)), launch_arguments=args.items())]))
        return service.run()


@contextmanager
def stack(mode):
    from hil_a import AInput
    import rclpy
    from sensor_msgs.msg import LaserScan
    from nav_msgs.msg import Odometry
    if mode not in ('mock', 'lifted') or os.environ.get('ROS_DOMAIN_ID') != '219':
        raise RuntimeError('invalid A mode')
    # Inspect the private graph before starting a driver. No publishers left behind.
    rclpy.init(args=[])
    check = rclpy.create_node('sync_inspect', enable_rosout=False)
    try:
        until = time.monotonic()+2.
        while time.monotonic() < until:
            rclpy.spin_once(check, timeout_sec=.05)
        if check.get_node_names() != ['sync_inspect']:
            raise RuntimeError('HIL domain already used')
    finally:
        check.destroy_node()
        rclpy.shutdown()
    driver = subprocess.Popen([sys.executable, __file__, mode], stdin=subprocess.DEVNULL,
                              stdout=sys.stderr)
    try:
        # Wait for driver initialization (including servo startup) before the
        # existing AInput interlock window. No control publishers during setup.
        rclpy.init(args=[])
        probe = rclpy.create_node('sync_wait', enable_rosout=False)
        try:
            until = time.monotonic() + 8.
            while not (probe.count_publishers('/hil/odom') and
                       probe.count_publishers('/hil/safety/stop_reason')):
                if driver.poll() is not None or time.monotonic() >= until:
                    raise RuntimeError('driver startup incomplete')
                rclpy.spin_once(probe, timeout_sec=.05)
        finally:
            probe.destroy_node()
            rclpy.shutdown()
        output = AInput(mode == 'mock')
        try:
            cache = {}
            def record(key, msg):
                cache[key] = time.monotonic(), msg
            for key, cls in [('odom', Odometry), ('ultrasonic', LaserScan)]:
                output.node.create_subscription(cls, key, lambda m, k=key: record(k, m), 1)
            until = time.monotonic()+4.
            while len(cache) < 2 or not output.ready():
                if time.monotonic() > until or driver.poll() is not None:
                    raise RuntimeError('A feedback not ready')
                rclpy.spin_once(output.node, timeout_sec=.01)

            def apply(target):
                for _ in range(6):
                    rclpy.spin_once(output.node, timeout_sec=0.)
                now = time.monotonic()
                if driver.poll() is not None or not output.ready() or any(
                        now-cache[key][0] >= .25 for key in cache):
                    raise RuntimeError(('A feedback lost', output.reason))
                scan = cache['ultrasonic'][1]
                if not scan.ranges or not scan.ranges[0] >= scan.range_min:
                    raise RuntimeError('invalid ultrasonic feedback')
                output(target)
                pose = cache['odom'][1].pose.pose.position
                safe = cache['odom'][1].twist.twist
                return dict(a_mode=mode, a_estimated_xy=[pose.x, pose.y],
                            a_odom_velocity=[safe.linear.x, safe.linear.y, safe.angular.z],
                            a_reason=output.reason)
            apply.a_mode = mode
            yield apply
        finally:
            try:
                output(ZERO)
            finally:
                output.close()
    finally:
        if driver.poll() is None:
            driver.send_signal(signal.SIGINT)
        if driver.wait() != 0:
            raise RuntimeError('A launch reported failure')


if __name__ == '__main__':
    raise SystemExit(launch(sys.argv[1]))
