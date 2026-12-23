"""
pi_link_check 시험. 가짜 메시지·가짜 발행자만 쓴다 (Pi·카메라 없음).

ROS 시험은 이 PC 안(LOCALHOST)의 따로 정한 도메인에서만 돈다. ROS 와 install 을 source 하지
않았으면 건너뛴다.
"""

import json
import os
from pathlib import Path
import subprocess
import sys
import time
from types import SimpleNamespace as NS

import pytest

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))

import pi_link_check as pc  # noqa: E402,I100

JPEG = b'\xff\xd8\xff' + b'x' * 20 + b'\xff\xd9'
IMAGE_TOPIC = '/camera/image_raw/compressed'


def stat(kind='image', reliability='best_effort', check=pc.check_image):
    return pc.StreamStats('/t', kind, reliability, check)


def image(data=JPEG, fmt='jpeg'):
    return NS(format=fmt, data=data)


def healthy(s, now=10.0):
    s.see_publishers([(pc.TYPE_NAMES[s.kind], False)])
    s.receive(image(), now - 0.2)
    s.receive(image(), now - 0.1)
    return s


def test_healthy_stream():
    r = healthy(stat()).result(10.0)
    assert r['ok'] and r['count'] == 2 and r['max_gap_sec'] == 0.1 and r['age_sec'] == 0.1


def test_missing_publisher_and_sample():
    r = stat().result(10.0)
    assert not r['ok'] and r['problems'] == ['발행자 없음', '수신 없음']


def test_stale_and_publisher_gone():
    s = healthy(stat())
    s.see_publishers([])
    text = ' '.join(s.result(13.0)['problems'])
    assert '끊김' in text and '사라짐' in text


def test_single_sample_is_not_ok():
    s = stat()
    s.see_publishers([(pc.TYPE_NAMES['image'], False)])
    s.receive(image(), 9.9)
    assert '1개뿐' in s.result(10.0)['problems'][0]


def test_late_first_sample_is_warned():
    s = stat()
    s.started = 2.0
    r = healthy(s).result(10.0)
    assert r['ok'] and r['first_sec'] == 7.8 and '첫 수신' in r['warnings'][0]


def test_mid_gap_is_warning_only():
    s = healthy(stat(), now=5.0)
    s.receive(image(), 9.9)
    r = s.result(10.0)
    assert r['ok'] and any('수신이 없었음' in w for w in r['warnings'])


def test_multiple_publishers():
    s = healthy(stat())
    s.see_publishers([(pc.TYPE_NAMES['image'], False)] * 2)
    assert '발행자가 2개' in s.result(10.0)['problems'][0]


def test_wrong_type_and_qos():
    s = stat('odom', 'reliable', pc.check_odom)
    s.see_publishers([('std_msgs/msg/String', True)])
    text = ' '.join(s.result(10.0)['problems'])
    assert '타입 불일치' in text and 'QoS 비호환' in text


def test_best_effort_publisher_is_fine_for_best_effort_subscription():
    s = stat()
    s.see_publishers([(pc.TYPE_NAMES['image'], True)])
    s.receive(image(), 9.8)
    s.receive(image(), 9.9)
    assert s.result(10.0)['ok']


@pytest.mark.parametrize('msg', [
    image(b''), image(b'\xff\xd8abc'), image(b'abcd\xff\xd9'), image(fmt='png')])
def test_bad_jpeg(msg):
    s = healthy(stat())
    s.receive(msg, 9.95)
    r = s.result(10.0)
    assert not r['ok'] and r['invalid'] == 1


@pytest.mark.parametrize('data,fmt', [
    (JPEG, 'jpeg'), (JPEG, 'rgb8; jpeg compressed bgr8'), (JPEG + b'\x00' * 500, 'jpg'),
    (b'\xff\xd8xx\xff\xd9', 'jpeg'), (b'\xff\xd8\xff', 'jpeg'), (b'', 'jpeg'), (JPEG, 'png')])
def test_jpeg_verdict_matches_telemetry_server(data, fmt):
    sys.path.insert(0, str(HERE.parents[1] / 'src' / 'robot_mission'))
    from robot_mission.telemetry_server import jpeg_problem
    msg = image(data, fmt)
    assert bool(pc.check_image(msg)[0]) == (jpeg_problem(msg) is not None)


def test_jpeg_with_zero_padding():
    assert pc.check_image(image(JPEG + b'\x00' * 500)) == ([], [])


def status(**change):
    values = {'pose_valid': True, 'battery_percent': 50.0, 'stop_reason': 0,
              'header': NS(frame_id='map'),
              'pose': NS(position=NS(x=0.0, y=0.0, z=0.0),
                         orientation=NS(x=0.0, y=0.0, z=0.0, w=1.0))} | change
    return NS(**values)


def test_status_checks():
    assert pc.check_status(status()) == ([], [])
    errors, warnings = pc.check_status(status(pose_valid=False, battery_percent=float('nan')))
    assert not errors and len(warnings) == 2
    assert pc.check_status(status(header=NS(frame_id='odom')))[0]
    assert pc.check_status(status(stop_reason=9))[0]


def test_stop_reason_and_odom():
    assert pc.check_stop_reason(NS(data=0)) == ([], [])
    assert pc.check_stop_reason(NS(data=2))[1]
    assert pc.check_stop_reason(NS(data=7))[0]
    bad = NS(pose=NS(pose=NS(position=NS(x=float('inf'), y=0.0))),
             twist=NS(twist=NS(linear=NS(x=0.0, y=0.0), angular=NS(z=0.0))))
    assert pc.check_odom(bad)[0]


def test_camera_ids_and_source_status():
    ids = pc.expected_camera_ids()
    assert ids == {'/perception/observations': 'raspbot_cam_0',
                   '/perception/cctv/observations': 'cctv_0'}
    assert pc.check_observations(NS(camera_id='cctv_0', source_status=1), 'cctv_0') == ([], [])
    errors, _ = pc.check_observations(NS(camera_id='raspbot_cam_0', source_status=2), 'cctv_0')
    assert len(errors) == 2


def test_stream_selection():
    topics = [t for t, _, _ in pc.streams(cctv=False, observations=True)]
    assert '/perception/observations' in topics and not any('cctv' in t for t in topics)
    assert len(pc.streams(cctv=True, observations=True)) == 7
    assert len(pc.streams()) == 5


def test_environment_hides_peer_addresses():
    result = pc.environment({'ROS_AUTOMATIC_DISCOVERY_RANGE': 'LOCALHOST',
                             'ROS_STATIC_PEERS': '192.0.2.1'})
    assert result['local_only'] and '192.0.2.1' not in json.dumps(result)


def test_missing_ros_returns_2(capsys):
    def no_ros(stats, seconds):
        raise ImportError('no rclpy')
    assert pc.main(['--seconds', '2'], collect=no_ros) == 2
    assert 'source' in capsys.readouterr().err


def test_main_fails_when_nothing_arrives(capsys):
    assert pc.main(['--json', '--no-cctv'], collect=lambda s, seconds: 10.0) == 1
    report = json.loads(capsys.readouterr().out)
    assert report['verdict'] == 'FAIL' and len(report['streams']) == 4


@pytest.mark.parametrize('value', ['0', '1', '61', 'nan', 'inf'])
def test_seconds_is_bounded(value):
    with pytest.raises(SystemExit):
        pc.main(['--seconds', value], collect=lambda s, seconds: 0.0)


# ---- 이 PC 안에서만 도는 ROS 시험 ----

@pytest.fixture
def ros(monkeypatch):
    pytest.importorskip('rclpy')
    pytest.importorskip('project_robot_interfaces.msg')
    import rclpy
    monkeypatch.setenv('ROS_AUTOMATIC_DISCOVERY_RANGE', 'LOCALHOST')
    monkeypatch.setenv('ROS_DOMAIN_ID', str(45 + os.getpid() % 31))
    monkeypatch.delenv('ROS_STATIC_PEERS', raising=False)
    rclpy.init(args=[])
    node = rclpy.create_node('pi_link_check_test_pub')
    yield node
    node.destroy_node()
    rclpy.try_shutdown()


def run_tool(publishers, *args):
    """도구를 하위 프로세스로 돌리며 그동안 가짜 메시지를 10 Hz 로 낸다."""
    proc = subprocess.Popen(
        [sys.executable, str(HERE / 'pi_link_check.py'), '--seconds', '4', '--json', *args],
        stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True)
    deadline = time.monotonic() + 30
    try:
        while proc.poll() is None and time.monotonic() < deadline:
            for pub, msg in publishers:
                pub.publish(msg)
            time.sleep(0.1)
        out, err = proc.communicate(timeout=5)
    finally:
        proc.kill()
    assert out, err
    return proc.returncode, {s['topic']: s for s in json.loads(out)['streams']}


def fake_publishers(node, observation_camera='raspbot_cam_0'):
    from nav_msgs.msg import Odometry
    from project_robot_interfaces.msg import RobotStatus, TargetObservationArray
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import CompressedImage
    from std_msgs.msg import UInt8

    status_msg = RobotStatus(pose_valid=True, battery_percent=50.0)
    status_msg.header.frame_id = 'map'
    items = (
        (CompressedImage, IMAGE_TOPIC, qos_profile_sensor_data,
         CompressedImage(format='jpeg', data=JPEG)),
        (RobotStatus, '/robot/status', 10, status_msg),
        (Odometry, '/odom', 10, Odometry()),
        (UInt8, '/safety/stop_reason', 10, UInt8(data=0)),
        (TargetObservationArray, '/perception/observations', 10,
         TargetObservationArray(camera_id=observation_camera, source_status=1)),
    )
    return [(node.create_publisher(kind, topic, qos), msg) for kind, topic, qos, msg in items]


def test_ros_all_inputs_ok(ros):
    code, streams = run_tool(fake_publishers(ros), '--no-cctv', '--include-observations')
    assert code == 0, streams
    assert all(s['ok'] and s['count'] > 5 for s in streams.values())


def test_ros_failures(ros):
    from nav_msgs.msg import Odometry
    from rclpy.qos import qos_profile_sensor_data
    publishers = fake_publishers(ros, observation_camera='cctv_0')
    ros.destroy_publisher(publishers[2][0])          # /odom 을 best_effort 발행으로 바꾼다
    publishers[2] = (ros.create_publisher(Odometry, '/odom', qos_profile_sensor_data), Odometry())
    ros.create_publisher(type(publishers[3][1]), '/safety/stop_reason', 10)     # 두 번째 발행자
    code, streams = run_tool(publishers, '--include-observations')
    assert code == 1
    assert 'QoS 비호환' in ' '.join(streams['/odom']['problems'])
    assert '발행자가 2개' in ' '.join(streams['/safety/stop_reason']['problems'])
    assert 'camera_id' in ' '.join(streams['/perception/observations']['problems'])
    assert '발행자 없음' in streams['/cctv/image_raw/compressed']['problems']
    assert streams[IMAGE_TOPIC]['ok']
