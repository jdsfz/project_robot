"""
CCTV 영상 시험 (작업 19, D-09): 꺼짐이면 구독이 없고, 켜면 raw·compressed를 받아 /api/cctv.jpg로 준다.

실제 ConsoleNode를 같은 프로세스에서 띄워 발행자와 함께 돌린다 (test_camera_fps와 같은 방식).
"""
from http.client import HTTPConnection
import json
import os
import time

import pytest

TOPIC = '/cctv/image_raw'


def _start(args):
    os.environ['ROS_DOMAIN_ID'] = '96'
    import rclpy
    rclpy.init(args=['--ros-args', '-p', 'http_port:=0'] + args)


def _stop(node=None, *others):
    import rclpy
    for n in others:
        n.destroy_node()
    if node is not None:
        node.server.shutdown()
        node.server.server_close()
        node.destroy_node()
    rclpy.try_shutdown()


def _get(node, path):
    conn = HTTPConnection('127.0.0.1', node.server.server_address[1], timeout=5)
    conn.request('GET', path)
    r = conn.getresponse()
    out = (r.status, dict(r.getheaders()), r.read())
    conn.close()
    return out


class Rig:
    """노드 + 발행 노드 + 실행기."""

    def __init__(self, args, msg_type=None, topic=TOPIC):
        import rclpy
        from rclpy.executors import SingleThreadedExecutor
        from robot_console.console_node import ConsoleNode
        _start(args)
        self.node = ConsoleNode()
        self.pubnode = rclpy.create_node('cctv_pub_test')
        self.pub = self.pubnode.create_publisher(msg_type, topic, 5) if msg_type else None
        self.ex = SingleThreadedExecutor()
        self.ex.add_node(self.node)
        self.ex.add_node(self.pubnode)

    def spin(self, seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            self.ex.spin_once(timeout_sec=0.02)

    def publish(self, msg, count=5, gap=0.05):
        for _ in range(count):
            self.pub.publish(msg)
            self.spin(gap)

    def close(self):
        _stop(self.node, self.pubnode)


def _raw_msg(sec=12, nanosec=500_000_000):
    from sensor_msgs.msg import Image
    m = Image()
    m.header.stamp.sec, m.header.stamp.nanosec = sec, nanosec
    m.header.frame_id = 'cctv_optical_frame'
    m.height, m.width, m.encoding, m.step = 4, 6, 'rgb8', 18
    m.data = bytes(72)
    return m


def _jpeg_msg():
    import cv2
    import numpy as np
    from sensor_msgs.msg import CompressedImage
    ok, buf = cv2.imencode('.jpg', np.zeros((8, 8, 3), np.uint8))
    assert ok
    m = CompressedImage()
    m.header.stamp.sec = 3
    m.format = 'jpeg'
    m.data = buf.tobytes()
    return m


@pytest.fixture
def off():
    rig = Rig([])
    yield rig
    rig.close()


def test_off_by_default_makes_no_subscription(off):
    node = off.node
    assert node.cctv_topic == '' and node.cctv_sub is None
    topics = [i[0] for i in node.get_topic_names_and_types()]
    assert not any('cctv' in t for t in topics)      # 구독이 없으니 그래프에도 없다
    assert [s for s in node.subscriptions if 'cctv' in s.topic_name] == []


def test_off_is_disabled_not_stale(off):
    state = off.node.state()
    cc = state['shared']['cctv']
    assert (cc['enabled'], cc['status'], cc['rx_hz']) == (False, 'never', None)
    assert state['cctv']['enabled'] is False
    time.sleep(0.1)
    assert state['attention'] == [] or all(a.get('input') != 'cctv' for a in state['attention'])


def test_off_http_is_404(off):
    assert _get(off.node, '/api/cctv.jpg')[0] == 404
    assert _get(off.node, '/api/cctv.jpg?after=0')[0] == 404
    assert _get(off.node, '/api/cctv.jpg?after=abc')[0] == 400      # after는 먼저 검사한다
    assert _get(off.node, '/api/camera.jpg?robot=r1')[0] == 404     # 카메라는 그대로


@pytest.mark.parametrize('args', [['-p', 'cctv_transport:=jpeg'], ['-p', 'cctv_transport:=Raw']])
def test_bad_transport_refuses_to_start(args):
    from robot_console.console_node import ConsoleNode
    _start(args)
    try:
        with pytest.raises(ValueError, match='cctv_transport'):
            ConsoleNode()
    finally:
        _stop()


def test_raw_cctv_received_and_served():
    from sensor_msgs.msg import Image
    rig = Rig(['-p', f'cctv_topic:={TOPIC}', '-p', 'cctv_name:=CCTV · cctv_0'], Image)
    try:
        assert [s.topic_name for s in rig.node.subscriptions if 'cctv' in s.topic_name] == [TOPIC]
        rig.publish(_raw_msg())
        st = rig.node.state()
        cc = st['shared']['cctv']
        assert cc['enabled'] and cc['status'] == 'ok'
        assert cc['value']['stamp'] == pytest.approx(12.5)           # 영상 헤더 stamp 그대로
        assert (cc['value']['width'], cc['value']['height']) == (6, 4)
        assert cc['value']['frame_id'] == 'cctv_optical_frame'
        assert cc['rx_hz'] is not None and cc['rx_hz'] > 5
        assert st['cctv'] == {'enabled': True, 'topic': TOPIC, 'transport': 'raw',
                              'name': 'CCTV · cctv_0'}
        code, headers, body = _get(rig.node, '/api/cctv.jpg')
        assert code == 200 and body.startswith(b'\xff\xd8')
        seq = rig.node.cctv_frames.latest(('cctv',))[0]
        code, headers, body = _get(rig.node, '/api/cctv.jpg?after=0')
        assert code == 200 and headers['Content-Type'] == 'image/jpeg' and 'X-Frame-Seq' in headers
        # 새 프레임이 없으면 camera_wait_sec 뒤 204
        latest = headers['X-Frame-Seq']
        t0 = time.monotonic()
        assert _get(rig.node, f'/api/cctv.jpg?after={latest}')[0] == 204
        assert time.monotonic() - t0 >= rig.node.camera_wait_sec * 0.8
        assert int(latest) >= seq
    finally:
        rig.close()


def test_conversion_once_per_frame_and_load_free_second_request():
    from sensor_msgs.msg import Image
    rig = Rig(['-p', f'cctv_topic:={TOPIC}'], Image)
    try:
        rig.publish(_raw_msg(), count=1)
        before = rig.node.cctv_frames.conversions
        for _ in range(3):
            assert _get(rig.node, '/api/cctv.jpg')[0] == 200
        assert rig.node.cctv_frames.conversions == before + 1
        assert rig.node.frames.conversions == 0                       # 카메라 저장소와 섞이지 않는다
    finally:
        rig.close()


def test_compressed_cctv_passes_jpeg_through():
    from sensor_msgs.msg import CompressedImage
    rig = Rig(['-p', f'cctv_topic:={TOPIC}/compressed', '-p', 'cctv_transport:=compressed'],
              CompressedImage, f'{TOPIC}/compressed')
    try:
        msg = _jpeg_msg()
        rig.publish(msg)
        cc = rig.node.state()['shared']['cctv']
        assert cc['status'] == 'ok' and cc['value']['transport'] == 'compressed'
        assert cc['value']['width'] is None                           # 압축에는 해상도가 없다
        code, _, body = _get(rig.node, '/api/cctv.jpg?after=0')
        assert code == 200 and body == bytes(msg.data)                # 다시 인코딩하지 않음
    finally:
        rig.close()


def test_stale_after_timeout_then_off_never_stale():
    from sensor_msgs.msg import Image
    rig = Rig(['-p', f'cctv_topic:={TOPIC}', '-p', 'timeouts.cctv:=0.3'], Image)
    try:
        assert rig.node.state()['shared']['cctv']['status'] == 'never'   # 받기 전은 단절이 아님
        rig.publish(_raw_msg(), count=2)
        assert rig.node.state()['shared']['cctv']['status'] == 'ok'
        rig.spin(0.6)
        st = rig.node.state()
        assert st['shared']['cctv']['status'] == 'stale'
        assert any(a['kind'] == 'input_stale' and 'cctv' in a['inputs'] for a in st['attention'])
    finally:
        rig.close()


def test_page_has_cctv_swap_and_disabled_text():
    from pathlib import Path
    page = (Path(__file__).resolve().parents[1] / 'web' / 'index.html').read_text('utf-8')
    for needle in ('/api/cctv.jpg', 'id="cctv"', '꺼짐 (설정 없음)', 'cctvbig', 'cctvSwap'):
        assert needle in page
    assert json.dumps('영상원 미정') not in page and '영상원 미정' not in page.split('<script')[0]
