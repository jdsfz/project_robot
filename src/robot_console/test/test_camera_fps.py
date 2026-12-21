"""작업 15: 카메라 프레임 저장·대기, after API, 파라미터 거부, QoS 폴백 (C-D2, D 수용 12-21)."""
from http.client import HTTPConnection
from http.server import ThreadingHTTPServer
import os
import threading
import time

import pytest

from robot_console.camera_frames import (
    FrameStore, parse_after, RESULT_EMPTY, RESULT_FRAME)
from robot_console.camera_image import check_camera_wait, check_reliability
from robot_console.web_api import make_handler

# --- 순수 -----------------------------------------------------------------


@pytest.mark.parametrize('text,value', [('0', 0), ('7', 7), ('9' * 18, 10**18 - 1)])
def test_parse_after_accepts(text, value):
    assert parse_after(text) == value


@pytest.mark.parametrize('text', ['', '-1', '+5', ' 5', '1_0', 'abc', '1.5', '9' * 19, '٣', '５'])
def test_parse_after_rejects(text):
    with pytest.raises(ValueError):
        parse_after(text)


def test_seq_starts_at_one_and_wait_returns_different_frame_at_once():
    st = FrameStore(['r1'])
    assert st.latest('r1') is None
    assert st.put('r1', 'a') == 1 and st.put('r1', 'b') == 2
    t0 = time.monotonic()
    assert st.wait_frame('r1', 1, 1.0) == (RESULT_FRAME, 2, 'b')
    assert st.wait_frame('r1', 0, 1.0)[1] == 2
    assert time.monotonic() - t0 < 0.2


def test_wait_times_out_with_empty_and_when_no_frames():
    st = FrameStore(['r1'])
    t0 = time.monotonic()
    assert st.wait_frame('r1', 0, 0.2) == (RESULT_EMPTY,)           # 프레임이 하나도 없음
    st.put('r1', 'a')
    assert st.wait_frame('r1', 1, 0.2) == (RESULT_EMPTY,)           # 같은 번호는 새 프레임 아님
    assert 0.35 < time.monotonic() - t0 < 1.0


def test_new_frame_wakes_waiter_immediately():
    st = FrameStore(['r1'])
    st.put('r1', 'a')
    out = {}

    def waiter():
        t = time.monotonic()
        out['res'] = st.wait_frame('r1', 1, 5.0)
        out['dt'] = time.monotonic() - t
    th = threading.Thread(target=waiter)
    th.start()
    time.sleep(0.2)
    st.put('r1', 'b')
    th.join(3)
    assert out['res'] == (RESULT_FRAME, 2, 'b') and out['dt'] < 1.0


def test_after_larger_than_server_seq_returns_at_once_after_restart():
    st = FrameStore(['r1'])
    st.put('r1', 'a')
    t0 = time.monotonic()
    assert st.wait_frame('r1', 500, 5.0)[:2] == (RESULT_FRAME, 1)
    assert time.monotonic() - t0 < 0.2


def test_jpeg_converted_once_per_frame_for_many_callers():
    st = FrameStore(['r1'])
    st.put('r1', 'a')
    calls = []

    def conv(msg):
        calls.append(msg)
        time.sleep(0.05)
        return b'JPG', None
    threads = [threading.Thread(target=st.jpeg, args=('r1', 1, 'a', conv)) for _ in range(8)]
    [t.start() for t in threads]
    [t.join() for t in threads]
    assert len(calls) == 1 and st.conversions == 1
    st.put('r1', 'b')
    st.jpeg('r1', 2, 'b', conv)
    assert len(calls) == 2                                       # 다음 프레임은 새로 변환
    st.jpeg('r1', 2, 'b', conv)
    assert len(calls) == 2


def test_failed_conversion_is_cached_too():
    st = FrameStore(['r1'])
    st.put('r1', 'x')
    n = []
    conv = lambda m: (n.append(1), (None, '실패'))[1]  # noqa: E731
    assert st.jpeg('r1', 1, 'x', conv) == (None, '실패')
    assert st.jpeg('r1', 1, 'x', conv) == (None, '실패') and len(n) == 1


def test_rx_hz():
    st = FrameStore(['r1'], rx_window=3.0)
    assert st.rx_hz('r1', 10.0) is None
    for i in range(11):
        st.put('r1', i, now=10.0 + i * 0.1)                       # 10 Hz
    assert st.rx_hz('r1', 11.0) == 10.0
    assert st.rx_hz('r1', 30.0) is None                          # 구간 밖


def test_parameter_checks():
    assert check_reliability('auto') == 'auto'
    for bad in ('Auto', '', 'best-effort', None):
        with pytest.raises(ValueError):
            check_reliability(bad)
    assert check_camera_wait(1.0, 2.0) == 1.0
    for bad in (0, -1.0, 2.0, 3.0):
        with pytest.raises(ValueError):
            check_camera_wait(bad, 2.0)


# --- HTTP --------------------------------------------------------------------


class _Log:
    def error(self, text):
        pass


class _Node:
    """실제 FrameStore를 쓰는 가짜 노드 (변환은 가짜)."""

    page = b''
    max_body_bytes = 4096
    body_read_timeout = 2.0
    camera_wait_sec = 0.3

    def __init__(self):
        self.frames = FrameStore(['r1'])
        self.fail = set()

    def get_logger(self):
        return _Log()

    def camera_jpeg(self, robot_id):
        if not self.frames.known(robot_id):
            raise KeyError(robot_id)
        item = self.frames.latest(robot_id)
        return None if item is None else b'JPG'

    def camera_wait(self, robot_id, after):
        if not self.frames.known(robot_id):
            raise KeyError(robot_id)
        res = self.frames.wait_frame(robot_id, after, self.camera_wait_sec)
        if res[0] != RESULT_FRAME:
            return None
        seq = res[1]
        return seq, self.frames.jpeg(
            robot_id, seq, res[2],
            lambda m: (None, '실패') if seq in self.fail else (b'JPG%d' % seq, None))[0]


@pytest.fixture
def server():
    node = _Node()
    srv = ThreadingHTTPServer(('127.0.0.1', 0), make_handler(node))
    srv.daemon_threads = True
    threading.Thread(target=srv.serve_forever, daemon=True).start()
    yield node, srv.server_address[1]
    srv.shutdown()
    srv.server_close()


def _get(port, query):
    conn = HTTPConnection('127.0.0.1', port, timeout=5)
    conn.request('GET', '/api/camera.jpg' + query)
    r = conn.getresponse()
    out = (r.status, dict(r.getheaders()), r.read())
    conn.close()
    return out


@pytest.mark.parametrize('after', ['-1', 'abc', '9' * 19, '', '1.5'])
def test_http_bad_after_is_400(server, after):
    node, port = server
    node.frames.put('r1', 'a')
    code, headers, _ = _get(port, f'?robot=r1&after={after}')
    assert code == 400 and 'X-Frame-Seq' not in headers


def test_http_200_with_header_and_204_when_nothing_new(server):
    node, port = server
    t0 = time.monotonic()
    assert _get(port, '?robot=r1&after=0')[0] == 204             # 프레임 하나도 없음
    assert time.monotonic() - t0 >= 0.25                         # 기다린 뒤 204 (바쁜 반복 아님)
    node.frames.put('r1', 'a')
    code, headers, body = _get(port, '?robot=r1&after=0')
    assert code == 200 and headers['X-Frame-Seq'] == '1' and body == b'JPG1'
    assert headers['Content-Type'] == 'image/jpeg'
    assert _get(port, '?robot=r1&after=1')[0] == 204             # 기한 안에 새 프레임 없음


def test_http_waiting_request_wakes_on_new_frame(server):
    node, port = server
    node.camera_wait_sec = 1.5
    node.frames.put('r1', 'a')
    threading.Timer(0.2, lambda: node.frames.put('r1', 'b')).start()
    t0 = time.monotonic()
    code, headers, _ = _get(port, '?robot=r1&after=1')
    assert code == 200 and headers['X-Frame-Seq'] == '2' and time.monotonic() - t0 < 1.0


def test_http_after_bigger_than_server_gets_latest_at_once(server):
    node, port = server
    node.frames.put('r1', 'a')
    t0 = time.monotonic()
    code, headers, _ = _get(port, '?robot=r1&after=99999')
    assert code == 200 and headers['X-Frame-Seq'] == '1' and time.monotonic() - t0 < 0.2


def test_http_unknown_robot_404_without_header_and_conversion_failure_404_with_header(server):
    node, port = server
    code, headers, _ = _get(port, '?robot=r9&after=0')
    assert code == 404 and 'X-Frame-Seq' not in headers
    node.frames.put('r1', 'a')
    node.fail.add(1)
    code, headers, _ = _get(port, '?robot=r1&after=0')
    assert code == 404 and headers['X-Frame-Seq'] == '1'


def test_http_without_after_keeps_old_behavior(server):
    node, port = server
    assert _get(port, '?robot=r1')[0] == 404                      # 영상 없음
    node.frames.put('r1', 'a')
    assert _get(port, '?robot=r1')[0] == 200


# --- 실제 노드: 파라미터 거부, QoS 폴백 ------------------------------------------

def _ros(args):
    os.environ['ROS_DOMAIN_ID'] = '97'
    import rclpy
    rclpy.init(args=['--ros-args', '-p', 'http_port:=0'] + args)


def _shutdown(node=None):
    import rclpy
    if node is not None:
        node.server.shutdown()
        node.server.server_close()
        node.destroy_node()
    rclpy.try_shutdown()


@pytest.mark.parametrize('args', [['-p', 'camera_reliability:=maybe'],
                                  ['-p', 'camera_wait_sec:=2.0'],
                                  ['-p', 'camera_wait_sec:=0.0']])
def test_node_refuses_bad_camera_parameters(args):
    from robot_console.console_node import ConsoleNode
    _ros(args)
    try:
        with pytest.raises(ValueError):
            ConsoleNode()
    finally:
        _shutdown()


def _run_with_publisher(reliability_param, pub_reliability, seconds=3.0):
    import rclpy
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.qos import HistoryPolicy, QoSProfile
    from sensor_msgs.msg import Image
    from robot_console.console_node import ConsoleNode
    _ros(['-p', f'camera_reliability:={reliability_param}'])
    node = ConsoleNode()
    pubnode = rclpy.create_node('cam_pub_test')
    pub = pubnode.create_publisher(Image, '/camera/image_raw', QoSProfile(
        reliability=pub_reliability, history=HistoryPolicy.KEEP_LAST, depth=5))
    ex = SingleThreadedExecutor()
    ex.add_node(node)
    ex.add_node(pubnode)
    end = time.monotonic() + seconds
    last = 0.0
    while time.monotonic() < end:
        ex.spin_once(timeout_sec=0.02)
        if time.monotonic() - last > 0.05:
            last = time.monotonic()
            m = Image()
            m.height, m.width, m.encoding, m.step = 4, 4, 'rgb8', 12
            m.data = bytes(48)
            pub.publish(m)
    item = node.frames.latest('r1')
    fell_back = 'r1' not in node.camera_fallback and item is not None
    jpg = node.camera_jpeg('r1') if item else None
    pubnode.destroy_node()
    _shutdown(node)
    return item, jpg, fell_back


def test_auto_falls_back_to_best_effort_publisher():
    from rclpy.qos import ReliabilityPolicy
    item, jpg, _ = _run_with_publisher('auto', ReliabilityPolicy.BEST_EFFORT)
    assert item is not None and item[0] >= 5                     # best_effort 발행자에서 받음
    assert jpg and jpg.startswith(b'\xff\xd8')                   # 변환도 됨


def test_auto_works_with_reliable_publisher_too():
    from rclpy.qos import ReliabilityPolicy
    item, _, _ = _run_with_publisher('auto', ReliabilityPolicy.RELIABLE, 2.0)
    assert item is not None and item[0] >= 5


def test_fixed_reliable_does_not_receive_best_effort_publisher():
    """고정 reliable은 폴백하지 않는다(QoS 비호환이면 못 받음). auto가 필요한 이유."""
    from rclpy.qos import ReliabilityPolicy
    item, _, _ = _run_with_publisher('reliable', ReliabilityPolicy.BEST_EFFORT, 2.0)
    assert item is None


# --- 화면 (node) -------------------------------------------------------------

def test_page_fps_helpers():
    import json
    import pathlib
    import shutil
    import subprocess
    if shutil.which('node') is None:
        pytest.skip('node 없음')
    html = pathlib.Path(__file__).resolve().parents[1] / 'web' / 'index.html'
    js = r"""
const src = require('fs').readFileSync(process.argv[1], 'utf8');
const pick = (name) => {
  const i = src.indexOf('function ' + name + '(');
  let d = 0, j = src.indexOf('{', i);
  for (let k = j; ; k++) {
    if (src[k] === '{') d++;
    if (src[k] === '}' && --d === 0) { j = k + 1; break; }
  }
  return src.slice(i, j);
};
const camState = {shown: [1000, 1100, 1200, 1300]};
const ui = {s: null, selected: null};
const performance = {now: () => 1300};
const CAM_FPS_WINDOW_MS = 3000;
eval(pick('fpsOf') + pick('cameraStats') + pick('camRateText'));
console.log(JSON.stringify({
  fps: fpsOf([1000, 1100, 1200, 1300], 1300, 3000),
  one: fpsOf([1000], 1300, 3000), none: fpsOf([], 1300, 3000),
  old: fpsOf([0, 100], 9000, 3000),
  never: camRateText({status: 'never'}),
  ok: camRateText({status: 'ok', rx_hz: 14.96}),
  noHz: camRateText({status: 'ok'}),
}));
"""
    r = subprocess.run(['node', '-e', js, str(html)], capture_output=True, text=True, timeout=20)
    assert r.returncode == 0, r.stderr
    o = json.loads(r.stdout)
    assert o['fps'] == 10.0 and o['one'] is None and o['none'] is None and o['old'] is None
    assert '수신 전' in o['never'] and 'fps' not in o['never']     # 받은 적 없으면 fps를 0으로 쓰지 않음
    assert '화면 10.0 fps · 수신 15.0 Hz' in o['ok']
    assert '수신 — Hz' in o['noHz']
