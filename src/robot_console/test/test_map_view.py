"""작업 17: 실제 지도(/map) 표시 — 변환, API, 노드, 페이지 함수."""
from http.client import HTTPConnection
from http.server import ThreadingHTTPServer
import json
import math
import os
import pathlib
import shutil
import subprocess
import threading
import time

import cv2
import numpy as np
import pytest

from robot_console.map_image import (
    grid_meta, grid_png, grid_problem, OCCUPIED_THRESHOLD, yaw_of_quaternion)
from robot_console.web_api import make_handler

HTML = pathlib.Path(__file__).resolve().parents[1] / 'web' / 'index.html'

# --- 변환 -------------------------------------------------------------------


def _decode(png):
    return cv2.imdecode(np.frombuffer(png, np.uint8), cv2.IMREAD_COLOR)


def test_values_map_to_free_occupied_unknown_and_rows_are_flipped():
    # 3×2: 아래 행(y 작음)이 data 앞쪽. 위 행(y 큼)이 PNG 위쪽에 와야 한다
    data = [0, 100, -1,        # y=0 (아래)
            64, 65, 7]         # y=1 (위)
    img = _decode(grid_png(3, 2, data))
    assert img.shape == (2, 3, 3)
    # 아래 행 = PNG 마지막 행
    free, occ, unk = img[1, 0].tolist(), img[1, 1].tolist(), img[1, 2].tolist()
    assert free != occ and occ != unk and free != unk
    assert img[0, 0].tolist() == free        # 64는 아직 빈 곳
    assert img[0, 1].tolist() == occ         # 65는 장애물 기준(OCCUPIED_THRESHOLD)
    assert img[0, 2].tolist() == free        # 7
    assert OCCUPIED_THRESHOLD == 65
    # 밝기: 빈 곳 > 미지 > 장애물
    assert sum(free) > sum(unk) > sum(occ)


def test_odd_values_are_unknown_not_guessed():
    img = _decode(grid_png(3, 1, [-5, 101, -1]))
    assert img[0, 0].tolist() == img[0, 1].tolist() == img[0, 2].tolist()


@pytest.mark.parametrize('w,h,res,n', [(0, 2, 0.05, 0), (2, 0, 0.05, 0), (2, 2, 0.05, 3),
                                       (2, 2, 0.0, 4), (2, 2, float('nan'), 4),
                                       (5000, 1, 0.05, 5000), (-1, 2, 0.05, -2)])
def test_bad_grids_are_refused_with_reason(w, h, res, n):
    assert grid_problem(w, h, res, n)
    meta = grid_meta(1, 'map', w, h, res, 0.0, 0.0, 0.0, n, 1.0)
    assert meta['valid'] is False and meta['error']
    if res == 0.05:     # 크기·길이 문제는 그림 만들기도 거부한다 (해상도는 메타에서만 검사)
        with pytest.raises(ValueError):
            grid_png(w, h, [0] * max(n, 0))


def test_meta_fields_for_good_grid():
    m = grid_meta(3, 'map', 168, 156, 0.05, -4.2, -3.87, 0.0, 168 * 156, 12.5)
    assert m['valid'] is True and m['error'] is None
    assert (m['seq'], m['frame_id'], m['width'], m['height'], m['resolution']) == (
        3, 'map', 168, 156, 0.05)
    assert m['origin'] == {'x': -4.2, 'y': -3.87, 'yaw': 0.0}


def test_yaw_of_quaternion():
    assert yaw_of_quaternion(0, 0, 0, 1) == 0
    assert math.isclose(yaw_of_quaternion(0, 0, math.sin(0.25), math.cos(0.25)), 0.5)


# --- HTTP -------------------------------------------------------------------


class _Log:
    def error(self, text):
        pass


class _Node:
    page = b''
    max_body_bytes = 4096
    body_read_timeout = 2.0

    def __init__(self):
        self.cur = None     # (seq, png)

    def get_logger(self):
        return _Log()

    def map_png(self, seq=None):
        if self.cur is None:
            return None
        if seq is not None and seq != self.cur[0]:
            return self.cur[0], None
        return self.cur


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
    conn = HTTPConnection('127.0.0.1', port, timeout=3)
    conn.request('GET', '/api/map.png' + query)
    r = conn.getresponse()
    out = (r.status, dict(r.getheaders()), r.read())
    conn.close()
    return out


def test_http_map_png(server):
    node, port = server
    assert _get(port, '')[0] == 404                               # 수신 전
    node.cur = (4, b'\x89PNG-bytes')
    code, headers, body = _get(port, '?seq=4')
    assert code == 200 and body == b'\x89PNG-bytes'
    assert headers['Content-Type'] == 'image/png' and headers['X-Map-Seq'] == '4'
    assert 'immutable' in headers['Cache-Control']
    assert _get(port, '')[0] == 200                               # seq 없이도 현재 지도
    code, headers, _ = _get(port, '?seq=3')
    assert code == 404 and headers['X-Map-Seq'] == '4'            # 지도가 바뀜
    for bad in ('?seq=abc', '?seq=-1', '?seq='):
        assert _get(port, bad)[0] == 400


# --- 실제 노드 -----------------------------------------------------------------

def _grid_msg(w, h, res, data, ox=-4.2, oy=-3.87, frame='map'):
    from nav_msgs.msg import OccupancyGrid
    m = OccupancyGrid()
    m.header.frame_id = frame
    m.info.width, m.info.height, m.info.resolution = w, h, res
    m.info.origin.position.x, m.info.origin.position.y = ox, oy
    m.info.origin.orientation.w = 1.0
    m.data = data
    return m


@pytest.fixture(scope='module')
def ros_node():
    os.environ['ROS_DOMAIN_ID'] = '90'
    import rclpy
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
    from nav_msgs.msg import OccupancyGrid
    from robot_console.console_node import ConsoleNode
    rclpy.init(args=['--ros-args', '-p', 'http_port:=0'])
    # 노드가 뜨기 전에 먼저 발행해 둔다: 늦게 떠도 받는지 (transient local)
    pubnode = rclpy.create_node('map_pub_test')
    pub = pubnode.create_publisher(OccupancyGrid, '/map', QoSProfile(
        reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL,
        history=HistoryPolicy.KEEP_LAST, depth=1))
    data = [0] * 6 + [100] * 3 + [-1] * 3
    pub.publish(_grid_msg(4, 3, 0.05, data))
    node = ConsoleNode()
    ex = SingleThreadedExecutor()
    ex.add_node(node)
    ex.add_node(pubnode)
    stop = threading.Event()

    def spin():
        while not stop.is_set():
            ex.spin_once(timeout_sec=0.02)
    t = threading.Thread(target=spin, daemon=True)
    t.start()
    yield node, pub
    stop.set()
    t.join(2)
    node.server.shutdown()
    node.server.server_close()
    node.destroy_node()
    pubnode.destroy_node()
    rclpy.try_shutdown()


def _wait(pred, sec=5.0):
    end = time.monotonic() + sec
    while time.monotonic() < end:
        if pred():
            return True
        time.sleep(0.05)
    return False


def test_late_node_receives_latched_map_and_it_never_goes_stale(ros_node):
    node, _ = ros_node
    assert _wait(lambda: node.state()['shared']['map']['status'] == 'ok')
    s = node.state()['shared']['map']
    assert s['latched'] is True
    v = s['value']
    assert v['valid'] and (v['width'], v['height'], v['resolution']) == (4, 3, 0.05)
    assert v['origin']['x'] == -4.2 and v['frame_id'] == 'map'
    # 시간이 한참 지나도 단절이 아니다 (래치 토픽)
    far = time.monotonic() + 100000.0
    assert node.shared.view(far)['map']['status'] == 'ok'
    seq, png = node.map_png()
    assert seq == v['seq'] and _decode(png).shape == (3, 4, 3)
    assert node.map_png(seq) == (seq, png)                  # 같은 번호는 캐시
    assert node.map_png(seq + 7) == (seq, None)             # 지도가 바뀜


def test_publishers_count_is_reported(ros_node):
    node, _ = ros_node
    assert _wait(lambda: node.state()['shared']['map']['value'].get('publishers') == 1)


def test_bad_grid_is_reported_without_image_and_new_good_grid_replaces(ros_node):
    node, pub = ros_node
    pub.publish(_grid_msg(4, 3, 0.05, [0] * 5))             # 길이가 안 맞음
    assert _wait(lambda: node.state()['shared']['map']['value']['valid'] is False)
    v = node.state()['shared']['map']['value']
    assert '맞지 않음' in v['error'] and node.map_png() is None
    pub.publish(_grid_msg(2, 2, 0.1, [0, 0, 100, 100], ox=1.0, oy=2.0))
    assert _wait(lambda: node.state()['shared']['map']['value']['valid'] is True)
    v2 = node.state()['shared']['map']['value']
    assert v2['seq'] > v['seq'] and v2['origin']['x'] == 1.0
    assert node.map_png()[0] == v2['seq']


# --- 페이지 함수 (node) ----------------------------------------------------------

JS = r"""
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
const esc = (v) => String(v ?? '');
const hms = () => '12:00:00';
eval(pick('mapRobots') + pick('mapCorners') + pick('mapImageMatrix') + pick('mapPill'));
const st = (v, status = 'ok') => ({status, last_received: 1, value: v});
const s = {robot_order: ['r1', 'r2', 'r3', 'r4'], robots: {
  r1: {name: 'R1', inputs: {
    robot_status: st({pose_valid: true, pose: {x: 1, y: 2, yaw: 0.5, frame_id: 'map'}}),
    odom: st({x: 99, y: 99, yaw: 0, v: 1, frame_id: 'odom'})}},
  r2: {name: 'R2', inputs: {
    robot_status: st({pose_valid: false, pose: {x: 5, y: 5, yaw: 0, frame_id: 'map'}}),
    odom: st({x: 98, y: 98, yaw: 0, v: 1, frame_id: 'odom'})}},
  r3: {name: 'R3', inputs: {robot_status: {status: 'never', value: null}, odom: st({x: 1, y: 1})}},
  r4: {name: 'R4', inputs: {
    robot_status: st({pose_valid: true, pose: {x: 3, y: 3, yaw: 0, frame_id: 'odom'}}),
    odom: st({})}},
}};
const good = (n) => ({valid: true, frame_id: 'map', width: 1, height: 1, resolution: 0.1,
                      publishers: n});
const noPose = [];
const robots = mapRobots(s, 'map', noPose);
const m = {width: 100, height: 50, resolution: 0.1, origin: {x: -2, y: 1, yaw: 0}};
const Pplan = (x, y) => [x * 60, -y * 60];
const mat = mapImageMatrix(m, Pplan);
const apply = (mt, px, py) => [mt[0] * px + mt[2] * py + mt[4], mt[1] * px + mt[3] * py + mt[5]];
const rot = mapCorners({...m, origin: {x: 0, y: 0, yaw: Math.PI / 2}});
console.log(JSON.stringify({
  robots: robots.map((r) => [r.rid, r.x, r.y, r.yaw]), noPose,
  corners: mapCorners(m),
  topLeft: apply(mat, 0, 0), bottomRight: apply(mat, 100, 50), worldTopLeft: Pplan(-2, 1 + 5),
  rot: rot.map((p) => p.map((v) => Math.round(v * 1000) / 1000)),
  pills: [mapPill({status: 'never'}),
          mapPill({status: 'ok', last_received: 1, value: {valid: false, error: 'bad'}}),
          mapPill({status: 'ok', last_received: 1, value: good(0)}),
          mapPill({status: 'ok', last_received: 1, value: good(1)})],
  fnText: pick('mapRobots'),
}));
"""


@pytest.mark.skipif(shutil.which('node') is None, reason='node 없음')
def test_page_map_functions():
    r = subprocess.run(['node', '-e', JS, str(HTML)], capture_output=True, text=True, timeout=20)
    assert r.returncode == 0, r.stderr
    o = json.loads(r.stdout)
    assert o['robots'] == [['r1', 1, 2, 0.5]]                 # pose_valid·프레임이 맞는 로봇만
    assert len(o['noPose']) == 3
    assert any('R2 위치 무효 (지도 위 표시 안 함)' in n for n in o['noPose'])
    assert any('R3 위치 수신 전' in n for n in o['noPose'])
    assert any('R4' in n and '달라' in n for n in o['noPose'])
    assert 'odom' not in o['fnText']                          # odom 값은 섞지 않는다 (M4)
    assert o['corners'] == [[-2, 1], [8, 1], [8, 6], [-2, 6]]
    # 그림 왼쪽 위 픽셀은 월드의 (원점 x, 원점 y + 높이)에 닿는다
    assert o['topLeft'] == o['worldTopLeft']
    assert o['bottomRight'] == [(-2 + 10) * 60, -1 * 60]
    assert o['rot'][1] == [0.0, 10.0] or o['rot'][1] == [-0.0, 10.0]
    assert '수신 전' in o['pills'][0] and '그릴 수 없음' in o['pills'][1]
    assert '발행자 없음' in o['pills'][2] and '발행자 없음' not in o['pills'][3]
    import re
    shown = [re.sub(r'title="[^"]*"', '', p) for p in o['pills']]   # 보이는 글자만 (title 설명 제외)
    assert all('단절' not in p for p in shown)               # 래치: 단절 표시 없음


def test_page_keeps_odom_mode_text_and_single_image_element():
    html = HTML.read_text(encoding='utf-8')
    assert '<b>odom 기준 — 지도 아님</b>' in html            # 지도가 없으면 지금 동작 (M6)
    assert html.count('id="map-image"') == 1
    assert '/api/map.png?seq=${mm.seq}' in html              # seq가 바뀔 때만 다시 받음
    assert 'mimg.dataset.seq !== String(mm.seq)' in html


def test_layout_rules_for_r1_defects():
    """작업 17 r1 D1·D2: 작은 카메라 창 피하기, 칩 말줄임, 입력 표 줄바꿈 규칙이 있다."""
    html = HTML.read_text(encoding='utf-8')
    assert 'function avoidMiniWindow()' in html and 'avoidMiniWindow();' in html
    assert '.stage #pane-map.big #map { width:calc(100% - max(30%, 170px) - 24px); }' in html
    assert ('.chipm { min-width:0; overflow:hidden; text-overflow:ellipsis; '
            'white-space:nowrap;') in html
    assert '#inputs-shared > div { display:flex; flex-wrap:wrap;' in html
    assert '.stage #pane-map.big .frame { top:auto; bottom:6px;' in html
    assert "$('frame').title = $('frame').textContent;" in html


def test_narrow_screen_keeps_lost_and_not_worn_counts_visible():
    """작업 17 r2 D3: 좁은 화면에서도 단절 로봇·미착용 수를 숨기지 않고 지도 아래로 옮긴다."""
    html = HTML.read_text(encoding='utf-8')
    assert '<div class="map-infos" id="map-infos"></div>' in html
    assert '.stage #pane-map.big .map-infos { display:flex;' in html
    assert "$('map-infos').innerHTML = infoSpans;" in html
    assert '미착용(확정)' in html and '단절 로봇' in html
