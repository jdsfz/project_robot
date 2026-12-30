"""
위치 기록 조회 API와 노드 연결 시험 (작업 49 R5·R7·R8·R10).

기대값 출처: _workspace/49_instruction_track_record.md
  R7 GET /api/track: 잘못된 인자는 400과 사유, 모르는 로봇·기록 없음은 빈 목록(오류 아님)
  R8 /api/state에 위치 기록 상태 키를 더한다 (기존 키는 그대로, 파일은 이름만)
  R5 쓸 수 없는 경로에서 노드가 죽지 않고 저장만 멈춤, 종료 때 남은 것을 쓰고 닫음
  R10 기본 설정에서는 파일이 생기지 않는다
HTTP 시험은 가짜 node로(ROS 불필요), 노드 시험은 실제 ConsoleNode를 띄워 메시지를 콜백에 직접 넣는다.
"""
import contextlib
from http.client import HTTPConnection
from http.server import ThreadingHTTPServer
import json
import math
import os
import pathlib
import signal
import sqlite3
import subprocess
import sys
import threading
import time
from urllib.parse import quote

import pytest
from robot_console import track_record as tr
from robot_console.web_api import make_handler

CONFIG = pathlib.Path(__file__).resolve().parents[1] / 'config' / 'console.yaml'
DOMAIN = '66'
WALL0 = 1_700_000_000.0
GAPS = {tr.SOURCE_ODOM: 1.0, tr.SOURCE_STATUS: 2.0}


def get(port, path):
    """GET해서 (상태, JSON 본문)을 돌려준다."""
    conn = HTTPConnection('127.0.0.1', port, timeout=5)
    try:
        conn.request('GET', path)
        resp = conn.getresponse()
        return resp.status, json.loads(resp.read())
    finally:
        conn.close()


# --- HTTP (가짜 node) ------------------------------------------------------

class FakeLogger:
    """오류 기록을 모은다."""

    def __init__(self):
        self.errors = []

    def error(self, text):
        """오류 한 줄을 기록한다."""
        self.errors.append(text)


class FakeNode:
    """make_handler가 위치 기록 조회에 쓰는 노드 속성만 흉내 낸다. 기록기는 실제 것이다."""

    def __init__(self):
        self.page = b'<html></html>'
        self.max_body_bytes = 4096
        self.body_read_timeout = 0.5
        self.logger = FakeLogger()
        self.track = tr.TrackRecorder(tr.TrackConfig(), ['r1', 'r2'], GAPS)
        for i in range(40):
            self.track.add('r1', tr.SOURCE_ODOM, i * 0.5, WALL0 + i * 0.5,
                           (float(i), 0.0, 0.0), 'odom', None, 'M 1' if 10 <= i < 20 else None)

    def get_logger(self):
        """가짜 로거를 돌려준다."""
        return self.logger

    def state(self):
        """상태 조회 (위치 기록 키만)."""
        return {'track': self.track.view()}

    def track_query(self, **query):
        """실제 노드와 같이 기록기에 넘긴다 (robot 없이 mission만 오면 로봇별 묶음)."""
        if query['robot_id'] is None:
            return self.track.query_mission(query['mission'], query['source'],
                                            query['max_points'])
        return self.track.query(**query)

    def track_index(self, **query):
        """실제 노드와 같이 기록기에 그대로 넘긴다."""
        return self.track.index(**query)


@pytest.fixture
def server():
    """가짜 노드로 임시 포트에 HTTP 서버를 띄운다."""
    node = FakeNode()
    srv = ThreadingHTTPServer(('127.0.0.1', 0), make_handler(node))
    srv.daemon_threads = True
    threading.Thread(target=srv.serve_forever, daemon=True).start()
    yield node, srv.server_address[1]
    srv.shutdown()
    srv.server_close()


def test_track_returns_segments_range_and_earliest(server):
    """GET /api/track: 구간 목록과 점의 시각·좌표·좌표계·출처·pose_valid, 조회 범위, 가장 이른 시각 (R7)."""
    _node, port = server
    since, until = int(WALL0 * 1000), int((WALL0 + 2.0) * 1000)
    status, body = get(port, f'/api/track?robot=r1&since_ms={since}&until_ms={until}')
    assert status == 200
    assert body['robot'] == 'r1' and body['range'] == {'since_ms': since, 'until_ms': until}
    assert body['earliest_ms'] == since and body['thinned'] is False
    assert len(body['segments']) == 1
    assert body['segments'][0]['points'] == [
        {'t_ms': since + i * 500, 'x': float(i), 'y': 0.0, 'yaw': 0.0, 'frame_id': 'odom',
         'source': 'odom', 'pose_valid': None, 'mission': None, 'pair': 'none'}
        for i in range(4)]


def test_track_by_mission(server):
    """임무 ID로 조회한다 (빈칸이 든 ID도 URL 인코딩으로 받는다)."""
    _node, port = server
    status, body = get(port, '/api/track?robot=r1&mission=' + quote('M 1'))
    assert status == 200 and body['mission'] == 'M 1'
    assert [p['x'] for s in body['segments'] for p in s['points']] == [
        float(i) for i in range(10, 20)]


def test_track_thins_to_max_points_and_says_so(server):
    """최대 점 수를 넘으면 솎고 솎았다고 알린다 (R7)."""
    _node, port = server
    status, body = get(port, '/api/track?robot=r1&max_points=10')
    assert status == 200 and body['thinned'] is True
    assert body['total_points'] == 40 and body['returned_points'] <= 10


@pytest.mark.parametrize('path', [
    '/api/track?robot=nobody',                       # 모르는 로봇
    '/api/track?robot=r2',                           # 아는 로봇이지만 받은 적 없음
    '/api/track?robot=r1&since_ms=1&until_ms=2',     # 기록이 없는 범위
    '/api/track?robot=r1&mission=M-none',            # 없는 임무
])
def test_unknown_robot_or_no_record_is_an_empty_list_not_an_error(server, path):
    """모르는 로봇·기록 없음은 200과 빈 목록이다 (R7)."""
    _node, port = server
    status, body = get(port, path)
    assert status == 200 and body['segments'] == [] and body['total_points'] == 0


def test_track_by_mission_only_groups_robots(server):
    """임무 ID만 주면(robot 없음) 그 임무의 로봇별 묶음이 온다 (R13 e)."""
    node, port = server
    node.track.add('r2', tr.SOURCE_ODOM, 0.0, WALL0, (5.0, 0.0, 0.0), 'odom', None, 'M 1',
                   tr.PAIR_UNKNOWN)
    status, body = get(port, '/api/track?mission=' + quote('M 1'))
    assert status == 200 and body['mission'] == 'M 1'
    assert [(r['robot'], r['pairs'], r['total_points']) for r in body['robots']] == [
        ('r1', ['assigned'], 10), ('r2', ['unknown'], 1)]
    status, body = get(port, '/api/track?mission=M-none')
    assert status == 200 and body['robots'] == []


def test_track_index_lists_missions_per_robot(server):
    """GET /api/track/index: 로봇별 임무 ID와 처음·끝 시각, 표본 수, 끊긴 구간 수 (R13 d)."""
    _node, port = server
    status, body = get(port, '/api/track/index')
    assert status == 200 and list(body['robots']) == ['r1', 'r2'] and body['robots']['r2'] == []
    got = {e['mission']: e for e in body['robots']['r1']}
    assert set(got) == {None, 'M 1'}
    first = int(WALL0 * 1000)
    assert (got['M 1']['first_ms'], got['M 1']['last_ms'], got['M 1']['samples'],
            got['M 1']['breaks'], got['M 1']['partial'], got['M 1']['pair']) == (
        first + 5000, first + 9500, 10, 0, False, 'assigned')
    assert got[None]['samples'] == 30 and got[None]['pair_label'] == '임무 없음'
    status, body = get(port, f'/api/track/index?robot=r1&since_ms={first + 5000}'
                             f'&until_ms={first + 6000}')
    assert status == 200 and list(body['robots']) == ['r1']
    assert [(e['mission'], e['samples']) for e in body['robots']['r1']] == [('M 1', 2)]
    assert get(port, '/api/track/index?robot=zz')[1]['robots'] == {'zz': []}


@pytest.mark.parametrize('query, word', [
    ('since_ms=abc', 'since_ms'),
    ('since_ms=9&until_ms=3', 'since_ms'),
    ('robot=r1&robot=r2', 'robot'),
    ('mission=M-1', 'mission'),
])
def test_track_index_bad_arguments_are_400_with_reason(server, query, word):
    """목록 API의 잘못된 인자는 400이고 사유에 틀린 인자 이름이 있다."""
    _node, port = server
    status, body = get(port, '/api/track/index?' + query)
    assert status == 400 and word in body['error']


@pytest.mark.parametrize('query, word', [
    ('', 'robot'),
    ('robot=', 'robot'),
    ('robot=r1&since_ms=abc', 'since_ms'),
    ('robot=r1&since_ms=5&until_ms=5', 'since_ms'),
    ('robot=r1&until_ms=-3', 'until_ms'),
    ('robot=r1&mission=M-1&until_ms=9', 'mission'),
    ('robot=r1&source=gps', 'source'),
    ('robot=r1&max_points=0', 'max_points'),
    ('robot=r1&max_points=1e3', 'max_points'),
    ('robot=r1&robot=r2', 'robot'),
    ('robot=r1&foo=1', 'foo'),
])
def test_bad_arguments_are_400_with_reason(server, query, word):
    """잘못된 인자는 400이고 사유에 틀린 인자 이름이 있다 (R7)."""
    node, port = server
    status, body = get(port, '/api/track?' + query)
    assert status == 400 and word in body['error']
    assert node.logger.errors == []          # 요청 쪽 잘못이라 서버 오류로 기록하지 않는다


# --- 노드 ------------------------------------------------------------------

@contextlib.contextmanager
def console_node(**params):
    """그 파라미터로 실제 ConsoleNode를 띄워 넘기고, 끝나면 실제 종료 순서대로 닫는다."""
    os.environ['ROS_DOMAIN_ID'] = DOMAIN
    import rclpy
    from robot_console.console_node import ConsoleNode
    args = ['--ros-args', '--params-file', str(CONFIG), '-p', 'http_port:=0']
    for key, value in params.items():
        args += ['-p', f'{key}:={value}']
    rclpy.init(args=args)
    node = None
    try:
        node = ConsoleNode()
        yield node
    finally:
        if node is not None:
            node.link.close(2.0)
            node.server.shutdown()
            node.server.server_close()
            assert node.track.close(5.0), '위치 기록 쓰기 스레드가 끝나지 않음'
            node.destroy_node()
        rclpy.try_shutdown()


def odom_msg(x, y, yaw, frame='odom'):
    """위치 입력 메시지 하나."""
    from nav_msgs.msg import Odometry
    msg = Odometry()
    msg.header.frame_id = frame
    msg.pose.pose.position.x, msg.pose.pose.position.y = x, y
    msg.pose.pose.orientation.z, msg.pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
    return msg


def status_msg(x, y, valid, frame='map'):
    """로봇 상태 전문 하나."""
    from project_robot_interfaces.msg import RobotStatus
    msg = RobotStatus()
    msg.header.frame_id = frame
    msg.session = 's1'
    msg.pose_valid = valid
    msg.pose.position.x, msg.pose.position.y = x, y
    msg.pose.orientation.w = 1.0
    msg.battery_percent = 50.0
    return msg


def test_default_settings_keep_memory_only_and_make_no_file(tmp_path, monkeypatch):
    """기본 설정에서는 파일 저장이 꺼져 있고 파일이 생기지 않는다. 기존 상태 키는 그대로다 (R8·R10)."""
    monkeypatch.chdir(tmp_path)
    with console_node() as node:
        node.on_odom('r1', odom_msg(1.0, 2.0, 0.5))
        node.tick()
        state = node.state()
        assert node.track.store is None
        track = state['track']
        assert (track['mode'], track['file'], track['dropped']) == (tr.MODE_MEMORY, None, 0)
        assert track['robots']['r1']['samples'] == 1
        # 기존 키가 빠지지 않았다 (README 「HTTP API」의 /api/state 최상위 키 일부)
        assert {'robots', 'shared', 'requests', 'attention', 'estop', 'mission_link',
                'input_link', 'holds'} <= set(state)
        json.dumps(state)                      # 그대로 JSON으로 나갈 수 있다
    assert list(tmp_path.iterdir()) == []


def test_node_records_both_position_sources_and_serves_them(tmp_path):
    """노드가 odom과 로봇 상태 전문의 pose를 따로 기록하고 HTTP로 내준다. 받은 값 그대로다 (R1·R7·R9)."""
    path = tmp_path / 'deep_secret_folder' / 'track.db'
    path.parent.mkdir()
    with console_node(track_db_path=path) as node:
        port = node.server.server_address[1]
        node.on_odom('r1', odom_msg(1.0, 2.0, 0.5))
        node.on_robot_status('r1', status_msg(7.0, 8.0, True))
        time.sleep(0.6)                        # 초당 2개 한도를 지나 다음 표본이 남게 한다
        node.on_robot_status('r1', status_msg(7.5, 8.0, False))
        status, body = get(port, '/api/track?robot=r1')
        assert status == 200
        by_source = {s['source']: s for s in body['segments']}
        assert by_source['odom']['frame_id'] == 'odom'
        assert by_source['odom']['points'][0]['pose_valid'] is None
        odom = by_source['odom']['points'][0]
        assert (odom['x'], odom['y'], odom['yaw']) == (1.0, 2.0, 0.5)
        assert by_source['robot_status']['frame_id'] == 'map'
        got = [(p['x'], p['y'], p['pose_valid']) for p in by_source['robot_status']['points']]
        assert got == [(7.0, 8.0, True)]       # 무효 위치는 점으로 나가지 않는다
        assert [(i['source'], i['rows']) for i in body['invalid']] == [('robot_status', 1)]
        assert abs(odom['t_ms'] / 1000.0 - time.time()) < 30.0      # 저장 시각은 벽시계다

        status, state = get(port, '/api/state')
        assert status == 200 and state['track']['file'] == 'track.db'
        assert state['track']['mode'] == tr.MODE_FILE
        assert 'deep_secret_folder' not in json.dumps(state)        # 경로 전체는 나가지 않는다 (R8)
        assert state['track']['robots']['r1']['samples'] == 3

        assert get(port, '/api/track?robot=r1&max_points=0')[0] == 400
        assert get(port, '/api/track?robot=zz')[1]['segments'] == []
    # 종료 순서대로 닫은 뒤: 남은 표본이 모두 파일에 있다 (R5)
    with sqlite3.connect(path) as conn:
        rows = conn.execute('SELECT source, x, pose_valid, mission FROM track_point ORDER BY id'
                            ).fetchall()
    assert rows == [('odom', 1.0, None, None), ('robot_status', 7.0, 1, None),
                    ('robot_status', 7.5, 0, None)]


def test_node_tags_samples_with_the_open_mission_only_while_received(tmp_path):
    """임무 상태가 수신 중일 때만 그 임무 ID를 표본에 적는다. 끊기면 옛 값을 쓰지 않는다 (R1)."""
    from robot_console.mission_tcp import TcpMissionLink
    with console_node(mission_link='tcp', mission_tcp_port=18659) as node:
        assert isinstance(node.link, TcpMissionLink)     # 아무도 듣지 않는 포트: 임무 상태는 직접 넣는다
        node.on_odom('r1', odom_msg(0.0, 0.0, 0.0))                 # 임무 상태 수신 전
        with node.lock:
            node._on_mission_state({'mission_id': 'M-42'}, time.monotonic(), time.time())
        time.sleep(0.6)
        node.on_odom('r1', odom_msg(1.0, 0.0, 0.0))
        with node.lock:
            node.shared.lost('mission')                              # 임무 서버 연결 끊김
        time.sleep(0.6)
        node.on_odom('r1', odom_msg(2.0, 0.0, 0.0))
        out = node.track.query('r1', mission='M-42')
        assert [p['x'] for s in out['segments'] for p in s['points']] == [1.0]
        assert out['pairs'] == [tr.PAIR_UNKNOWN]     # 배정 로봇을 받지 못했다: 짝 모름으로 남는다
        assert node.track.query('r1')['total_points'] == 3


def test_node_pairs_mission_with_robot_only_from_assigned_robot(tmp_path):
    """임무 ID는 임무 상태의 assigned_robot이 가리키는 로봇에만 배정으로 붙고, 모르면 짝 모름이다 (R13 b)."""
    path = tmp_path / 'track.db'
    with console_node(mission_link='tcp', mission_tcp_port=18659, robots='[r1, r2]',
                      robot_names='[R1, R2]', robot_prefixes='[/r1, /r2]',
                      track_db_path=path) as node:
        port = node.server.server_address[1]

        def mission_state(mission, robot):
            with node.lock:
                node._on_mission_state({'mission_id': mission, 'assigned_robot': robot},
                                       time.monotonic(), time.time())

        def both(x):
            node.on_odom('r1', odom_msg(x, 0.0, 0.0))
            node.on_odom('r2', odom_msg(x + 100.0, 0.0, 0.0))

        both(0.0)                                   # 임무 상태를 받기 전: 임무 없음
        mission_state('M-A', 'r1')                  # r1에 배정: r2에는 임무가 없다
        both(1.0)
        mission_state('M-B', None)                  # 배정 로봇을 주지 않았다: 둘 다 짝 모름
        both(2.0)
        mission_state('M-C', 'r9')                  # 설정에 없는 이름: 추측하지 않는다
        both(3.0)
        mission_state(None, None)                   # 임무가 끝났다
        both(4.0)

        status, index = get(port, '/api/track/index')
        assert status == 200
        seen = {rid: [(e['mission'], e['pair']) for e in index['robots'][rid]]
                for rid in ('r1', 'r2')}
        assert seen['r1'] == [(None, 'none'), ('M-A', 'assigned'), ('M-B', 'unknown'),
                              ('M-C', 'unknown')]
        assert seen['r2'] == [(None, 'none'), ('M-B', 'unknown'), ('M-C', 'unknown')]
        none_r2 = index['robots']['r2'][0]
        assert none_r2['samples'] == 3              # 임무 전, r1의 임무 동안, 임무 뒤

        # 임무가 바뀌는 시각마다 초당 한도와 무관하게 표본이 남았다 (R13 c)
        assert node.track.query('r1')['total_points'] == 5

        status, body = get(port, '/api/track?mission=M-A')
        assert status == 200 and [r['robot'] for r in body['robots']] == ['r1']
        assert [p['x'] for s in body['robots'][0]['segments'] for p in s['points']] == [1.0]
        status, body = get(port, '/api/track?mission=M-B')
        assert [(r['robot'], r['pairs']) for r in body['robots']] == [
            ('r1', ['unknown']), ('r2', ['unknown'])]
        status, body = get(port, '/api/track?mission=M-B&robot=r2')     # 로봇까지 주면 그 로봇만
        assert status == 200 and body['robot'] == 'r2' and 'robots' not in body
        assert [p['x'] for s in body['segments'] for p in s['points']] == [102.0]
    with sqlite3.connect(path) as conn:
        assert conn.execute("SELECT robot, mission, pair FROM track_point WHERE robot = 'r2'"
                            ' ORDER BY id').fetchall() == [
            ('r2', None, 'none'), ('r2', None, 'none'), ('r2', 'M-B', 'unknown'),
            ('r2', 'M-C', 'unknown'), ('r2', None, 'none')]


def test_mock_mission_id_is_not_written_to_samples():
    """모의 연결의 임무 ID(관제가 만든 값)는 위치 표본에 적지 않는다."""
    with console_node() as node:
        node.tick()                                                   # 모의 임무 상태가 들어온다
        node.on_odom('r1', odom_msg(0.0, 0.0, 0.0))
        assert node.state()['shared']['mission']['value']['mission_id'] == 'M-MOCK-001'
        assert node.track_query(robot_id='r1', mission='M-MOCK-001')['segments'] == []
        assert node.track_query(robot_id='r1')['total_points'] == 1


def test_unwritable_path_does_not_stop_the_node(tmp_path):
    """쓸 수 없는 경로를 줘도 노드가 뜨고, 저장만 멈춘 채 사유를 상태로 알린다 (R5)."""
    with console_node(track_db_path=tmp_path / 'missing' / 'track.db') as node:
        node.on_odom('r1', odom_msg(1.0, 2.0, 0.0))
        node.tick()
        track = node.state()['track']
        assert track['mode'] == tr.MODE_STOPPED and track['reason']
        assert track['mode_label'] == '파일 저장 멈춤' and track['file'] == 'track.db'
        assert track['dropped'] == 1
        assert node.track_query(robot_id='r1')['total_points'] == 1   # 메모리 조회는 그대로


@pytest.mark.parametrize('params, word', [
    ({'track_keep_days': '0.0'}, 'track_keep_days'),
    ({'track_max_mb': '-1.0'}, 'track_max_mb'),
    ({'track_rate_hz': '0.0'}, 'track_rate_hz'),
    ({'track_queue_max': '0'}, 'track_queue_max'),
    ({'track_memory_min': '.nan'}, 'track_memory_min'),
])
def test_bad_track_setting_refuses_to_start(params, word):
    """보관 설정이 0·음수·숫자가 아니면 시작을 거부하고 어느 값인지 알린다 (R6)."""
    with pytest.raises(ValueError) as e:
        with console_node(**params):
            pass
    assert word in str(e.value)


def test_track_file_same_as_mission_database_refuses_to_start(tmp_path):
    """위치 기록 파일을 임무 서버 DB 경로와 같게 주면 시작을 거부한다 (그 DB에 쓰지 않는다, R10)."""
    db = tmp_path / 'mission.db'
    with pytest.raises(ValueError) as e:
        with console_node(track_db_path=db, mission_db_path=db):
            pass
    assert '임무 서버 DB' in str(e.value)
    assert not db.exists()


@pytest.mark.parametrize('writable', [True, False])
def test_node_process_with_track_file_exits_cleanly(tmp_path, writable):
    """파일 저장을 켠 실제 노드 프로세스가 SIGINT에서 traceback 없이 0으로 끝난다. 못 쓰는 경로도 같다 (R5)."""
    path = tmp_path / 'track.db' if writable else tmp_path / 'missing' / 'track.db'
    env = dict(os.environ, ROS_DOMAIN_ID=DOMAIN)
    proc = subprocess.Popen(
        [sys.executable, '-c', 'from robot_console.console_node import main; main()',
         '--ros-args', '--params-file', str(CONFIG), '-p', 'http_port:=0',
         '-p', f'track_db_path:={path}'],
        env=env, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
    lines = []
    try:
        for line in proc.stdout:
            lines.append(line)
            if '위치 기록 파일 저장' in line:    # 첫 주기에서 저장 상태를 한 번 알린다
                break
        assert lines and '위치 기록 파일 저장' in lines[-1], ''.join(lines)
        assert ('저장 중' if writable else '저장 멈춤') in lines[-1]
        assert proc.poll() is None, ''.join(lines)
        proc.send_signal(signal.SIGINT)
        rest, _ = proc.communicate(timeout=20)
    finally:
        if proc.poll() is None:
            proc.kill()
            proc.communicate()
    text = ''.join(lines) + rest
    assert 'Traceback' not in text, text
    assert proc.returncode == 0, text
    assert path.exists() is writable
    if writable:
        # 닫을 때 쓰기 기록 파일(-wal)까지 정리했다 (아래에서 파일을 열기 전에 본다: 열면 다시 생긴다)
        assert not path.with_name('track.db-wal').exists()
        with contextlib.closing(sqlite3.connect(path)) as conn:
            assert conn.execute('PRAGMA application_id').fetchone()[0] == tr.APPLICATION_ID
