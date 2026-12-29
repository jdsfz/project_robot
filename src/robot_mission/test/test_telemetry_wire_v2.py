"""telemetry_wire CTM2 형식 시험 (D-C4·D-C5). ROS·네트워크 없이 socketpair만 쓴다."""
import socket
import struct

import pytest
from robot_mission import telemetry_wire as wire


@pytest.fixture
def pair():
    a, b = socket.socketpair()
    b.settimeout(2.0)
    yield a, b
    a.close()
    b.close()


def raw(kind, robot, length, magic=b'CTM2'):
    return struct.pack('!4sBBI', magic, kind, robot, length)


def test_env_defaults_keep_ctm1_and_one_robot():
    for env in ({}, {'C_TELEMETRY_VERSION': ' ', 'C_TELEMETRY_ROBOTS': ''}):
        assert wire.version_from_env(env) == 1
        assert wire.robots_from_env(env) == ('r1',)
    assert wire.version_from_env({'C_TELEMETRY_VERSION': '1'}) == 1
    assert wire.version_from_env({'C_TELEMETRY_VERSION': ' 2 '}) == 2
    assert wire.robots_from_env({'C_TELEMETRY_ROBOTS': 'r1, r2'}) == ('r1', 'r2')


@pytest.mark.parametrize('text', ['0', '3', 'CTM2', '2.0', '-1'])
def test_bad_version_is_refused(text):
    with pytest.raises(ValueError):
        wire.version_from_env({'C_TELEMETRY_VERSION': text})


@pytest.mark.parametrize('text', ['r2', 'r2,r1', 'r1,r1', 'r1,', ',', 'r1,r2,r3', 'R1'])
def test_bad_robots_are_refused(text):
    with pytest.raises(ValueError):
        wire.robots_from_env({'C_TELEMETRY_ROBOTS': text})


def test_ctm1_bytes_are_unchanged():
    assert wire.encode_packet(3, b'abc') == b'CTM1\x03\x00\x00\x00\x03abc'
    assert wire.KINDS == (1, 2, 3, 4, 5)
    for kind in (0, 6, 7, 8, 9):
        with pytest.raises(ValueError):
            wire.encode_packet(kind, b'x')


def test_exact_bytes():
    assert wire.encode_v2(wire.KIND_HEARTBEAT) == b'CTM2\x00\x00\x00\x00\x00\x00'
    assert wire.encode_v2(wire.KIND_ODOM, b'ab', 2) == b'CTM2\x03\x02\x00\x00\x00\x02ab'
    assert wire.encode_v2(wire.KIND_MAP, b'm') == b'CTM2\x06\x00\x00\x00\x00\x01m'
    assert wire.encode_estop(True) == b'CTM2\x09\x00\x00\x00\x00\x01\x01'
    assert wire.encode_estop(False, 'r2') == b'CTM2\x09\x00\x00\x00\x00\x03\x00r2'


def test_forward_round_trip_back_to_back(pair):
    a, b = pair
    sent = [(0, b'', 0)] + [(k, bytes([k]) * 9, r) for k in range(1, 6) for r in (1, 2)]
    sent += [(k, b'zz', 0) for k in (6, 7, 8)] + [(0, b'', 0)]
    a.sendall(b''.join(wire.encode_v2(*p) for p in sent))
    assert [wire.recv_v2(b) for _ in sent] == sent


BAD_FORWARD = [(0, 1, 0), (0, 0, 1), (1, 0, 1), (5, 3, 1), (6, 1, 1), (8, 2, 1), (3, 1, 0),
               (6, 0, 0), (7, 0, wire.MAX_PAYLOAD + 1), (9, 0, 1), (10, 0, 1)]


@pytest.mark.parametrize('kind,robot,length', BAD_FORWARD)
def test_bad_forward_is_refused_both_ways(pair, kind, robot, length):
    with pytest.raises(ValueError):
        wire.encode_v2(kind, b'x' * length, robot)
    a, b = pair
    a.sendall(raw(kind, robot, length))      # 본문 없이 머리만: 본문을 기다리지 않고 거부해야 한다
    with pytest.raises(ValueError):
        wire.recv_v2(b)


def test_payload_limit_is_accepted():
    packet = wire.encode_v2(wire.KIND_MAP, bytes(wire.MAX_PAYLOAD))
    assert len(packet) == 10 + wire.MAX_PAYLOAD


def test_versions_do_not_read_each_other(pair):
    a, b = pair
    a.sendall(wire.encode_packet(3, b'abc'))
    with pytest.raises(ValueError, match='CTM1'):
        wire.recv_v2(b)
    a2, b2 = socket.socketpair()
    with a2, b2:
        a2.sendall(wire.encode_v2(3, b'abc', 1))
        with pytest.raises(ValueError, match='CTM2'):
            wire.recv_packet(b2)


@pytest.mark.parametrize('on', [True, False])
@pytest.mark.parametrize('target', ['', 'r1', 'r2'])
def test_estop_round_trip(pair, on, target):
    a, b = pair
    a.sendall(wire.encode_estop(on, target))
    assert wire.recv_estop(b) == (on, target)


@pytest.mark.parametrize('on,target', [(1, ''), (None, ''), ('on', ''), (True, 'r3'),
                                       (True, 'R1'), (True, None), (True, 'all')])
def test_estop_encode_refuses(on, target):
    with pytest.raises(ValueError):
        wire.encode_estop(on, target)


@pytest.mark.parametrize('data', [
    raw(9, 0, 0), raw(9, 1, 1) + b'\x01', raw(9, 0, 4) + b'\x01r1x', raw(9, 0, 1) + b'\x02',
    raw(9, 0, 3) + b'\x01r3', raw(9, 0, 3) + b'\x01\xff\xfe', raw(9, 0, 2) + b'\x01r',
    raw(9, 0, wire.MAX_PAYLOAD), raw(0, 0, 0), raw(3, 1, 1) + b'x',
    raw(9, 0, 1, b'CTM1') + b'\x01'])
def test_estop_receive_refuses(pair, data):
    a, b = pair
    a.sendall(data)
    with pytest.raises(ValueError):
        wire.recv_estop(b)


def test_closed_and_truncated(pair):
    a, b = pair
    a.sendall(wire.encode_v2(3, b'abcd', 1)[:-1])
    a.shutdown(socket.SHUT_WR)
    with pytest.raises(EOFError):
        wire.recv_v2(b)
    with pytest.raises(EOFError):
        wire.recv_estop(b)


def test_msg_types_for_new_kinds():
    pytest.importorskip('nav_msgs')
    pytest.importorskip('project_robot_interfaces')
    assert wire.msg_type(wire.KIND_MAP).__name__ == 'OccupancyGrid'
    assert wire.msg_type(wire.KIND_CCTV_IMAGE).__name__ == 'CompressedImage'
    assert wire.msg_type(wire.KIND_CCTV_OBSERVATIONS).__name__ == 'TargetObservationArray'
    for kind in (wire.KIND_HEARTBEAT, wire.KIND_ESTOP):
        with pytest.raises(ValueError):
            wire.msg_type(kind)
