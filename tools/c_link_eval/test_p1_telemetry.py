"""Pure checks of p1_telemetry: fake sockets and decoded messages, no ROS."""
import io
from types import SimpleNamespace as NS

import pytest

import p1_telemetry as p1
from robot_mission import telemetry_wire as wire


class Sock:
    def __init__(self, data):
        self.recv = io.BytesIO(data).read

    def sendall(self, _):
        raise AssertionError('the checker must never send')


def decode(kind, _payload):
    if kind in (wire.KIND_IMAGE, wire.KIND_CCTV_IMAGE):
        return NS(data=b'\xff\xd8x')
    if kind == wire.KIND_MAP:
        return NS(info=NS(width=2, height=1), data=[0, 0])
    if kind in (wire.KIND_OBSERVATIONS, wire.KIND_CCTV_OBSERVATIONS):
        cctv = kind == wire.KIND_CCTV_OBSERVATIONS
        return NS(camera_id='cctv_0' if cctv else 'raspbot_cam_0', observations=[])
    return NS(data=0)


def stream(version, skip=()):
    out = b'' if version == 1 else wire.encode_v2(wire.KIND_HEARTBEAT)
    for kind in p1.REQUIRED[version]:
        if kind not in skip:
            out += (wire.encode_packet(kind, b'x') if version == 1 else wire.encode_v2(
                kind, b'x', 0 if kind in wire.SHARED_KINDS else 1))
    return Sock(out)


def both(**skip):
    return {v: p1.collect(stream(v, skip.get(f'v{v}', ())), v, decode, 5) for v in (1, 2)}


def test_all_kinds_pass_and_estop_is_never_commanded():
    report = p1.judge(both(), 0)
    assert report['passed'] and report['estop']['command_sent'] is False


@pytest.mark.parametrize('kind', [wire.KIND_MAP, wire.KIND_CCTV_IMAGE, wire.KIND_STOP_REASON])
def test_a_missing_kind_fails_the_relay(kind):
    report = p1.judge(both(v2=(kind,)), 0)
    assert not report['passed']
    assert report['links']['ctm2']['missing'] == [wire.KIND_NAMES_V2[kind]]


def test_an_estop_message_or_a_missing_link_fails():
    assert not p1.judge(both(), 1)['passed']
    assert not p1.judge({1: both()[1]}, 0)['passed']


def test_bad_content_and_robot_code_are_reported():
    stats = p1.collect(Sock(wire.encode_v2(wire.KIND_ODOM, b'x', 2)), 2, decode, 5)
    assert stats['problems'] == ['odom: robot code 2'] and 'EOFError' in stats['error']
    assert p1.inspect(wire.KIND_IMAGE, NS(data=b'raw'))[0] == 'not a JPEG'
    assert p1.inspect(wire.KIND_MAP, NS(info=NS(width=2, height=2), data=[0]))[0]


def test_refuses_without_gazebo_or_isolation(monkeypatch):
    monkeypatch.delenv('ROS_DOMAIN_ID', raising=False)
    for argv in ([], ['--gazebo']):
        with pytest.raises(SystemExit) as error:
            p1.main(argv)
        assert error.value.code == 2
