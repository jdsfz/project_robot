"""Simulation-only clock and API boundary tests. No network or devices."""
import json
import pytest

pytest.importorskip('rclpy')
from sight_bridge import allowed, ai
from pi_sight import SimFrames


def test_each_camera_clock_required():
    frames = SimFrames()
    assert frames.state(1) == 'none'
    assert frames.observe([12, 15], 100) == [True, True]
    assert frames.state(100) == 'ok'
    assert frames.observe([12, 16], 2_000_000_100) == [False, True]
    assert frames.state(2_000_000_100) == 'silent'
    frames.observe([13, 16], 2_000_000_200)
    assert frames.state(2_000_000_200) == 'ok'
    frames.observe([14, 16], 4_000_000_100)
    assert frames.state(4_000_000_100) == 'silent'
    with pytest.raises(ValueError):
        frames.observe([11, 17], 5_000_000_100)


def test_relay_only_permits_fixed_facts():
    facts = dict(internet_ok=True, cctv_ok=True, at_base=True,
                 has_mission=False, has_candidate=True, phase='none')
    msg = dict(role='user', content=json.dumps(facts))
    request = dict(model=ai.API_MODEL, max_tokens=1024, system=ai.SYSTEM, messages=[msg],
                   output_config={'effort': 'low', 'format': {'type': 'json_schema', 'schema': ai.SCHEMA}})
    assert allowed(request)
    assert not allowed(dict(request, system='other'))
    assert not allowed(dict(request, images=['data']))
    for extra in ({'image': 'data'}, {'at_base': 1}, {'phase': 'moving'}, {'mission_id': 'r1'}):
        msg['content'] = json.dumps({**facts, **extra})
        assert not allowed(request)


def test_relay_active_phases_and_no_total_cap(monkeypatch):
    import io
    from types import SimpleNamespace
    import sight_bridge as bridge

    facts = dict(internet_ok=True, cctv_ok=True, at_base=False,
                 has_mission=True, has_candidate=False, phase='moving')
    msg = dict(role='user', content=json.dumps(facts))
    body = dict(model=ai.API_MODEL, max_tokens=1024, system=ai.SYSTEM, messages=[msg],
                output_config={'effort': 'low', 'format': {'type': 'json_schema', 'schema': ai.SCHEMA}})
    assert allowed(body)
    for phase in ('none', 'unknown', 'id-42'):
        msg['content'] = json.dumps(dict(facts, phase=phase))
        assert not allowed(body)
    msg['content'] = json.dumps(facts)
    data = json.dumps(body).encode()
    ticks = [1.]
    statuses, headers = [], {}
    monkeypatch.setattr(bridge, 'time', SimpleNamespace(monotonic=lambda: ticks[0]))
    monkeypatch.setattr(bridge, 'subprocess', SimpleNamespace(
        run=lambda *a, **k: SimpleNamespace(stdout=b'test'), DEVNULL=-3))
    monkeypatch.setattr(bridge, 'HTTPSConnection', lambda *a, **k: SimpleNamespace(
        request=lambda *a: None, close=lambda: None,
        getresponse=lambda: SimpleNamespace(status=200, read=lambda n: b'{}')))
    handler = SimpleNamespace(server=SimpleNamespace(due=0, key='test'),
        path='/v1/messages', headers={'Content-Length':str(len(data)), 'x-api-key':'test'},
        connection=SimpleNamespace(settimeout=lambda t: None), wfile=io.BytesIO(),
        send_header=headers.__setitem__, send_response=statuses.append, send_error=statuses.append, end_headers=lambda: None)
    for i in range(70):
        handler.rfile = io.BytesIO(data)
        bridge.Relay.do_POST(handler)
        ticks[0] += 1
    assert statuses == [200] * 70
    ticks[0] -= .5
    handler.rfile = io.BytesIO(data)
    bridge.Relay.do_POST(handler)
    assert statuses[-1] == 429
    assert headers['Retry-After'] == '1'


def test_pi_report_is_single_utf8_frame(monkeypatch):
    from types import SimpleNamespace
    import pi_sight
    import time
    sent = []
    monkeypatch.setattr(pi_sight, 'sys', SimpleNamespace(stdout=SimpleNamespace(buffer=None)))
    monkeypatch.setattr(pi_sight, 'write_frame', lambda out, data, deadline: sent.append((data, deadline)))
    pi_sight.send_report({'reason': '위치 미확인'})
    data, deadline = sent[0]
    assert data.endswith(b'\n') and json.loads(data) == {'reason': '위치 미확인'}
    assert time.monotonic() < deadline <= time.monotonic() + 1.5


def test_first_request_waits_for_both_cameras(monkeypatch):
    from types import SimpleNamespace
    import sight_bridge as bridge
    samples = {}
    remaining = iter(bridge.CAMERAS)
    monkeypatch.setattr(bridge, 'rclpy', SimpleNamespace(
        ok=lambda: True, spin_once=lambda n, timeout_sec: samples.update({next(remaining): object()})))
    bridge.wait_for_cameras(None, samples)
    assert set(samples) == set(bridge.CAMERAS)
    samples.pop('camera/image_raw')
    ticks = iter([0, 36])
    monkeypatch.setattr(bridge, 'time', SimpleNamespace(monotonic=lambda: next(ticks)))
    with pytest.raises(TimeoutError, match='camera/image_raw'):
        bridge.wait_for_cameras(None, samples)
