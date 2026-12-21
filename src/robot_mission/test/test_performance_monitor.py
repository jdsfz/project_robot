"""performance_monitor tests: pure stats (no ROS) and one isolated ROS run."""
import csv
import json
import struct
import time
import uuid

import pytest

from robot_mission import perf_stats as ps


# ---- RateStats ----

def test_rate_never_ok_stale():
    r = ps.RateStats(window_sec=5.0, gap_sec=0.5, stale_sec=2.0)
    assert r.snapshot(0.0)['status'] == 'never' and r.snapshot(0.0)['hz'] is None
    for i in range(11):
        r.add(10.0 + i * 0.2)          # 5 Hz
    s = r.snapshot(12.0)
    assert s['status'] == 'ok' and s['hz'] == pytest.approx(5.0)
    assert s['jitter_ms'] == pytest.approx(0.0, abs=1e-6) and s['gaps'] == 0
    s = r.snapshot(15.0)
    assert s['status'] == 'stale' and s['hz'] == 0.0 and s['age_s'] == pytest.approx(3.0)


def test_rate_gap_and_jitter_counted():
    r = ps.RateStats(window_sec=10.0, gap_sec=0.5, stale_sec=5.0)
    for t in (0.0, 0.2, 0.4, 1.4, 1.6):
        r.add(t)
    s = r.snapshot(1.6)
    assert s['gaps'] == 1 and s['max_gap_ms'] == pytest.approx(1000.0)
    assert s['max_ms'] == pytest.approx(1000.0) and s['jitter_ms'] > 300


def test_rate_buffer_is_bounded():
    r = ps.RateStats(window_sec=1e9, maxlen=100)
    for i in range(10_000):
        r.add(i * 0.001)
    assert len(r.times) == 100 and r.count == 10_000


# ---- heartbeat ----

def test_heartbeat_drops_resets_and_bad_text():
    h = ps.HeartbeatStats(gap_sec=0.5)
    for t, text in ((0.0, 'abc 0'), (0.2, 'abc 1'), (0.4, 'abc 4'),     # 2, 3 dropped
                    (0.6, 'xyz 0'),                                     # new session
                    (0.8, 'xyz 1'), (1.0, 'garbage'), (1.2, 'xyz 0')):  # seq back = reset
        h.add(t, text)
    s = h.snapshot(1.2)
    assert (s['dropped'], s['resets'], s['bad'], s['session'], s['seq']) == (2, 2, 1, 'xyz', 0)
    assert s['count'] == 6       # the malformed text is not an arrival


def test_heartbeat_malformed_never_counts_as_alive():
    """Unicode digits, huge numbers, extra fields and non-text are bad, not arrivals."""
    h = ps.HeartbeatStats(stale_sec=1.0)
    h.add(0.0, 'abc 1')
    for t, text in ((0.5, 'abc \u00b2'), (0.6, 'abc ' + '9' * 19), (0.7, 'abc 1 2'),
                    (0.8, None), (0.9, 'a' * 200 + ' 1'), (1.0, ' 3'), (1.1, 'ab\u00e9 3')):
        h.add(t, text)
    s = h.snapshot(1.5)
    assert s['bad'] == 7 and s['count'] == 1 and s['status'] == 'stale' and s['seq'] == 1


def test_perf_malformed_stream_goes_stale_and_hides_old_values():
    p = ps.PerfStats(stale_sec=2.0)
    p.add(0.0, '{"tick_ms": 4}')
    for t in (1.0, 2.0, 3.0):
        p.add(t, '{"tick_ms": "bad"}')     # keeps arriving, but malformed
    s = p.snapshot(3.0)
    assert s['status'] == 'stale' and s['tick_ms'] is None and s['errors'] == 3
    assert ps.parse_perf('{"tick_ms": 1e300}')[0] is None
    assert ps.parse_perf('{"tick_ms": 1e999}')[0] is None
    assert ps.parse_perf(' ' * (ps.MAX_TEXT + 1))[0] is None


def test_state_real_keys_and_bad_values():
    # keys as mission_bridge.mission_state builds them when idle
    idle = {'a_ready': True, 'a_session': 's', 'auto_on': False, 'auto_off_reasons': [],
            'estop': 'off', 'mission_id': '', 'phase': 'idle', 'd_link': None}
    f, err = ps.parse_state(json.dumps(idle))
    assert err is None and (f['phase'], f['estop'], f['auto_on'], f['d_link']) == (
        'idle', 'off', False, None)
    f, _ = ps.parse_state(json.dumps({'phase': 'x' * 500, 'mission_id': {'a': 1}}))
    assert len(f['phase']) == 64 and f['mission_id'] == 'invalid'
    assert ps.parse_state('x' * (ps.MAX_TEXT + 1))[0] is None


# ---- /clock ----

def _clock_cdr(sec, nsec, little=True):
    return bytes([0, 1 if little else 0, 0, 0]) + struct.pack(
        '<iI' if little else '>iI', sec, nsec)


def test_clock_cdr_parse_both_endians_and_bad():
    assert ps.parse_clock_cdr(_clock_cdr(12, 500_000_000)) == pytest.approx(12.5)
    assert ps.parse_clock_cdr(_clock_cdr(3, 0, little=False)) == pytest.approx(3.0)
    assert ps.parse_clock_cdr(b'\x00\x01') is None
    assert ps.parse_clock_cdr(_clock_cdr(1, 2_000_000_000)) is None


def test_rtf_reset_and_stale():
    c = ps.ClockRtf(window_sec=5.0, stale_sec=1.0)
    for i in range(11):
        c.add(i * 0.1, 100.0 + i * 0.05)    # sim at half speed
    s = c.snapshot(1.0)
    assert s['rtf'] == pytest.approx(0.5) and s['hz'] == pytest.approx(10.0)
    c.add(1.1, 0.0)                          # world reset: sim goes back
    c.add(1.2, 0.1)
    s = c.snapshot(1.2)
    assert s['resets'] == 1 and s['rtf'] == pytest.approx(1.0)
    assert c.snapshot(5.0)['status'] == 'stale' and c.snapshot(5.0)['rtf'] == 0.0


# ---- mission/performance JSON ----

def test_perf_parse_keys_null_and_rejects():
    ok, err = ps.parse_perf('{"tick_ms": 3.5, "tick_gap_ms": null, "tcp_queue_ms": 0}')
    assert err is None and ok == {'tick_ms': 3.5, 'tick_gap_ms': None, 'tcp_queue_ms': 0.0,
                                  'tcp_process_ms': None}
    for bad in ('[1]', 'nope', '{"tick_ms": -1}', '{"tick_ms": "3"}', '{"tick_ms": true}',
                '{"tick_ms": NaN}'):
        assert ps.parse_perf(bad)[0] is None


def test_perf_stats_peak_and_stale_hides_last():
    p = ps.PerfStats(stale_sec=3.0)
    p.add(0.0, json.dumps({'tick_ms': 2, 'tick_gap_ms': 120}))
    p.add(1.0, json.dumps({'tick_ms': 9, 'tick_gap_ms': 105}))
    p.add(2.0, 'broken')
    s = p.snapshot(2.0)
    assert s['tick_ms'] == 9 and s['tick_gap_ms_peak'] == 120 and s['errors'] == 1
    s = p.snapshot(10.0)
    assert s['status'] == 'stale' and s['tick_ms'] is None and s['tick_ms_peak'] == 9


# ---- C state, GPU, D ----

def test_state_fields_and_d_link():
    f, err = ps.parse_state(json.dumps({'phase': 'moving', 'mission_id': 'm1', 'auto_on': True,
                                        'd_link': {'connected': False}, 'extra': 1}))
    assert err is None and f['phase'] == 'moving' and f['d_link'] == 'not connected'
    assert f['estop'] is None
    assert ps.parse_state('[]')[1] == 'not an object'


def test_gpu_csv():
    assert ps.parse_gpu_csv('3, 2604, 16303\n[N/A], 10, 20\nbad\n') == [
        (3.0, 2604.0, 16303.0), (None, 10.0, 20.0)]
    assert ps.parse_gpu_csv('') == []


def test_d_camera_and_seq_rate():
    state = {'robots': {'r1': {'inputs': {'camera': {'status': 'ok',
                                                     'value': {'rx_hz': 14.9, 'seq': 30}}}}}}
    assert ps.d_camera_from_state(state, 'r1') == {'status': 'ok', 'rx_hz': 14.9, 'seq': 30}
    assert ps.d_camera_from_state(state, 'r9') is None
    assert ps.d_camera_from_state({'robots': {'r1': {'inputs': {'camera': {
        'status': 'never', 'value': None}}}}}, 'r1')['seq'] is None
    s = ps.SeqRate()
    s.add(0.0, 30)
    s.add(2.0, 60)
    assert s.fps == pytest.approx(15.0)
    s.add(3.0, 5)                       # D restarted
    assert s.resets == 1 and s.fps is None


def test_check_options():
    ps.check_options({'duration_sec': 0, 'refresh_sec': 0.5, 'max_processes': 3})
    for bad in ({'duration_sec': -1}, {'refresh_sec': 0}, {'window_sec': float('inf')},
                {'max_processes': 0}, {'max_processes': 2.5}, {'gpu_period_sec': True},
                {'stale_sec': 'x'}):
        with pytest.raises(ValueError, match='bad option'):
            ps.check_options(bad)


def test_fmt_na():
    assert ps.fmt(None) == 'NA' and ps.fmt(float('nan')) == 'NA' and ps.fmt(1.25, 1) == '1.2'


# ---- ROS: isolated domain, passive, QoS matching, namespace ----

rclpy = pytest.importorskip('rclpy')


@pytest.fixture
def ros(monkeypatch):
    monkeypatch.setenv('ROS_AUTOMATIC_DISCOVERY_RANGE', 'LOCALHOST')
    yield
    rclpy.try_shutdown()


def test_monitor_end_to_end_passive(ros, tmp_path):
    """Best-effort and reliable publishers are both received; the monitor publishes nothing."""
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.qos import qos_profile_sensor_data, QoSProfile
    from rosgraph_msgs.msg import Clock
    from sensor_msgs.msg import Image
    from std_msgs.msg import String

    from robot_mission.performance_monitor import CSV_COLUMNS, PerformanceMonitor

    out = tmp_path / 'perf.csv'
    # Unique names: other sessions on this PC may use the same domain.
    u = f'/t{uuid.uuid4().hex[:8]}'
    rclpy.init(args=['--ros-args', '-r', f'__ns:={u}/r1', '-p', f'csv_path:={out}',
                     '-p', f'camera_topic:={u}/camera', '-p', 'gpu_enable:=false',
                     '-p', f'heartbeat_topic:={u}/hb', '-p', f'state_topic:={u}/state',
                     '-p', f'clock_topic:={u}/clock', '-p', f'observations_topic:={u}/obs',
                     '-p', 'refresh_sec:=0.5', '-p', 'plain:=true'], domain_id=93)
    pub = rclpy.create_node('fake_sources')
    hb = pub.create_publisher(String, f'{u}/hb', qos_profile_sensor_data)
    perf = pub.create_publisher(String, f'{u}/r1/mission/performance', 10)   # relative name
    state = pub.create_publisher(String, f'{u}/state', 10)
    clock = pub.create_publisher(Clock, f'{u}/clock', 10)
    cam = pub.create_publisher(Image, f'{u}/camera', QoSProfile(depth=5))
    k = [0]

    def tick():
        k[0] += 1
        hb.publish(String(data=f'sess {k[0]}'))
        c = Clock()
        c.clock.sec, c.clock.nanosec = divmod(k[0] * 50_000_000, 1_000_000_000)
        clock.publish(c)        # 0.05 sim s per 0.1 s wall -> RTF 0.5
        cam.publish(Image(height=2, width=2, encoding='mono8', step=2, data=bytes(4)))
        if k[0] % 5 == 0:
            perf.publish(String(data=json.dumps({'tick_ms': 1.5, 'tick_gap_ms': 101,
                                                 'tcp_queue_ms': None, 'tcp_process_ms': 0.2})))
            state.publish(String(data=json.dumps({'phase': 'idle', 'mission_id': ''})))
    pub.create_timer(0.1, tick)
    mon = PerformanceMonitor()
    ex = SingleThreadedExecutor()
    ex.add_node(pub)
    ex.add_node(mon)
    end = time.monotonic() + 6.0
    while time.monotonic() < end:
        ex.spin_once(timeout_sec=0.05)
    row, _ = mon.sample()
    notes = {w.key: w.note for w in mon.watched}
    names = mon.get_publisher_names_and_types_by_node('performance_monitor', f'{u}/r1')
    mon_pubs = {n for n, _ in names}
    mon.close()
    ex.shutdown()
    mon.destroy_node()
    pub.destroy_node()

    assert 'best_effort' in notes['heartbeat'] and 'reliable' in notes['camera']
    assert notes['perf'].startswith(f'{u}/r1/mission/performance')
    assert row['hb_status'] == 'ok' and row['hb_hz'] == pytest.approx(10.0, rel=0.3)
    assert row['camera_hz'] == pytest.approx(10.0, rel=0.3)
    assert row['clock_rtf'] == pytest.approx(0.5, rel=0.2)
    assert row['perf_status'] == 'ok' and row['tick_gap_ms'] == 101
    assert row['tcp_queue_ms'] is None and row['c_phase'] == 'idle'
    assert row['obs_status'] == 'never' and row['d_status'] == 'off'
    assert mon_pubs <= {'/rosout', '/parameter_events'}     # passive: no own topics
    with open(out, encoding='utf-8') as f:
        rows = list(csv.reader(f))
    assert tuple(rows[0]) == CSV_COLUMNS and len(rows) >= 5


@pytest.mark.parametrize('args,match', [
    (['-p', 'refresh_sec:=0.0'], 'refresh_sec'),
    (['-p', 'duration_sec:=-5.0'], 'duration_sec'),
    (['-p', 'd_url:=localhost:8080'], 'd_url'),
])
def test_monitor_rejects_bad_options_before_threads(ros, args, match):
    import threading
    from robot_mission.performance_monitor import PerformanceMonitor
    rclpy.init(args=['--ros-args', '-p', 'gpu_enable:=false'] + args, domain_id=93)
    before = threading.active_count()
    with pytest.raises(ValueError, match=match):
        PerformanceMonitor()
    assert threading.active_count() == before


def test_monitor_refuses_existing_csv(ros, tmp_path):
    from robot_mission.performance_monitor import PerformanceMonitor
    out = tmp_path / 'old.csv'
    out.write_text('keep me')
    rclpy.init(args=['--ros-args', '-p', 'gpu_enable:=false', '-p', f'csv_path:={out}'],
               domain_id=93)
    with pytest.raises(ValueError, match='csv_overwrite'):
        PerformanceMonitor()
    assert out.read_text() == 'keep me'
