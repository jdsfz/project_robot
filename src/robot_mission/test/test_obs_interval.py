"""B 관측 수신 진단(obs_interval)과 mission_node 연결 시험. 진단 전용: 결정은 바뀌지 않아야 한다."""

import json

import pytest
from robot_mission import obs_interval as oi

MS = 1_000_000
LIMIT = 1000 * MS


def test_percentile_nearest_rank():
    assert oi.percentile([], 95) is None
    assert oi.percentile([5], 95) == 5
    values = list(range(1, 101))
    assert oi.percentile(values, 50) == 50
    assert oi.percentile(values, 95) == 95
    assert oi.percentile(values, 100) == 100


def test_gaps_are_monotonic_receipt_intervals():
    d = oi.ObsIntervalDiag()
    mono = 0
    for gap in [0, 66, 67, 400, 1200]:
        mono += gap * MS
        d.on_frame(mono, 10**9 + mono, 1, 1, LIMIT)
    s = d.summary()
    assert s['frames'] == 5 and s['gap_count'] == 4
    assert s['gap_max_ms'] == 1200.0 and s['gaps_over_limit'] == 1
    assert s['gap_p95_ms'] == 1200.0 and s['gap_p50_ms'] == 67.0
    assert s['status_counts'] == {'CAMERA_OK': 5}


def test_window_is_bounded_but_totals_keep_counting():
    d = oi.ObsIntervalDiag(gap_window=10, event_window=3)
    for i in range(100):
        d.on_frame(i * 66 * MS, 0, 1 if i % 2 else 2, 0, LIMIT)
    s = d.summary()
    assert s['gap_window'] == 10 and s['gap_count'] == 99
    assert s['empty_frames'] == 100
    assert len(d.events) == 3 and d.event_count >= 99


def test_stale_receipt_is_recorded_even_between_ticks():
    """STALE 한 장이 두 틱 사이에 왔다 가도 수신 순간에 남는다."""
    d = oi.ObsIntervalDiag()
    d.on_frame(0, 1, 1, 1, LIMIT)
    d.on_tick(10 * MS, 1, LIMIT)
    ev = d.on_frame(40 * MS, 1, 2, 0, LIMIT)          # STALE
    assert ev['kind'] == 'receipt_status' and ev['to'] == 'STALE'
    assert ev['from'] == 'CAMERA_OK' and ev['gap_ms'] == 40.0
    back = d.on_frame(70 * MS, 1, 1, 1, LIMIT)        # OK again before the next tick
    assert back['to'] == 'CAMERA_OK'
    d.on_tick(100 * MS, 1, LIMIT)
    s = d.summary(100 * MS)
    assert s['status_counts'] == {'CAMERA_OK': 2, 'STALE': 1}
    assert 'status:STALE' not in s['tick_causes']     # the tick never saw it


def test_tick_separates_no_receipt_stale_and_ros_age_only():
    d = oi.ObsIntervalDiag()
    assert d.classify(0, 0, LIMIT)[0] == oi.NO_FRAME_YET
    d.on_frame(0, 5 * 10**9, 2, 0, LIMIT)                       # STALE received
    assert d.classify(100 * MS, 5 * 10**9 + 100 * MS, LIMIT)[0] == 'status:STALE'
    cause, age, age_ros = d.classify(1500 * MS, 5 * 10**9 + 1500 * MS, LIMIT)
    assert cause == 'no_receipt+status:STALE' and age == 1500 * MS
    d.on_frame(2000 * MS, 5 * 10**9 + 2000 * MS, 1, 1, LIMIT)
    # Monotonic age short, ROS (sim) clock jumped: not a receipt gap.
    cause, age, age_ros = d.classify(2100 * MS, 5 * 10**9 + 3500 * MS, LIMIT)
    assert cause == oi.ROS_AGE_ONLY and age == 100 * MS and age_ros == 1500 * MS
    assert d.classify(2100 * MS, 0, LIMIT)[0] == oi.OK            # ROS clock unknown


def test_slow_receipt_is_separate_from_no_receipt():
    """별도 수신 한도가 있으면 느린 시뮬(벽시계 1.11 s, ROS 0.2 s)을 무수신과 구분한다."""
    ros, wall = 5 * 10**9, 2000 * MS
    d = oi.ObsIntervalDiag(receipt_limit_ns=wall)
    d.on_frame(0, ros, 1, 1, LIMIT)
    cases = [(999, 200, oi.OK), (1110, 200, oi.SLOW_RECEIPT), (1999, 999, oi.SLOW_RECEIPT),
             (2000, 200, oi.NO_RECEIPT), (1110, 1000, oi.NO_RECEIPT),
             (1110, -1, oi.NO_RECEIPT)]
    for age, age_ros, cause in cases:
        assert d.classify(age * MS, ros + age_ros * MS, LIMIT)[0] == cause, (age, age_ros)
    assert d.classify(1110 * MS, 0, LIMIT)[0] == oi.NO_RECEIPT    # ROS clock unknown
    event = d.on_tick(1110 * MS, ros + 200 * MS, LIMIT)
    assert event is None                                          # the first class is no change
    event = d.on_tick(2000 * MS, ros + 300 * MS, LIMIT)
    assert (event['from'], event['to']) == (oi.SLOW_RECEIPT, oi.NO_RECEIPT)
    assert event['limit_ms'] == 1000.0 and event['receipt_limit_ms'] == 2000.0
    d.on_frame(2100 * MS, ros + 400 * MS, 1, 1, LIMIT)
    d.on_frame(3300 * MS, ros + 600 * MS, 1, 1, LIMIT)
    s = d.summary()
    assert s['gaps_over_limit'] == 2 and s['gaps_over_receipt_limit'] == 1


def test_without_a_receipt_limit_the_classes_are_unchanged():
    d = oi.ObsIntervalDiag()
    d.on_frame(0, 10**9, 1, 1, LIMIT)
    assert d.classify(1110 * MS, 10**9 + 200 * MS, LIMIT)[0] == oi.NO_RECEIPT
    assert d.receipt_limit(LIMIT) == LIMIT


def test_tick_events_only_on_change_and_longest_run():
    d = oi.ObsIntervalDiag()
    d.on_frame(0, 1, 1, 1, LIMIT)
    events = [d.on_tick(t * 100 * MS, 1, LIMIT, active=True) for t in range(1, 16)]
    changes = [e for e in events if e]
    assert len(changes) == 1 and changes[0]['to'] == oi.NO_RECEIPT
    assert changes[0]['from'] == oi.OK and changes[0]['age_ms'] == 1000.0
    s = d.summary(1500 * MS)
    assert s['tick_causes'] == {oi.OK: 9, oi.NO_RECEIPT: 6}
    assert s['active_tick_causes'] == s['tick_causes']
    assert s['longest_ms'][oi.NO_RECEIPT] == 500.0
    assert s['age_max_ms'] == 1500.0


def test_mission_reason_event_carries_receipt_context():
    d = oi.ObsIntervalDiag()
    assert d.on_mission(0, 1, LIMIT, None, 'tick') is None        # no mission at start
    d.on_frame(0, 10**9, 2, 0, LIMIT)                              # STALE
    m = {'mission_id': 'm1', 'phase': 'moving', 'point': 'handover', 'reason': ''}
    first = d.on_mission(50 * MS, 10**9 + 50 * MS, LIMIT, m, 'tick')
    assert first['kind'] == 'mission_reason' and first['previous_phase'] is None
    assert d.on_mission(60 * MS, 10**9, LIMIT, m, 'tick') is None  # unchanged
    lost = d.on_mission(70 * MS, 10**9 + 70 * MS, LIMIT, m | {'reason': 'input_lost'},
                        'frame', accepted_ros=10**9 - 900 * MS)
    assert lost['reason'] == 'input_lost' and lost['where'] == 'frame'
    assert lost['mission_id'] == 'm1' and lost['phase'] == 'moving'
    assert lost['last_status'] == 'STALE' and lost['receipt_cause'] == 'status:STALE'
    assert lost['age_ms'] == 70.0 and lost['accepted_age_ros_ms'] == 970.0
    assert lost['limit_ms'] == 1000.0
    assert d.summary()['reason_events'] == 2


def test_summary_is_json_ready():
    d = oi.ObsIntervalDiag()
    d.on_frame(0, 1, 7, 0, None)
    d.on_tick(MS, 1, None)
    text = json.dumps(d.summary(MS))
    assert 'code7' in text


# ------------------------------------------------------------------ node wiring (mock)
@pytest.fixture
def node():
    rclpy = pytest.importorskip('rclpy')
    pytest.importorskip('project_robot_interfaces.msg')
    from robot_mission import mission_node
    rclpy.try_shutdown()
    rclpy.init(args=['--ros-args'])
    n = mission_node.MissionNode()
    yield n
    n.bridge.close()
    n.destroy_node()
    rclpy.try_shutdown()


def _array(status):
    from project_robot_interfaces.msg import TargetObservationArray
    msg = TargetObservationArray()
    msg.camera_id, msg.session_id, msg.source_status = 'fake_cctv_0', 's0', status
    return msg


def test_node_counts_receipts_and_ticks_without_touching_decisions(node):
    limit = node.bridge.config.frame_timeout_ns
    node.on_frame(_array(1))
    node.on_frame(_array(2))
    node.on_timer()
    report = node.obs_diag_report()
    s = report['summary']
    assert s['frames'] == 2 and s['status_counts'] == {'CAMERA_OK': 1, 'STALE': 1}
    assert s['ticks'] == 1 and s['tick_causes'] == {'status:STALE': 1}
    assert report['limit_ms'] == limit / 1e6
    assert node.bridge.config.frame_timeout_ns == limit     # limits untouched
    assert any(e['kind'] == 'receipt_status' for e in report['recent_events'])
    assert not any('obs_rx_diag' in p.topic_name for p in node.publishers)  # logs only
    json.dumps(report)


def test_node_diagnostic_failure_never_reaches_the_mission(node):
    class Broken:
        def __getattr__(self, name):
            raise RuntimeError('boom')
    node.obs_diag = Broken()
    node.on_frame(_array(1))          # must not raise
    node.on_timer()
    assert node._obs_diag_failed
    node.on_frame(_array(1))
    node.on_timer()


def test_idle_frames_and_ticks_alternating_log_nothing():
    """회귀: 임무 없음에서 frame 경로({})와 tick 경로(phase idle)가 번갈아도 사건이 없다."""
    d = oi.ObsIntervalDiag()
    idle_tick = {'mission_id': '', 'phase': 'idle', 'target': None}
    for i in range(50):
        mono = i * 33 * MS
        d.on_frame(mono, 10**9 + mono, 1, 0, LIMIT)
        assert d.on_mission(mono, 10**9 + mono, LIMIT, {}, 'frame', accepted_ros=5) is None
        assert d.on_mission(mono, 10**9 + mono, LIMIT, idle_tick, 'tick') is None
        assert d.on_mission(mono, 10**9 + mono, LIMIT, None, 'frame') is None
    assert d.reason_events == 0


def test_mission_close_to_idle_logs_once_without_accepted_age():
    d = oi.ObsIntervalDiag()
    d.on_frame(0, 10**9, 1, 1, LIMIT)
    m = {'mission_id': 'm1', 'phase': 'completed', 'reason': '', 'target': ['c', 's', 1]}
    assert d.on_mission(0, 10**9, LIMIT, m, 'tick', accepted_ros=10**9)['mission_id'] == 'm1'
    gone = d.on_mission(MS, 10**9 + MS, LIMIT, {'mission_id': '', 'phase': 'idle'}, 'tick',
                        accepted_ros=10**9)
    assert gone['mission_id'] is None and gone['accepted_age_ros_ms'] is None
    assert d.on_mission(2 * MS, 10**9, LIMIT, {}, 'frame') is None
    assert d.reason_events == 2


def test_node_idle_does_not_flood(node):
    for _ in range(10):
        node.on_frame(_array(1))
        node.on_timer()
    assert node.obs_diag.reason_events == 0
    assert not [e for e in node.obs_diag.recent_events(100) if e['kind'] == 'mission_reason']
