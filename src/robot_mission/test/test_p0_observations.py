"""P0 관측 두 경로 (p0_observations). ROS·네트워크 없이 가상 시각으로 돈다."""

from copy import deepcopy
from types import SimpleNamespace as NS

import pytest

from robot_mission import observation_intake as intake
from robot_mission.p0_observations import CCTV_ID, ONBOARD_ID, P0Observations

MS = 1_000_000
SEC = 1000 * MS
NOW = 100 * SEC
MONO = 7 * SEC      # ROS 시계와 다른 값
WORN, NOT_WORN, UNKNOWN = intake.PPE_WORN, intake.PPE_NOT_WORN, intake.PPE_UNKNOWN
OK, STALE, DISCONNECTED = (
    intake.SOURCE_CAMERA_OK, intake.SOURCE_STALE, intake.SOURCE_DISCONNECTED)


def stamp(ns):
    return NS(sec=ns // SEC, nanosec=ns % SEC)


def ppe(state, confirmed, reason=''):
    return NS(state=state, confirmed_state=confirmed, reason=reason,
              confidence=0.9 if state else 0.0)


def person(track=1, state=NOT_WORN, confirmed=None, *, at=NOW, valid_ns=60 * SEC, reason='',
           **changes):
    """유효기간은 기본 60초다: 프레임 만료 시험이 valid_until 때문에 통과하지 않게 한다."""
    helmet = ppe(state, state if confirmed is None else confirmed, reason)
    return NS(**({
        'observation_id': f'o{track}', 'track_id': track, 'track_state': intake.TRACK_TRACKED,
        'last_seen': stamp(at), 'valid_until': stamp(at + valid_ns), 'position_valid': True,
        'position': NS(x=1.0, y=2.0, z=0.0), 'helmet': helmet, 'vest': ppe(0, 0),
        'gloves': ppe(0, 0)} | changes))


def frame(camera, *people, at=NOW, session='s1', status=OK, frame_id='map'):
    return NS(header=NS(stamp=stamp(at), frame_id=frame_id), camera_id=camera,
              session_id=session, source_status=status, observations=list(people))


def cctv(*people, **kwargs):
    return frame(CCTV_ID, *people, **kwargs)


def onboard(*people, **kwargs):
    return frame(ONBOARD_ID, *people, **kwargs)


@pytest.fixture
def p0():
    return P0Observations()


def arrived(*people, **kwargs):
    """탑재 카메라 관측 하나를 막 받은 상태."""
    out = P0Observations()
    out.onboard(onboard(*people, **kwargs), NOW, MONO)
    return out


# CCTV: 넘길 관측 고르기 -----------------------------------------------------------

@pytest.mark.parametrize('people', [(), (person(),), (person(1), person(2, WORN))])
def test_new_cctv_frames_go_on_unchanged(p0, people):
    msg = cctv(*people)
    before = deepcopy(msg)
    assert p0.cctv(msg, NOW, MONO) is True
    assert msg == before
    assert p0.health(NOW, MONO) == 'ok'     # 정상 0명도 정상


@pytest.mark.parametrize('msg', [
    onboard(person()), frame('cctv_1', person()), frame('', person()), None,
    cctv(person(), session=''), cctv(person(), at=NOW + 201 * MS),
    NS(**(vars(cctv()) | {'header': NS(stamp=NS(sec=-1, nanosec=0), frame_id='map')})),
    NS(**(vars(cctv()) | {'observations': None}))])
def test_a_wrong_camera_or_unusable_message_is_not_stored(p0, msg):
    assert p0.cctv(msg, NOW, MONO) is False
    assert p0.health(NOW, MONO) == 'never'


def test_a_clock_that_has_not_started_takes_nothing(p0):
    assert p0.cctv(cctv(at=0), 0, MONO) is False
    assert p0.health(0, MONO) == 'never'


def test_a_small_clock_lead_is_allowed(p0):
    assert p0.cctv(cctv(at=NOW + 200 * MS), NOW, MONO) is True
    assert p0.health(NOW, MONO) == 'ok'


def test_older_and_repeated_frames_do_not_go_on_or_count_as_received(p0):
    assert p0.cctv(cctv(person()), NOW, MONO)
    later = MONO + 1999 * MS
    assert p0.cctv(cctv(person()), NOW, later) is False
    assert p0.cctv(cctv(person(at=NOW - MS), at=NOW - MS), NOW, later) is False
    assert p0.cctv(onboard(at=NOW + MS), NOW, later) is False
    assert p0.health(NOW, later) == 'ok'
    assert p0.health(NOW, MONO + 2 * SEC) == 'timeout'


def test_a_frame_that_arrives_too_late_does_not_go_on(p0):
    assert p0.cctv(cctv(person(at=NOW - SEC), at=NOW - SEC), NOW, MONO) is False
    assert p0.health(NOW, MONO) == 'expired'
    assert p0.cctv(cctv(at=NOW - SEC + 1), NOW, MONO) is True


def test_other_content_at_the_same_stamp_goes_on_for_the_conflict_check(p0):
    assert p0.cctv(cctv(person(1)), NOW, MONO)
    assert p0.cctv(cctv(person(2)), NOW, MONO) is True


# CCTV: 상태 ----------------------------------------------------------------------

@pytest.mark.parametrize('status,health', [
    (0, 'unknown'), (2, 'stale'), (3, 'disconnected'), (4, 'invalid'), (9, 'unknown')])
def test_a_source_fault_goes_on_at_once_even_at_the_same_stamp(p0, status, health):
    assert p0.cctv(cctv(person()), NOW, MONO)
    assert p0.cctv(cctv(status=status), NOW, MONO) is True
    assert p0.health(NOW, MONO) == health
    assert p0.cctv(cctv(person()), NOW, MONO) is False      # 같은 시각의 정상 관측으로 못 덮는다
    assert p0.health(NOW, MONO) == health
    assert p0.cctv(cctv(at=NOW + MS), NOW + MS, MONO) is True
    assert p0.health(NOW + MS, MONO) == 'ok'


@pytest.mark.parametrize('msg', [
    cctv(person(), status=STALE), cctv(person(), frame_id='odom')])
def test_a_frame_against_the_message_rules_is_invalid(p0, msg):
    p0.cctv(msg, NOW, MONO)
    assert p0.health(NOW, MONO) == 'invalid'


@pytest.mark.parametrize('changes', [
    {'position_valid': False}, {'track_state': intake.TRACK_EXPIRED}, {'track_id': -1}])
def test_an_unusable_person_is_no_camera_fault(p0, changes):
    p0.cctv(cctv(person(**changes)), NOW, MONO)
    assert p0.health(NOW, MONO) == 'ok'


def test_expiry_runs_on_the_ros_clock(p0):
    p0.cctv(cctv(person()), NOW, MONO)
    assert p0.health(NOW + SEC - 1, MONO) == 'ok'
    assert p0.health(NOW + SEC, MONO) == 'expired'


def test_silence_runs_on_the_monotonic_clock_while_gazebo_is_paused(p0):
    p0.cctv(cctv(person()), NOW, MONO)
    assert p0.health(NOW, MONO + 2 * SEC - 1) == 'ok'
    assert p0.health(NOW, MONO + 2 * SEC) == 'timeout'


def test_a_fault_repeated_on_a_stopped_clock_is_still_received(p0):
    for i in range(4):
        assert p0.cctv(cctv(status=DISCONNECTED), NOW, MONO + i * SEC) is True
    assert p0.health(NOW, MONO + 4 * SEC) == 'disconnected'


# 세션과 시계 -----------------------------------------------------------------------

def test_an_ended_session_never_comes_back(p0):
    assert p0.cctv(cctv(session='s1'), NOW, MONO)
    assert p0.cctv(cctv(session='s2'), NOW, MONO) is True       # 같은 시각이어도 새 세션
    assert p0.cctv(cctv(person(), at=NOW + MS, session='s1'), NOW + MS, MONO) is False
    assert p0.cctv(cctv(at=NOW + 2 * MS, session='s2'), NOW + 2 * MS, MONO) is True


def test_an_older_frame_of_another_session_does_not_end_the_current_one(p0):
    assert p0.cctv(cctv(session='s2'), NOW, MONO)
    assert p0.cctv(cctv(at=NOW - MS, session='s1'), NOW, MONO) is False
    assert p0.cctv(cctv(at=NOW + MS, session='s2'), NOW + MS, MONO) is True


@pytest.mark.parametrize('session', ['s2', 's3'])
def test_a_clock_reset_drops_old_frames_but_not_the_ended_sessions(p0, session):
    p0.cctv(cctv(session='s1'), NOW, MONO)
    p0.cctv(cctv(person(), session='s2'), NOW, MONO)
    p0.onboard(onboard(person()), NOW, MONO)
    assert p0.receipt_ok(NOW, MONO) is True
    start = 500 * MS
    assert p0.health(start, MONO) == 'never'
    assert p0.receipt_ok(start, MONO) is False
    assert p0.cctv(cctv(at=start, session='s1'), start, MONO) is False
    assert p0.cctv(cctv(at=start, session=session), start, MONO) is True
    assert p0.health(start, MONO) == 'ok'


# 탑재 카메라: 수령 확인 --------------------------------------------------------------

def test_one_confirmed_unworn_person_allows_the_receipt():
    assert arrived(person()).receipt_ok(NOW, MONO) is True


@pytest.mark.parametrize('people', [
    (person(1), person(2, WORN)),
    (person(1), person(2, track_state=intake.TRACK_EXPIRED))])
def test_a_worn_or_gone_person_does_not_block_it(people):
    assert arrived(*people).receipt_ok(NOW, MONO) is True


@pytest.mark.parametrize('people', [
    (),
    (person(1, WORN),),
    (person(1, UNKNOWN),),
    (person(1, NOT_WORN, UNKNOWN),),
    (person(1, UNKNOWN, NOT_WORN),),
    (person(1, reason='not_in_scope'),),
    (person(1, position_valid=False),),
    (person(1, track_state=intake.TRACK_TEMPORARILY_LOST),),
    (person(1, track_state=intake.TRACK_EXPIRED),),
    (person(1), person(2)),
    (person(1), person(1)),
    (person(1), person(2, UNKNOWN)),
    (person(1), person(2, WORN, UNKNOWN)),
    (person(1), person(2, WORN, position_valid=False)),
    (person(1), person(2, track_state=intake.TRACK_TEMPORARILY_LOST))])
def test_nobody_several_or_unclear_people_refuse_it(people):
    assert arrived(*people).receipt_ok(NOW, MONO) is False
    assert arrived(*reversed(people)).receipt_ok(NOW, MONO) is False


@pytest.mark.parametrize('changes', [
    {'status': STALE}, {'status': DISCONNECTED}, {'frame_id': 'odom'}])
def test_a_bad_onboard_frame_refuses_it(changes):
    assert arrived(person(), **changes).receipt_ok(NOW, MONO) is False


def test_the_receipt_needs_a_fresh_onboard_frame(p0):
    assert p0.receipt_ok(NOW, MONO) is False
    p0.onboard(onboard(person()), NOW, MONO)
    assert p0.receipt_ok(NOW + SEC - 1, MONO + 2 * SEC - 1) is True
    assert p0.receipt_ok(NOW + SEC - 1, MONO + 2 * SEC) is False
    assert p0.receipt_ok(NOW + SEC, MONO) is False


def test_the_receipt_keeps_to_the_valid_until_of_b():
    p0 = arrived(person(valid_ns=300 * MS))
    assert p0.receipt_ok(NOW + 300 * MS - 1, MONO) is True
    assert p0.receipt_ok(NOW + 300 * MS, MONO) is False


def test_two_contents_at_one_stamp_refuse_it_until_a_newer_frame(p0):
    p0.onboard(onboard(person(1)), NOW, MONO)
    p0.onboard(onboard(person(2)), NOW, MONO)
    assert p0.receipt_ok(NOW, MONO) is False
    p0.onboard(onboard(person(1)), NOW, MONO)
    assert p0.receipt_ok(NOW, MONO) is False
    p0.onboard(onboard(person(1), at=NOW + MS), NOW + MS, MONO)
    assert p0.receipt_ok(NOW + MS, MONO) is True


# 두 카메라는 섞이지 않는다 --------------------------------------------------------------

def test_cctv_never_supports_a_receipt(p0):
    p0.cctv(cctv(person()), NOW, MONO)
    p0.onboard(cctv(person()), NOW, MONO)       # CCTV 관측이 탑재 토픽으로 와도
    assert p0.receipt_ok(NOW, MONO) is False


def test_the_same_track_number_on_both_cameras_means_nothing(p0):
    p0.cctv(cctv(person(1)), NOW, MONO)
    p0.onboard(onboard(person(1, WORN)), NOW, MONO)
    assert p0.receipt_ok(NOW, MONO) is False
    p0.onboard(onboard(person(9), at=NOW + MS), NOW + MS, MONO)
    assert p0.receipt_ok(NOW + MS, MONO) is True


def test_the_onboard_camera_does_not_change_the_cctv_state(p0):
    assert p0.onboard(onboard(person()), NOW, MONO) is None
    assert p0.health(NOW, MONO) == 'never'
    p0.cctv(cctv(), NOW, MONO)
    p0.onboard(onboard(status=DISCONNECTED, at=NOW + MS), NOW + MS, MONO)
    assert p0.health(NOW + MS, MONO) == 'ok'


def test_post_stop_binding_is_onboard_only():
    obs = P0Observations()
    obs.cctv(cctv(person(7)), NOW, MONO)
    obs.onboard(onboard(person(2)), NOW, MONO)
    assert obs.receipt_target(NOW, MONO, NOW) is None
    assert obs.receipt_target(NOW, MONO, NOW - MS) == (ONBOARD_ID, 's1', 2)
    obs.onboard(onboard(person(2), person(7), at=NOW + MS), NOW + MS, MONO + MS)
    assert obs.receipt_target(NOW + MS, MONO + MS, NOW - MS) is None


def test_count_is_unknown_for_unhealthy_video():
    obs = P0Observations()
    assert obs.cctv_count(NOW, MONO) is None
    obs.cctv(cctv(), NOW, MONO)
    assert obs.cctv_count(NOW, MONO) == 0
    obs.cctv(cctv(person(), at=NOW+MS), NOW+MS, MONO+MS)
    assert obs.cctv_count(NOW+MS, MONO+MS) == 1
    obs.cctv(cctv(status=STALE, at=NOW+2*MS), NOW+2*MS, MONO+2*MS)
    assert obs.cctv_count(NOW+2*MS, MONO+2*MS) is None


def test_gazebo_cctv_health_transitions(p0):
    """Use real C logic on two synthetic clocks without opening ROS endpoints."""
    import json

    pytest.importorskip('project_robot_interfaces.msg')
    from robot_mission.mission_node import MissionNode

    events = []

    class Node:
        gazebo_pi = True
        _last_gazebo_health = None
        dual = p0
        now_ns = NOW
        state = MissionNode.state
        _log_gazebo_health = MissionNode._log_gazebo_health

        def now(self):
            return self.now_ns

        def log(self, level, text):
            events.append((level, text))

    node = Node()
    node.p0 = None
    assert node.state(MONO) == 'none'
    assert node.state(MONO) == 'none'
    assert len(events) == 1
    assert p0.cctv(cctv(at=NOW - 600 * MS), NOW, MONO)
    assert node.state(MONO) == 'ok'
    node.now_ns += 400 * MS
    assert node.state(MONO + 400 * MS) == 'silent'
    assert node.state(MONO + SEC) == 'silent'
    assert node.state(MONO + 2 * SEC) == 'silent'
    assert p0.cctv(cctv(at=node.now_ns, status=STALE), node.now_ns, MONO + 3 * SEC)
    assert node.state(MONO + 3 * SEC) == 'silent'
    node.now_ns -= SEC
    assert node.state(MONO + 4 * SEC) == 'none'

    records = [json.loads(text.removeprefix('gazebo_cctv_health ')) for _, text in events]
    assert [r['health'] for r in records] == ['never', 'ok', 'expired', 'timeout', 'stale', 'never']
    assert records[2] == dict(previous='ok', health='expired', session_id='s1',
                              sim_ns=node.now_ns + SEC,
                              mono_ns=MONO + 400 * MS, capture_ns=NOW - 600 * MS,
                              receipt_mono_ns=MONO, capture_age_ms=1000.0,
                              since_receipt_ms=400.0, source_status='CAMERA_OK')
    assert records[3]['since_receipt_ms'] == 2000.
    assert records[4]['source_status'] == 'STALE'
    assert records[5]['capture_ns'] is None and records[5]['receipt_mono_ns'] is None

    node.gazebo_pi = False
    assert p0.cctv(cctv(at=node.now_ns), node.now_ns, MONO + 5 * SEC)
    assert node.state(MONO + 5 * SEC) == 'ok'
    assert len(events) == len(records)
    node.gazebo_pi = True
    node.log = lambda *_: 1 / 0
    assert node.state(MONO + 5 * SEC) == 'ok'


def test_gazebo_dispatch_sample_is_read_only():
    import json

    pytest.importorskip('project_robot_interfaces.msg')
    from robot_mission.mission_bridge import MissionBridge
    from robot_mission.mission_node import MissionNode

    events = []
    bridge = MissionBridge(':memory:', publish=pytest.fail, log=lambda *_: None,
                           command_ready=lambda: True, env='gazebo',
                           robot_inputs=lambda _: dict(battery=None, sensors_ok=True,
                                                        robot_xy=(0., 0.)))
    node = NS(bridge=bridge, _gazebo_diag_ns=None,
              log=lambda level, line: events.append(line))
    try:
        bridge.frame = cctv(person(1), person(2, confirmed=UNKNOWN))
        data = bridge.mission_state(NOW, MONO)
        before = bridge.controller.db.total_changes
        for delta in (0, MS, SEC):
            MissionNode._gazebo_dispatch_diag(node, NOW + delta, MONO + delta, data)
        bridge.frame = cctv(person(1), person(2))
        MissionNode._gazebo_dispatch_diag(node, NOW, MONO + 2 * SEC, data)
        assert len(events) == 3
        first, _, last = [json.loads(s.removeprefix('gazebo_dispatch_diag ')) for s in events]
        assert first['candidates'] == 2 and first['confirmed'] == 1
        assert 'battery_unknown' in first['manual_checks']
        assert first['battery'] is None and first['sensors_ok']
        assert first['loaded'] == bridge.config.loaded
        assert last['manual_checks'] == ['ambiguous_target']
        assert bridge.controller.db.total_changes == before
    finally:
        bridge.controller.db.close()


def test_gazebo_intake_records_exclusions_without_changing_delivery(p0):
    import json

    pytest.importorskip('project_robot_interfaces.msg')
    from robot_mission.mission_node import MissionNode

    delivered, logs = [], []
    node = NS(p0=None, dual=p0, now=lambda: NOW, gazebo_pi=True,
              on_frame=delivered.append, log=lambda level, text: logs.append(text))
    msg = cctv(person(1, position_valid=False), person(2, confirmed=UNKNOWN))
    MissionNode._fixed_frame(node, msg)
    MissionNode._fixed_frame(node, msg)
    first, duplicate = [json.loads(s.removeprefix('gazebo_intake ')) for s in logs]
    assert first['intake'] == [intake.INVALID_POSITION, intake.VALID]
    assert first['tracks'][1]['confirmed'] == UNKNOWN
    assert first['accepted'] and not duplicate['accepted']
    assert delivered == [msg]
    node.gazebo_pi = False
    MissionNode._fixed_frame(node, msg)
    assert len(logs) == 2
