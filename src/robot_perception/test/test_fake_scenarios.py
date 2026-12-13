"""가짜 시나리오가 B→C 관측 규칙을 지키는지 확인 (ROS 불필요)."""

from robot_perception import fake_scenarios as fs

DT = 0.2
VALIDITY = 1.0


def frames(fn=fs.demo_frame, period=fs.DEMO_PERIOD * 2):
    n = int(period / DT)
    return [fn(i * DT, DT, VALIDITY) for i in range(n)]


def test_non_ok_source_has_no_observations():
    for f in frames():
        if f.source_status != fs.SOURCE_CAMERA_OK:
            assert f.observations == []


def test_invalid_position_never_tracked():
    for f in frames():
        for o in f.observations:
            if o.track_state == fs.TRACKED:
                assert o.position_valid
                assert o.valid_until > f.stamp
            else:
                assert not o.position_valid
                assert o.valid_until <= f.stamp


def test_lost_track_does_not_repeat_ppe():
    for f in frames():
        for o in f.observations:
            if o.track_state != fs.TRACKED:
                for p in (o.helmet, o.vest, o.gloves):
                    assert p.state == fs.UNKNOWN


def test_unknown_has_reason_and_zero_confidence():
    for f in frames():
        for o in f.observations:
            for p in (o.helmet, o.vest, o.gloves):
                if p.state == fs.UNKNOWN:
                    assert p.reason
                    assert p.confidence == 0.0


def test_demo_covers_all_cases():
    seen_status, seen_track, seen_zone, ids = set(), set(), set(), set()
    empty_ok = False
    for f in frames():
        seen_status.add(f.source_status)
        if f.source_status == fs.SOURCE_CAMERA_OK and not f.observations:
            empty_ok = True
        for o in f.observations:
            seen_track.add(o.track_state)
            seen_zone.add(o.zone_event)
            ids.add(o.track_id)
    assert seen_status == {fs.SOURCE_CAMERA_OK, fs.SOURCE_STALE,
                           fs.SOURCE_DISCONNECTED}
    assert seen_track == {fs.TRACKED, fs.TEMPORARILY_LOST, fs.EXPIRED}
    assert {fs.ZONE_ENTERED, fs.ZONE_INSIDE, fs.ZONE_EXITED} <= seen_zone
    assert {1, 2, 3, 4} <= ids
    assert empty_ok


def test_zone_entered_and_exited_once_per_cycle():
    evs = [o.zone_event for f in frames(period=fs.DEMO_PERIOD)
           for o in f.observations if o.track_id == 4]
    assert evs.count(fs.ZONE_ENTERED) == 1
    assert evs.count(fs.ZONE_EXITED) == 1


def test_session_changes_after_reconnect():
    by_time = {round(f.stamp, 1): f.session_index for f in frames()}
    assert by_time[30.0] != by_time[50.0]
    assert by_time[50.0] != by_time[70.0]


def test_moving_target_moves():
    xs = [o.position for f in frames(period=18.0)
          for o in f.observations if o.track_id == 2]
    assert xs[0] != xs[-1]


def test_vest_gloves_always_out_of_scope():
    """1차 범위는 안전모만: 조끼·장갑은 항상 UNKNOWN(not_in_scope) (C-1 #16)."""
    for fn in (fs.demo_frame, fs.static_frame):
        for f in frames(fn):
            for o in f.observations:
                for p in (o.vest, o.gloves):
                    assert p.state == fs.UNKNOWN
                    assert p.reason == 'not_in_scope'
                    assert p.confidence == 0.0
