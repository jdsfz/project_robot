import json

from gazebo_timing import analyze


def test_legacy_warning_is_not_expiry():
    report = analyze([
        '[map_io]: Read map classroom.pgm',
        'failed to send response to /map_server/change_state (timeout)',
        '[2.0] [mission_node]: onboard decision action=hold reason=CCTV 영상 상실 뒤 회복 확인 중',
        '[2.51] [mission_node]: onboard decision action=hold reason=CCTV 영상이 오지 않음',
        'obs_rx_diag final {"summary":{"frames":57}}'])
    assert report['map_read_seen'] and report['map_response_timeout_seen']
    assert not report['nav2_active_seen']
    assert report['max_recovery_to_loss_ms'] == 510.
    assert report['obs_final']['frames'] == 57
    assert report['health_transitions'] == {}
    assert report['joined_transitions'] == []


def test_pair_by_camera_session_and_stamp_independent_of_log_order():
    b = ('frame_timing camera_id=cctv_0 session_id=one stamp_ns=1000000000 '
         'infer_start_mono=300.0 infer_end_mono=300.57 pub_mono=300.6')
    c = 'gazebo_cctv_health ' + json.dumps(dict(
        health='expired', capture_ns=1000000000, receipt_mono_ns=300610000000,
        capture_age_ms=1020., since_receipt_ms=340., session_id='one'))
    report = analyze([c, b, b.replace('one', 'two'), b.replace('cctv_0', 'raspbot_cam_0'),
                      b.replace('300.6', '-'), 'gazebo_cctv_health {'])
    assert report['malformed_records'] == 1
    assert report['published_timing_records'] == 2
    assert report['health_transitions'] == {'expired': 1}
    assert report['joined_transitions'] == [dict(
        health='expired', stamp_ns=1000000000, capture_age_sim_ms=1020.,
        since_receipt_ms=340., inference_ms=570., pub_to_receipt_ms=10.)]
    assert not analyze([c, b, b])['joined_transitions']


def test_observed_windows_do_not_mix_tracks_sessions_or_repeat_stamps():
    def sample(session, track, stamp):
        return 'gazebo_intake ' + json.dumps(dict(
            session_id=session, capture_ns=stamp, intake=['valid'], tracks=[dict(track=track)]))
    result = analyze([sample('a', 1, t) for t in (3_000_000_000, 1_000_000_000,
                                                  2_000_000_000, 2_000_000_000)]
                     + [sample('a', 2, 1), sample('b', 1, 1)])
    assert [row['peak_2s'] for row in result['observed_track_windows']] == [2, 1, 1]
