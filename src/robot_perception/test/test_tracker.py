"""tracker 단위시험 (ROS·모델 불필요): 트랙 상태 전이와 연속 관측 확정."""

import pytest
from robot_perception.association import (
    Detection, NOT_WORN, PersonResult, PpeResult, UNKNOWN, WORN)
from robot_perception.tracker import (
    EXPIRED, TEMPORARILY_LOST, TRACK_LOST, TRACKED, Tracker, TrackerConfig)

DT = 0.2                              # 5 Hz


def person(x, y=100, w=60, h=180, state=NOT_WORN, score=0.9):
    reason = '' if state != UNKNOWN else 'occluded'
    conf = score if state != UNKNOWN else 0.0
    return PersonResult(Detection('person', 0.9, (x, y, x + w, y + h)),
                        PpeResult(state, conf, reason))


def run(tracker, frames, t0=0.0):
    """frames: 프레임별 사람 목록. 프레임별 출력 목록을 돌려준다."""
    return [tracker.update(t0 + i * DT, ppl) for i, ppl in enumerate(frames)]


def states(out):
    return [(o.track_id, o.track_state) for o in out]


def test_new_person_needs_min_hits_and_ids_start_at_1():
    tr = Tracker(TrackerConfig(min_hits=2))
    outs = run(tr, [[person(100)], [person(102)], [person(104)]])
    assert outs[0] == []              # 후보: 아직 발행 안 함
    assert states(outs[1]) == [(1, TRACKED)]
    assert states(outs[2]) == [(1, TRACKED)]


def test_single_frame_false_detection_is_dropped_without_using_an_id():
    tr = Tracker(TrackerConfig(min_hits=2))
    outs = run(tr, [[person(100)], [], [person(400)], [person(402)]])
    assert outs[1] == []
    # 버린 후보는 ID를 쓰지 않으므로 다음 사람이 1번
    assert states(outs[3]) == [(1, TRACKED)]


def test_tracked_output_fields():
    tr = Tracker(TrackerConfig(min_hits=1, validity_sec=1.0))
    out = tr.update(10.0, [person(100, state=WORN, score=0.8)])[0]
    assert out.track_state == TRACKED
    assert out.helmet.state == WORN and out.helmet.confidence == 0.8
    assert out.box == (100, 100, 160, 280)
    assert out.last_seen == 10.0
    assert out.valid_until == pytest.approx(11.0)


def test_lost_then_recovered_keeps_id_and_does_not_repeat_old_state():
    tr = Tracker(TrackerConfig(min_hits=1))
    run(tr, [[person(100)]] * 3)                        # 0.0~0.4
    lost = tr.update(0.6, [])[0]
    assert lost.track_state == TEMPORARILY_LOST
    assert lost.helmet.state == UNKNOWN and lost.helmet.reason == TRACK_LOST
    assert lost.box is None
    assert lost.last_seen == pytest.approx(0.4)
    assert lost.valid_until == pytest.approx(0.4)       # 이미 만료
    back = tr.update(0.8, [person(106)])[0]
    assert (back.track_id, back.track_state) == (1, TRACKED)
    assert back.helmet.state == NOT_WORN


def test_lost_expires_after_expire_time_then_removed():
    cfg = TrackerConfig(min_hits=1, expire_after_sec=3.0,
                        expired_report_sec=1.0)
    tr = Tracker(cfg)
    tr.update(0.0, [person(100)])
    assert tr.update(3.0, [])[0].track_state == TEMPORARILY_LOST
    assert tr.update(3.2, [])[0].track_state == EXPIRED   # 3.2 - 0 > 3
    assert tr.update(4.0, [])[0].track_state == EXPIRED
    assert tr.update(4.2, []) == []                       # 1초 알린 뒤 지움


def test_expired_track_is_not_revived_new_person_gets_new_id():
    tr = Tracker(TrackerConfig(min_hits=1, expire_after_sec=1.0))
    tr.update(0.0, [person(100)])
    tr.update(1.2, [])                                    # EXPIRED
    out = tr.update(1.4, [person(100)])
    assert states(out) == [(1, EXPIRED), (2, TRACKED)]


def test_far_jump_is_a_new_track():
    tr = Tracker(TrackerConfig(min_hits=1, iou_match=0.3))
    tr.update(0.0, [person(100)])
    out = tr.update(0.2, [person(400)])
    assert states(out) == [(1, TEMPORARILY_LOST), (2, TRACKED)]


def test_two_people_keep_their_ids():
    tr = Tracker(TrackerConfig(min_hits=1))
    tr.update(0.0, [person(100), person(300)])
    # 순서가 바뀌어 들어와도 박스로 이어 붙인다
    out = tr.update(0.2, [person(305, state=WORN), person(104)])
    by_id = {o.track_id: o for o in out}
    assert by_id[1].box[0] == 104 and by_id[1].helmet.state == NOT_WORN
    assert by_id[2].box[0] == 305 and by_id[2].helmet.state == WORN


def test_confirm_after_window_and_ratio():
    cfg = TrackerConfig(min_hits=1, confirm_window_sec=2.0,
                        confirm_ratio=0.7, confirm_min_samples=6)
    tr = Tracker(cfg)
    outs = run(tr, [[person(100)]] * 12)                  # 0.0~2.2
    confirmed = [o[0].helmet_confirmed for o in outs]
    # 트랙이 생긴 지 2초(10번째 프레임, t=2.0)부터 확정
    assert confirmed[:10] == [UNKNOWN] * 10
    assert confirmed[10:] == [NOT_WORN, NOT_WORN]


def test_mixed_judgements_are_not_confirmed():
    cfg = TrackerConfig(min_hits=1, confirm_ratio=0.7)
    tr = Tracker(cfg)
    seq = [NOT_WORN, UNKNOWN] * 8                         # 미착용 50%
    outs = run(tr, [[person(100, state=s)] for s in seq])
    assert all(o[0].helmet_confirmed == UNKNOWN for o in outs)


def test_unknown_counts_in_denominator():
    cfg = TrackerConfig(min_hits=1, confirm_ratio=0.7)
    tr = Tracker(cfg)
    # 창 2초 = 10프레임 중 미착용 7, 판정 불가 3 → 70% → 확정
    seq = [NOT_WORN] * 7 + [UNKNOWN] * 3 + [NOT_WORN] * 7 + [UNKNOWN] * 3
    out = run(tr, [[person(100, state=s)] for s in seq])[-1][0]
    assert out.helmet_confirmed == NOT_WORN
    # 하나 더 판정 불가면 60% → 확정 풀림
    out = tr.update(len(seq) * DT, [person(100, state=UNKNOWN)])[0]
    assert out.helmet_confirmed == UNKNOWN


def test_confirm_needs_min_samples():
    # 1 Hz처럼 드문 처리에서는 창 안 판정이 모자라 확정하지 않음
    cfg = TrackerConfig(min_hits=1, confirm_min_samples=6)
    tr = Tracker(cfg)
    outs = [tr.update(float(t), [person(100)]) for t in range(6)]
    assert all(o[0].helmet_confirmed == UNKNOWN for o in outs)


def test_confirmation_cleared_while_lost_and_restarts_after_recovery():
    tr = Tracker(TrackerConfig(min_hits=1))
    outs = run(tr, [[person(100)]] * 11)                  # 0.0~2.0
    assert outs[-1][0].helmet_confirmed == NOT_WORN
    lost = tr.update(2.2, [])[0]
    assert lost.helmet_confirmed == UNKNOWN
    # 다시 찾으면 끊기기 전 판정은 버리고 2초를 새로 채운 뒤 확정
    outs = run(tr, [[person(100)]] * 11, t0=2.4)          # 2.4~4.4
    confirmed = [o[0].helmet_confirmed for o in outs]
    assert confirmed[:10] == [UNKNOWN] * 10
    assert confirmed[10] == NOT_WORN


def test_confirmation_follows_state_change():
    tr = Tracker(TrackerConfig(min_hits=1))
    run(tr, [[person(100)]] * 11)                         # 미착용 확정
    outs = run(tr, [[person(100, state=WORN)]] * 11, t0=2.2)
    confirmed = [o[0].helmet_confirmed for o in outs]
    # 창 안 미착용 비율이 떨어지면 풀리고, 착용이 70%를 넘으면 착용으로 확정
    assert confirmed[0] == NOT_WORN
    assert UNKNOWN in confirmed
    assert confirmed[-1] == WORN
    assert confirmed.index(UNKNOWN) < confirmed.index(WORN)


def test_reset_restarts_ids():
    tr = Tracker(TrackerConfig(min_hits=1))
    tr.update(0.0, [person(100)])
    tr.reset()
    assert states(tr.update(0.2, [person(400)])) == [(1, TRACKED)]


def test_old_or_same_stamp_is_ignored():
    tr = Tracker(TrackerConfig(min_hits=1))
    tr.update(1.0, [person(100)])
    assert tr.update(1.0, []) is None
    assert tr.update(0.5, []) is None
    assert tr.update(1.2, [person(100)])[0].track_state == TRACKED


def test_config_validation():
    with pytest.raises(ValueError):
        TrackerConfig(confirm_ratio=0.5)
    with pytest.raises(ValueError):
        TrackerConfig(min_hits=0)


def test_prediction_keeps_fast_mover():
    # 프레임마다 박스 너비의 55% 이동: 첫 두 프레임은 느리게 시작해 속도를 배움
    xs = [100, 120, 144, 172, 204, 236, 268]
    still = Tracker(TrackerConfig(min_hits=1, velocity_gain=0.0, iou_match=0.4))
    moving = Tracker(TrackerConfig(min_hits=1, velocity_gain=1.0, iou_match=0.4))
    frames = [[person(x)] for x in xs]
    assert run(still, frames)[-1][-1].track_id > 1
    assert states(run(moving, frames)[-1]) == [(1, TRACKED)]


def test_crossing_people_keep_their_ids():
    tr = Tracker(TrackerConfig(min_hits=1, velocity_gain=1.0))
    frames = [[person(100 + 20 * i, state=WORN),
               person(300 - 20 * i, y=104, state=NOT_WORN)]
              for i in range(11)]
    last = run(tr, frames)[-1]
    by_id = {o.track_id: o for o in last}
    assert by_id[1].box[0] == 300 and by_id[2].box[0] == 100
    assert by_id[1].helmet.state == WORN


def test_overlap_clears_confirmation_until_window_refills():
    tr = Tracker(TrackerConfig(min_hits=1))
    apart = [person(100), person(400)]
    near = [person(100), person(130)]
    outs = run(tr, [apart] * 12)
    assert [o.helmet_confirmed for o in outs[-1]] == [NOT_WORN, NOT_WORN]
    tr.reset()
    outs = run(tr, [[person(100), person(130)]] * 12)
    # 계속 겹쳐 서 있어도 시간 창을 채우면 확정
    assert [o.helmet_confirmed for o in outs[-1]] == [NOT_WORN, NOT_WORN]
    tr.reset()
    outs = run(tr, [[person(100), person(200)]] * 12
               + [[person(100), person(130)]] + [near] * 2)
    assert all(o.helmet_confirmed == UNKNOWN for o in outs[12])


def test_overlap_ratio_zero_keeps_history():
    tr = Tracker(TrackerConfig(min_hits=1, overlap_ratio=0.0))
    outs = run(tr, [[person(100), person(200)]] * 12
               + [[person(100), person(130)]])
    assert any(o.helmet_confirmed == NOT_WORN for o in outs[-1])
