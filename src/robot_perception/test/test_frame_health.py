"""frame_health 상태 전이 시험 (ROS 불필요)."""

import pytest

from robot_perception.frame_health import (
    FrameCheck, FrameHealth, HealthConfig,
    SOURCE_CAMERA_OK, SOURCE_DISCONNECTED, SOURCE_INVALID, SOURCE_STALE,
    SOURCE_UNKNOWN)

DT = 1 / 15          # Gazebo 15 Hz


def cfg(**kw):
    base = {
        'max_latency_sec': 0.5, 'disconnect_after_sec': 2.0,
        'min_rate_hz': 5.0, 'rate_window_sec': 2.0, 'recover_frames': 3,
        'max_future_sec': 0.2, 'expected_width': 640, 'expected_height': 480,
        'allowed_encodings': ('rgb8', 'bgr8'),
    }
    base.update(kw)
    return HealthConfig(**base)


class Feed:
    """시각을 직접 움직이며 프레임을 넣는 도우미."""

    def __init__(self, config=None, start=100.0):
        self.t = start
        self.h = FrameHealth(config or cfg(), start)

    def frames(self, seconds, latency=0.02, dt=DT, **kw):
        """Seconds 동안 dt 간격으로 프레임을 넣고 마지막 판정을 돌려준다."""
        end = self.t + seconds
        st = None
        while self.t < end - 1e-9:
            self.t += dt
            self.h.on_frame(self.frame(latency, **kw), self.t)
            st = self.h.evaluate(self.t)
        return st

    def frame(self, latency=0.02, width=640, height=480, encoding='rgb8',
              empty=False, stamp=None):
        return FrameCheck(
            stamp=self.t - latency if stamp is None else stamp,
            received=self.t, width=width, height=height,
            encoding=encoding, empty=empty)

    def idle(self, seconds, step=0.2):
        end = self.t + seconds
        st = None
        while self.t < end - 1e-9:
            self.t += step
            st = self.h.evaluate(self.t)
        return st


def test_unknown_before_first_frame_then_ok_with_first_session():
    f = Feed()
    assert f.idle(1.0).status == SOURCE_UNKNOWN
    st = f.frames(0.5)
    assert st.status == SOURCE_CAMERA_OK
    assert st.session_index == 1


def test_no_frame_at_start_becomes_disconnected():
    f = Feed()
    st = f.idle(2.4)
    assert st.status == SOURCE_DISCONNECTED
    assert st.session_index == 0


def test_disconnect_then_recover_gives_new_session():
    f = Feed()
    st = f.frames(3.0)
    assert (st.status, st.session_index) == (SOURCE_CAMERA_OK, 1)

    # 끊김: 2초까지는 STALE(지연·주기 저하), 그 뒤 DISCONNECTED
    st = f.idle(1.0)
    assert st.status == SOURCE_STALE
    st = f.idle(1.4)
    assert st.status == SOURCE_DISCONNECTED

    # 복구: 정상 프레임 3장 연속 전에는 DISCONNECTED 유지
    f.frames(DT * 2)
    assert f.h.status == SOURCE_DISCONNECTED
    st = f.frames(DT)
    assert st.status == SOURCE_CAMERA_OK
    assert st.new_session and st.session_index == 2


def test_old_frames_are_stale_and_recover_keeps_session():
    f = Feed()
    f.frames(3.0)
    st = f.frames(1.0, latency=0.8)
    assert st.status == SOURCE_STALE
    assert 'latency' in st.reason
    st = f.frames(1.0)
    assert st.status == SOURCE_CAMERA_OK
    assert st.session_index == 1 and not st.new_session


def test_low_frame_rate_is_stale():
    f = Feed()
    f.frames(3.0)
    st = f.frames(3.0, dt=0.5)       # 2 Hz < min_rate_hz 5
    assert st.status == SOURCE_STALE
    assert 'rate' in st.reason


def test_rate_check_waits_for_full_window_after_start():
    f = Feed()
    st = f.frames(DT)                # 첫 프레임 한 장으로는 주기 판단 안 함
    assert st.status == SOURCE_CAMERA_OK


@pytest.mark.parametrize('kw, word', [
    ({'width': 320, 'height': 240}, 'width'),
    ({'encoding': '16UC1'}, 'encoding'),
    ({'empty': True}, 'empty'),
    ({'stamp': 0.0}, 'no_stamp'),
])
def test_bad_frames_are_invalid_and_recover_gives_new_session(kw, word):
    f = Feed()
    f.frames(1.0)
    st = f.frames(0.5, **kw)
    assert st.status == SOURCE_INVALID
    assert word in st.reason
    st = f.frames(0.5)
    assert st.status == SOURCE_CAMERA_OK
    assert st.session_index == 2


def test_future_stamp_is_invalid():
    f = Feed()
    st = f.frames(0.5, latency=-0.5)
    assert st.status == SOURCE_INVALID
    assert 'future' in st.reason


def test_small_future_offset_is_allowed():
    f = Feed()
    assert f.frames(0.5, latency=-0.1).status == SOURCE_CAMERA_OK


def test_rate_check_can_be_disabled():
    f = Feed(cfg(min_rate_hz=0.0))
    f.frames(1.0)
    st = f.frames(1.8, dt=0.6, latency=0.0)
    assert st.status == SOURCE_CAMERA_OK


def test_changed_flag_only_on_transition():
    f = Feed()
    f.frames(1.0)
    assert not f.h.evaluate(f.t).changed


@pytest.mark.parametrize('kw', [
    {'max_latency_sec': 0},
    {'disconnect_after_sec': 0.3},      # max_latency보다 짧음
    {'recover_frames': 0},
])
def test_bad_config_rejected(kw):
    with pytest.raises(ValueError):
        cfg(**kw)


def test_stale_without_new_frames_does_not_recover_by_itself():
    """시계가 뒤로 튀어 지연이 줄어도 새 프레임 없이는 회복하지 않음."""
    f = Feed()
    f.frames(1.0)
    assert f.idle(0.8).status == SOURCE_STALE
    assert f.h.evaluate(f.t, stamp_now=f.t - 0.8).status == SOURCE_STALE
    assert f.frames(DT * 3).status == SOURCE_CAMERA_OK


def test_disconnect_then_stale_then_ok_still_gives_new_session():
    """끊김 뒤 회복 중에 지연(STALE)을 거쳐도 새 세션으로 시작."""
    f = Feed()
    f.frames(1.0)
    f.idle(2.4)
    assert f.h.status == SOURCE_DISCONNECTED
    assert f.frames(0.5, latency=0.8).status == SOURCE_STALE
    st = f.frames(0.5)
    assert st.status == SOURCE_CAMERA_OK
    assert st.session_index == 2


def test_request_new_session_while_ok():
    # 지도·보정 설정이 바뀌면(C-1 #15) 정상 상태에서도 새 세션
    f = Feed()
    st = f.frames(2.0)
    assert st.status == SOURCE_CAMERA_OK
    first = st.session_index
    f.h.request_new_session()
    st = f.frames(0.2)
    assert st.session_index == first + 1
    assert st.status == SOURCE_CAMERA_OK
    # 한 번만 올라간다
    assert f.frames(1.0).session_index == first + 1


def test_request_new_session_while_not_ok_applies_at_recovery():
    f = Feed()
    first = f.frames(2.0).session_index
    f.t += 3.0                               # 프레임이 끊김
    assert f.h.evaluate(f.t).status == SOURCE_DISCONNECTED
    f.h.request_new_session()                # 끊긴 동안 설정이 바뀜
    st = f.frames(1.0)
    assert st.status == SOURCE_CAMERA_OK
    assert st.session_index == first + 1     # 회복 때 한 번만 올라감
    assert f.frames(1.0).session_index == first + 1
