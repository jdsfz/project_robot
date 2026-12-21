"""
telemetry_overlay.Overlay 시험 (ROS 불필요, cv2·numpy 사용).

실행 (저장소 루트):
    PYTHONPATH=src/robot_mission python3 -m pytest \
        src/robot_mission/test/test_telemetry_overlay.py -q
"""

import array
import copy
import threading
from types import SimpleNamespace as NS

import cv2

import numpy as np

import pytest

from robot_mission import telemetry_overlay as to

W, H = 160, 120
SEC = to.NS_PER_SEC


def t(ns):
    return NS(sec=ns // SEC, nanosec=ns % SEC)


def obs(track_id=7, state=to.PPE_WORN, conf=0.9, box=(20, 30, 40, 50),
        track_state=to.TRACK_TRACKED, valid_until=0, now_state=None):
    x, y, w, h = box
    now_state = state if now_state is None else now_state
    return NS(track_id=track_id, track_state=track_state,
              helmet=NS(state=now_state, confirmed_state=state, confidence=conf, reason=''),
              bbox=NS(x_offset=x, y_offset=y, width=w, height=h, do_rectify=False),
              valid_until=t(valid_until))


def frame(observations, stamp=10 * SEC, status=to.SOURCE_CAMERA_OK,
          camera_id='raspbot_cam_0', session='cam-abc-s0'):
    return NS(header=NS(stamp=t(stamp), frame_id='map'), camera_id=camera_id,
              session_id=session, source_status=status, observations=list(observations))


def image(stamp=10 * SEC, enc='rgb8', w=W, h=H, pad=0, fill=(0, 0, 0)):
    ch = 1 if enc == 'mono8' else 3
    step = w * ch + pad
    rows = np.full((h, step), 0xAB, dtype=np.uint8)      # 줄 끝 여백은 쓰레기 값
    px = np.zeros((h, w, ch), dtype=np.uint8)
    px[:, :] = fill[:ch]
    rows[:, :w * ch] = px.reshape(h, w * ch)
    return NS(header=NS(stamp=t(stamp), frame_id='camera_optical_frame'), height=h, width=w,
              encoding=enc, is_bigendian=0, step=step, data=array.array('B', rows.tobytes()))


def decode(jpeg):
    img = cv2.imdecode(np.frombuffer(jpeg, np.uint8), cv2.IMREAD_COLOR)
    assert img is not None
    return img


def near(px, bgr, tol=60):
    return all(abs(int(a) - b) <= tol for a, b in zip(px, bgr))


@pytest.fixture
def ov():
    return to.Overlay(jpeg_quality=95)


def canvas():
    return np.zeros((H, W, 3), np.uint8)


def test_render_returns_jpeg_with_box(ov):
    assert ov.observe(frame([obs()]))
    jpeg, n = ov.render(image())
    img = decode(jpeg)
    assert n == 1 and img.shape == (H, W, 3)
    assert img[55, 19:22].max() > 60                          # 왼쪽 테두리(JPEG라 색은 번짐)
    assert near(img[100, 100], (0, 0, 0))                     # 상자 밖은 그대로


@pytest.mark.parametrize('state', [to.PPE_WORN, to.PPE_NOT_WORN, to.PPE_UNKNOWN, 9])
def test_color_by_state(ov, state):
    ov.observe(frame([obs(state=state)]))
    img = canvas()
    assert ov.annotate(img, 10 * SEC) == 1
    want = to.PPE_COLORS.get(state, to.PPE_COLORS[to.PPE_UNKNOWN])
    assert tuple(img[55, 20]) == want                          # 왼쪽 테두리
    assert tuple(img[55, 40]) == (0, 0, 0)                     # 상자 안은 칠하지 않음


@pytest.mark.parametrize('now_state,confirmed,conf,shown', [
    (to.PPE_WORN, to.PPE_WORN, 0.87, 0.87),
    (to.PPE_NOT_WORN, to.PPE_NOT_WORN, 1.0, 1.0),
    (to.PPE_NOT_WORN, to.PPE_NOT_WORN, 0.0, 0.0),
    (to.PPE_UNKNOWN, to.PPE_UNKNOWN, 0.5, None),              # 확정이 UNKNOWN
    (to.PPE_UNKNOWN, to.PPE_WORN, 0.4, None),                 # 이번 프레임과 확정이 다름
    (to.PPE_NOT_WORN, to.PPE_WORN, 0.9, None),
    (to.PPE_WORN, to.PPE_WORN, float('nan'), None),
    (to.PPE_WORN, to.PPE_WORN, float('inf'), None),
    (to.PPE_WORN, to.PPE_WORN, 1.5, None),
    (to.PPE_WORN, to.PPE_WORN, -0.1, None),
])
def test_confidence_shown_only_when_consistent(now_state, confirmed, conf, shown):
    box = to._box(obs(state=confirmed, now_state=now_state, conf=conf))
    assert box is not None and box[2] == shown


def test_confidence_omitted_makes_shorter_label(ov):
    def label_width(o):
        ov.observe(frame([o]))
        img = canvas()
        ov.annotate(img, 10 * SEC)
        row = img[30 - 8]                                      # 상자 위 라벨 띠
        return int((row.max(axis=1) > 0).sum())
    assert label_width(obs(conf=0.9)) > label_width(obs(conf=0.9, now_state=to.PPE_UNKNOWN))


@pytest.mark.parametrize('enc,fill,want', [
    ('rgb8', (255, 0, 0), (0, 0, 255)),     # 빨강 rgb → BGR (0,0,255)
    ('bgr8', (255, 0, 0), (255, 0, 0)),     # 파랑 bgr 그대로
    ('mono8', (200,), (200, 200, 200)),
])
@pytest.mark.parametrize('pad', [0, 13])
def test_encodings_and_padded_step(ov, enc, fill, want, pad):
    img = decode(ov.render(image(enc=enc, fill=fill, pad=pad))[0])
    assert near(img[H // 2, W // 2], want, tol=20)
    assert near(img[H // 2, W - 1], want, tol=20)    # 여백(0xAB)이 영상에 섞이지 않음


def test_list_data_accepted(ov):
    im = image()
    im.data = list(im.data)
    assert ov.render(im)[1] == 0


@pytest.mark.parametrize('change', [
    {'encoding': 'yuv422'}, {'step': W * 3 - 1}, {'height': 0}, {'data': array.array('B', b'x')},
])
def test_bad_image_raises(ov, change):
    im = image()
    for k, v in change.items():
        setattr(im, k, v)
    with pytest.raises(ValueError):
        ov.render(im)


@pytest.mark.parametrize('status', [0, 2, 3, 4])
def test_source_not_ok_clears(ov, status):
    ov.observe(frame([obs()]))
    assert not ov.observe(frame([obs()], status=status))
    assert ov.render(image())[1] == 0


def test_camera_mismatch_ignored_keeps_previous(ov):
    ov.observe(frame([obs()]))
    assert not ov.observe(frame([obs(), obs(track_id=8, box=(80, 10, 20, 20))], camera_id='x'))
    assert ov.render(image())[1] == 1


def test_session_change_replaces(ov):
    ov.observe(frame([obs(), obs(track_id=8, box=(80, 10, 20, 20))], session='a'))
    ov.observe(frame([obs(track_id=9)], session='b'))
    assert ov.render(image())[1] == 1


def test_empty_camera_ok_frame_clears_boxes(ov):
    ov.observe(frame([obs()]))
    ov.observe(frame([]))
    assert ov.render(image())[1] == 0


def test_ttl(ov):
    ov.observe(frame([obs()], stamp=10 * SEC))
    assert ov.render(image(stamp=10 * SEC + to.DEFAULT_TTL_NS))[1] == 1
    assert ov.render(image(stamp=10 * SEC + to.DEFAULT_TTL_NS + 1))[1] == 0


def test_obs_newer_than_image_not_drawn_but_kept(ov):
    ov.observe(frame([obs()], stamp=10 * SEC + 1))
    assert ov.render(image(stamp=10 * SEC))[1] == 0
    ov.observe(frame([obs()], stamp=10 * SEC + to.DEFAULT_FUTURE_NS))
    assert ov.render(image(stamp=10 * SEC))[1] == 0
    assert ov.render(image(stamp=10 * SEC + to.DEFAULT_FUTURE_NS))[1] == 1   # 버리지 않았음
    assert ov.dropped['newer_than_image'] == 2


def test_sim_clock_reset_drops_old(ov):
    ov.observe(frame([obs()], stamp=500 * SEC))
    assert ov.render(image(stamp=2 * SEC))[1] == 0          # 시계가 되돌아감
    assert ov.render(image(stamp=500 * SEC))[1] == 0        # 옛 관측은 버려졌음
    assert ov.dropped['clock_reset'] == 1
    ov.observe(frame([obs()], stamp=2 * SEC))
    assert ov.render(image(stamp=2 * SEC))[1] == 1


def test_image_without_valid_stamp_draws_nothing(ov):
    ov.observe(frame([obs()]))
    im = image()
    im.header.stamp = NS(sec=-1, nanosec=0)
    assert ov.render(im)[1] == 0


def test_bad_and_untracked_obs_skipped(ov):
    bad = obs(track_id=3)
    del bad.helmet
    ov.observe(frame([
        obs(track_id=1),
        obs(track_id=2, track_state=to.TRACK_TEMPORARILY_LOST),
        obs(track_id=4, track_state=to.TRACK_EXPIRED),
        obs(track_id=5, box=(10, 10, 0, 10)),
        bad,
        obs(track_id=6, conf=float('nan'), box=(90, 10, 20, 20)),
    ]))
    assert ov.render(image())[1] == 2
    assert ov.dropped['bad_or_untracked_obs'] == 4


def test_bad_frame_rejected(ov):
    f = frame([obs()])
    f.header.stamp = NS(sec=1, nanosec=SEC)
    assert not ov.observe(f)
    assert ov.dropped['bad_frame'] == 1


def test_bbox_clipped_and_outside(ov):
    ov.observe(frame([obs(track_id=1, box=(W - 10, H - 10, 100, 100)),
                      obs(track_id=2, box=(W + 5, 5, 10, 10))]))
    jpeg, n = ov.render(image())
    assert n == 1
    assert decode(jpeg).shape == (H, W, 3)


def test_label_near_top_and_right_edges(ov):
    ov.observe(frame([obs(box=(W - 5, 0, 5, 5))]))
    assert ov.render(image())[1] == 1


def test_valid_until_expired_obs_skipped(ov):
    ov.observe(frame([obs(track_id=1, valid_until=10 * SEC - 1),
                      obs(track_id=2, valid_until=11 * SEC, box=(90, 10, 20, 20))]))
    assert ov.render(image(stamp=10 * SEC))[1] == 1


def test_max_boxes_bound():
    ov = to.Overlay(max_boxes=3)
    ov.observe(frame([obs(track_id=i, box=(i, i, 10, 10)) for i in range(50)]))
    assert ov.render(image())[1] == 3


def test_inputs_not_mutated(ov):
    f, im = frame([obs(), obs(track_id=2, box=(W - 10, 0, 50, 50))]), image(pad=5)
    f0, im0 = copy.deepcopy(f), copy.deepcopy(im)
    ov.observe(f)
    ov.render(im)
    assert f == f0
    assert im.data == im0.data and im.step == im0.step


def test_no_reference_to_message_kept(ov):
    f = frame([obs()])
    ov.observe(f)
    f.observations[0].bbox.width = 0          # 보관 뒤 원본을 바꿔도 결과는 같다
    f.observations.clear()
    assert ov.render(image())[1] == 1


def test_concurrent_observe_render(ov):
    errors = []

    def feed():
        try:
            for i in range(200):
                ov.observe(frame([obs(track_id=i)], session=f's{i % 3}'))
        except Exception as e:     # noqa: B902
            errors.append(e)

    def draw():
        try:
            for _ in range(100):
                ov.render(image())
        except Exception as e:     # noqa: B902
            errors.append(e)

    th = [threading.Thread(target=feed), threading.Thread(target=draw)]
    for x in th:
        x.start()
    for x in th:
        x.join(10)
    assert not errors and not any(x.is_alive() for x in th)


# 라벨 자리: 머리(헬멧) 영역을 덮지 않는다 -------------------------------------------
LONG_LABEL = '#123 NOT_WORN 0.87'


def head_interior_clean(img, box, thick):
    """그린 뒤 bbox 머리 영역의 테두리 안쪽이 원래(검정) 그대로인지."""
    x0, y0, x1, y1 = box
    hx0, hy0, hx1, hy1 = to.head_rect(box, thick)
    inner = img[hy0 + thick:hy1 + 1, hx0 + thick:hx1 - thick + 1]
    return inner.size > 0 and int(inner.max()) == 0


@pytest.mark.parametrize('bbox', [(313, 13, 131, 460), (377, 169, 83, 290)])
@pytest.mark.parametrize('state', [to.PPE_WORN, to.PPE_NOT_WORN, to.PPE_UNKNOWN])
def test_real_boxes_label_never_covers_head(bbox, state):
    w, h = 640, 480
    ov = to.Overlay()
    ov.observe(frame([obs(track_id=123, state=state, conf=0.87, box=bbox)]))
    img = np.zeros((h, w, 3), np.uint8)
    assert ov.annotate(img, 10 * SEC) == 1
    x, y, bw, bh = bbox
    box = (x, y, min(x + bw, w) - 1, min(y + bh, h) - 1)
    _scale, thick = to.draw_scale(w)
    assert head_interior_clean(img, box, thick)
    # 같은 계산으로 자리 자체도 머리와 겹치지 않음
    scale, thick = to.draw_scale(w)
    r = to.place_label(box, to.label_size(LONG_LABEL, scale), (w, h), thick)
    assert not to._overlaps(r, to.head_rect(box, thick))
    assert 0 <= r[0] <= r[2] < w and 0 <= r[1] <= r[3] < h


def test_label_size_includes_baseline_and_padding():
    (tw, th), base = cv2.getTextSize(LONG_LABEL, cv2.FONT_HERSHEY_SIMPLEX, 0.8, 1)
    assert to.label_size(LONG_LABEL, 0.8) == (tw + 2 * to.LABEL_PAD,
                                              th + base + 2 * to.LABEL_PAD)


def _place(box, size=(100, 20), img=(640, 480), thick=2):
    return to.place_label(box, size, img, thick)


def test_place_above_with_gap_when_room():
    r = _place((300, 200, 400, 460))
    assert r[3] < 200 - 2 and r[1] >= 0 and r[0] == 300   # 테두리·간격 위


def test_place_left_when_top_tight():
    r = _place((313, 13, 443, 472))
    assert r[2] < 313 and r[1] == 13


def test_place_right_when_top_and_left_tight():
    r = _place((20, 5, 200, 470))
    assert r[0] > 200 and r[2] < 640


def test_place_below_when_sides_tight():
    r = _place((0, 5, 639, 300))
    assert r[1] > 300


def test_place_inside_bottom_below_head():
    box = (0, 5, 639, 479)
    r = _place(box)
    head = to.head_rect(box, 2)
    assert r[1] > head[3] and r[3] <= 479


def test_place_falls_back_inside_image_when_box_tiny_frame():
    r = _place((0, 0, 39, 19), size=(100, 20), img=(40, 20))
    assert r[1] >= 0 and r[3] <= 19 and r[0] == 0
