"""ground_projection 단위시험: Gazebo 라즈봇 카메라 배치로 지면 위치 왕복 확인."""

import math

import numpy as np
import pytest
from robot_perception import ground_projection as gp

# Gazebo 값 (5.3절, make_raspbot.py): 640×480, fx=fy=554.38, 높이 0.1016 m, 위로 20°
CAM = gp.CameraModel(640, 480, 554.38, 554.38, 320.0, 240.0)
CAM_X, CAM_Z, CAM_PITCH = 0.1151, 0.1016, -math.radians(20)


def rpy(roll=0.0, pitch=0.0, yaw=0.0, xyz=(0.0, 0.0, 0.0)):
    """회전 순서는 static_transform_publisher와 같음: R = Rz(yaw)·Ry(pitch)·Rx(roll)."""
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
    ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
    rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
    m = np.eye(4)
    m[:3, :3] = rz @ ry @ rx
    m[:3, 3] = xyz
    return m


def camera_pose(x=0.0, y=0.0, yaw=0.0, pitch=CAM_PITCH):
    """카메라 자세: map ← camera_optical_frame (sim.launch.py TF 사슬과 같음)."""
    base = rpy(yaw=yaw, xyz=(x, y, 0.0))
    link = rpy(pitch=pitch, xyz=(CAM_X, 0.0, CAM_Z))
    optical = rpy(roll=-math.pi / 2, yaw=-math.pi / 2)
    return base @ link @ optical


def to_pixel(pose, point):
    """지면 점 (map) → 픽셀 (u, v)."""
    p = np.linalg.inv(pose) @ np.array([point[0], point[1], 0.0, 1.0])
    return (CAM.fx * p[0] / p[2] + CAM.cx, CAM.fy * p[1] / p[2] + CAM.cy)


def box_at(pose, point, half_w=20.0, height=200.0):
    u, v = to_pixel(pose, point)
    return (u - half_w, v - height, u + half_w, v)


CFG = gp.PositionConfig()


@pytest.mark.parametrize('robot', [(0.0, 0.0, 0.0), (1.0, -3.2, 1.571),
                                   (-2.0, 1.0, -2.5)])
@pytest.mark.parametrize('dist,bearing', [(2.0, 0.0), (3.0, 0.3),
                                          (4.0, -0.3), (4.8, 0.1)])
def test_round_trip(robot, dist, bearing):
    pose = camera_pose(*robot)
    cam_xy = pose[:2, 3]
    yaw = robot[2] + bearing
    target = (cam_xy[0] + dist * math.cos(yaw),
              cam_xy[1] + dist * math.sin(yaw))
    r = gp.estimate(box_at(pose, target), CAM, pose, CFG, (640, 480))
    assert r.valid, r
    assert r.x == pytest.approx(target[0], abs=1e-6)
    assert r.y == pytest.approx(target[1], abs=1e-6)
    assert r.distance == pytest.approx(dist, abs=1e-6)
    assert 0 < r.expected_error <= CFG.allowed_error(dist)


def test_expected_error_matches_design_note():
    # C-1 #9: 발밑 3 px 오차가 3 m에서 약 0.5 m
    pose = camera_pose()
    cfg = gp.PositionConfig(pixel_error_px=3.0)
    r = gp.estimate(box_at(pose, (3.0 + CAM_X, 0.0)), CAM, pose, cfg)
    assert 0.4 < r.expected_error < 0.7


def test_out_of_range():
    pose = camera_pose()
    r = gp.estimate(box_at(pose, (6.0, 0.0)), CAM, pose, CFG)
    assert not r.valid and r.reason == gp.OUT_OF_RANGE
    assert r.distance == pytest.approx(6.0 - CAM_X, abs=1e-6)


def test_uncertain_when_pixel_error_large():
    pose = camera_pose()
    cfg = gp.PositionConfig(pixel_error_px=6.0)
    r = gp.estimate(box_at(pose, (4.5, 0.0)), CAM, pose, cfg)
    assert not r.valid and r.reason == gp.UNCERTAIN
    assert r.expected_error > 1.0


def test_feet_out_of_view():
    pose = camera_pose()
    r = gp.estimate((300, 100, 340, 479), CAM, pose, CFG)
    assert not r.valid and r.reason == gp.FEET_OUT_OF_VIEW


def test_side_cut_box_is_invalid_only_when_enabled():
    pose = camera_pose()
    box = (551, 100, 640, 420)  # 오른쪽이 화면 끝에 닿음 (C 12-22 위치 튐 사례)
    assert gp.estimate(box, CAM, pose, CFG).reason != gp.SIDE_OUT_OF_VIEW
    cfg = gp.PositionConfig(**{**vars(CFG), 'side_margin_px': 2.0})
    r = gp.estimate(box, CAM, pose, cfg)
    assert not r.valid and r.reason == gp.SIDE_OUT_OF_VIEW
    r = gp.estimate((0, 100, 80, 420), CAM, pose, cfg)
    assert r.reason == gp.SIDE_OUT_OF_VIEW
    inside = gp.estimate((300, 100, 340, 420), CAM, pose, cfg)
    assert inside.reason != gp.SIDE_OUT_OF_VIEW


def test_above_horizon():
    pose = camera_pose()
    # 위로 20°라 지평선은 화면 가운데보다 아래(v≈442). 그 위의 발밑은 바닥과 안 만남
    r = gp.estimate((300, 100, 340, 300), CAM, pose, CFG)
    assert not r.valid and r.reason == gp.NO_GROUND_HIT


def test_missing_inputs():
    pose = camera_pose()
    box = box_at(pose, (3.0, 0.0))
    assert gp.estimate(box, None, pose, CFG).reason == gp.NO_CALIBRATION
    assert gp.estimate(box, CAM, pose, CFG, (320, 240)).reason == \
        gp.NO_CALIBRATION
    assert gp.estimate(box, CAM, None, CFG).reason == gp.NO_TF
    assert gp.estimate(None, CAM, pose, CFG).reason == gp.NOT_TRACKED


def test_distortion_is_used():
    pose = camera_pose()
    box = box_at(pose, (3.0, 0.5))
    plain = gp.estimate(box, CAM, pose, CFG)
    bent = gp.CameraModel(640, 480, 554.38, 554.38, 320.0, 240.0,
                          (-0.3, 0.1, 0.0, 0.0, 0.0))
    r = gp.estimate(box, bent, pose, CFG)
    assert abs(r.x - plain.x) + abs(r.y - plain.y) > 0.01


def test_transform_matrix_matches_rpy():
    q = (0.0, math.sin(-0.1745), 0.0, math.cos(-0.1745))   # pitch -20°
    m = gp.transform_matrix((1.0, 2.0, 3.0), q)
    expect = rpy(pitch=-0.349, xyz=(1.0, 2.0, 3.0))
    assert np.allclose(m, expect, atol=1e-6)


def test_config_validation():
    with pytest.raises(ValueError):
        gp.PositionConfig(limit_distances_m=[3.0], limit_errors_m=[0.5, 1.0])
    with pytest.raises(ValueError):
        gp.PositionConfig(limit_distances_m=[5.0, 3.0])
    cfg = gp.PositionConfig()
    assert cfg.allowed_error(2.0) == 0.5
    assert cfg.allowed_error(4.0) == 1.0
    assert cfg.allowed_error(5.1) is None
