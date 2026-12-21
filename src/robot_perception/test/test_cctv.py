import math
from pathlib import Path

import numpy as np
from robot_perception import ground_projection as gp
from robot_perception.cctv_pose import optical_rpy
import yaml

CONFIG = Path(__file__).parents[1] / 'config'


def _matrix(xyz, roll, pitch, yaw):
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
    ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
    rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
    m = np.eye(4)
    m[:3, :3] = rz @ ry @ rx
    m[:3, 3] = xyz
    return m


def test_optical_axes():
    yaw, down = 0.74, math.radians(25)
    m = _matrix((0, 0, 0), *optical_rpy(yaw, down))
    forward = [math.cos(down) * math.cos(yaw), math.cos(down) * math.sin(yaw),
               -math.sin(down)]
    assert np.allclose(m[:3, 2], forward)
    assert np.allclose(m[:3, 0], [math.sin(yaw), -math.cos(yaw), 0])


def test_image_center_hits_floor_ahead():
    down = math.radians(25)
    m = _matrix((-4.0, -3.65, 2.5), *optical_rpy(0.0, down))
    cam = gp.CameraModel(640, 480, 554.4, 554.4, 320.0, 240.0)
    x, y = gp.ground_point(cam, m, 320.0, 240.0)
    assert math.isclose(x, -4.0 + 2.5 / math.tan(down), abs_tol=1e-6)
    assert math.isclose(y, -3.65, abs_tol=1e-6)


def test_cctv_config_matches_robot_config():
    """CCTV 설정은 카메라·토픽·거리 한도만 다르다."""
    def params(name, node):
        data = yaml.safe_load((CONFIG / name).read_text())
        return data[node]['ros__parameters']

    robot = params('perception.yaml', 'perception_node')
    cctv = params('perception_cctv.yaml', 'cctv_perception_node')
    for key in ('health', 'recognition', 'tracking'):
        assert cctv[key] == robot[key]
    assert cctv['output_topic'] != robot['output_topic']
    assert cctv['camera_id'] == 'cctv_0'


def _cctv():
    cam = gp.CameraModel(640, 480, 554.4, 554.4, 320.0, 240.0)
    m = _matrix((0, 0, 2.5), *optical_rpy(0.0, math.radians(25)))
    cfg = gp.PositionConfig(
        limit_distances_m=[12.0], limit_errors_m=[1.0],
        min_implied_height_m=1.6, assumed_height_m=1.7,
        area_m=[0.0, 8.0, -4.0, 4.0])
    return cam, m, cfg


def _v(cam, m, x, z):
    """영상 세로 픽셀 (map 점 (x, 0, z))."""
    q = m[:3, :3].T @ (np.array([x, 0.0, z]) - m[:3, 3])
    return cam.cy + cam.fy * q[1] / q[2]


def test_visible_feet_use_box_bottom():
    cam, m, cfg = _cctv()
    box = (300, _v(cam, m, 5.0, 1.7), 340, _v(cam, m, 5.0, 0.0))
    r = gp.estimate(box, cam, m, cfg)
    assert r.valid and r.source == 'foot'
    assert math.isclose(r.x, 5.0, abs_tol=1e-6)


def test_hidden_feet_use_head():
    cam, m, cfg = _cctv()
    # 책상(0.8 m)이 아래를 가려 박스가 0.8 m 높이에서 끝남
    box = (300, _v(cam, m, 5.0, 1.7), 340, _v(cam, m, 5.0, 0.8))
    r = gp.estimate(box, cam, m, cfg)
    assert r.valid and r.source == 'head'
    assert math.isclose(r.x, 5.0, abs_tol=1e-6)


def test_position_outside_area_is_invalid():
    cam, m, cfg = _cctv()
    cfg.area_m = [0.0, 4.0, -4.0, 4.0]
    box = (300, _v(cam, m, 5.0, 1.7), 340, _v(cam, m, 5.0, 0.0))
    r = gp.estimate(box, cam, m, cfg)
    assert not r.valid and r.reason == gp.OUTSIDE_AREA
