"""실물 설정 프로파일이 Gazebo 설정과 어긋나지 않는지 확인 (12-22)."""
from pathlib import Path

import yaml

CONFIG = Path(__file__).parents[1] / 'config'


def _params(name, node):
    with open(CONFIG / name, encoding='utf-8') as f:
        return yaml.safe_load(f)[node]['ros__parameters']


def _flatten(d, prefix=''):
    out = {}
    for k, v in d.items():
        key = prefix + k
        if isinstance(v, dict):
            out.update(_flatten(v, key + '.'))
        else:
            out[key] = v
    return out


def test_robot_profile_only_overrides_known_keys():
    base = _flatten(_params('perception.yaml', 'perception_node'))
    real = _flatten(_params('perception_real.yaml', 'perception_node'))
    assert set(real) <= set(base)


def test_cctv_profile_only_overrides_known_keys():
    base = _flatten(_params('perception_cctv.yaml', 'cctv_perception_node'))
    real = _flatten(_params('perception_cctv_real.yaml',
                            'cctv_perception_node'))
    assert set(real) <= set(base)


def test_real_profiles_use_compressed_best_effort():
    robot = _params('perception_real.yaml', 'perception_node')
    cctv = _params('perception_cctv_real.yaml', 'cctv_perception_node')
    for p in (robot, cctv):
        assert p['input_type'] == 'compressed'
        assert p['image_topic'].endswith('/compressed')
        assert p['image_reliability'] == 'best_effort'


def test_real_cctv_does_not_keep_gazebo_room():
    cctv = _flatten(_params('perception_cctv_real.yaml',
                            'cctv_perception_node'))
    x_min, x_max = cctv['position.area_m'][:2]
    assert not x_min < x_max  # 실물 방 범위 전에는 방 밖 검사를 끔
