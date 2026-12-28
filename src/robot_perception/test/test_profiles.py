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


def test_real_profiles_set_low_resolution_threshold():
    robot = _flatten(_params('perception_real.yaml', 'perception_node'))
    cctv = _flatten(_params('perception_cctv_real.yaml',
                            'cctv_perception_node'))
    base = _flatten(_params('perception.yaml', 'perception_node'))
    assert base['recognition.association.min_head_px'] == 0.0  # Gazebo는 끔
    for p in (robot, cctv):
        assert p['recognition.association.min_head_px'] == 12.0


def test_real_cctv_does_not_keep_gazebo_room():
    cctv = _flatten(_params('perception_cctv_real.yaml',
                            'cctv_perception_node'))
    x_min, x_max = cctv['position.area_m'][:2]
    assert not x_min < x_max  # 실물 방 범위 전에는 방 밖 검사를 끔


def test_robot_gazebo_keeps_room_and_real_turns_it_off():
    base = _flatten(_params('perception.yaml', 'perception_node'))
    real = _flatten(_params('perception_real.yaml', 'perception_node'))
    cctv = _flatten(_params('perception_cctv.yaml', 'cctv_perception_node'))
    assert base['position.area_m'] == cctv['position.area_m']
    x_min, x_max = real['position.area_m'][:2]
    assert not x_min < x_max


def test_all_launch_declares_shared_arguments():
    import importlib.util

    from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
    path = Path(__file__).parents[1] / 'launch' / 'perception_all.launch.py'
    spec = importlib.util.spec_from_file_location('perception_all', path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    ld = module.generate_launch_description()
    declared = {e.name for e in ld.entities
                if isinstance(e, DeclareLaunchArgument)}
    assert {'robot', 'cctv', 'profile', 'use_sim_time', 'recognition',
            'zones_file', 'static_tf', 'source'} <= declared
    assert sum(isinstance(e, IncludeLaunchDescription)
               for e in ld.entities) == 2
    # 포함 사이에 설정을 가르는 Push/Pop이 있어야 params_file이 섞이지 않는다
    kinds = [type(e).__name__ for e in ld.entities
             if type(e).__name__ in ('PushLaunchConfigurations',
                                     'PopLaunchConfigurations',
                                     'IncludeLaunchDescription')]
    assert kinds == ['PushLaunchConfigurations', 'IncludeLaunchDescription',
                     'PopLaunchConfigurations', 'PushLaunchConfigurations',
                     'IncludeLaunchDescription', 'PopLaunchConfigurations']


def test_pi_profile_only_overrides_known_keys():
    base = _flatten(_params('perception.yaml', 'perception_node'))
    pi = _flatten(_params('perception_pi.yaml', 'perception_node'))
    assert set(pi) <= set(base)
