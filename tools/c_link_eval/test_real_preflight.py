"""real_preflight 시험. 시험용 값은 모두 시험 전용이고 실물 값이 아니다 (C 임의)."""

import ast
from pathlib import Path
import sys

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parent))
import real_preflight as rp  # noqa: E402

# 시험 전용 값: 실물 값이 아니며 Gazebo 좌표와도 다르게 골랐다.
FILLED = """\
/**:
  ros__parameters:
    env: real
    map_frame: map
    nav_action: /navigate_to_pose
    point_base: [10.5, 20.5, 0.0]
    point_handover: [11.5, 21.5, 1.0]
    sim_handover_point: test_only_bay
    sim_map_version: test_only_map
    sim_config_version: test_only_cfg
    sim_loaded: true
    sim_min_battery: 0.3
    sim_frame_timeout_ns: 1500000000
    sim_response_timeout_ns: 3000000000
    sim_stop_timeout_ns: 5000000000
    dock_point: [12.0, 22.0]
    dock_radius_m: 0.3
"""


def write(tmp_path, text, name='m.yaml'):
    p = tmp_path / name
    p.write_text(text, encoding='utf-8')
    return p


def test_constants_match_mission_node_source():
    tree = ast.parse(rp.NODE_SOURCE.read_text(encoding='utf-8'))
    names = ('GUARDED', 'EXPLICIT', 'FROM_A')
    found = {t.id: ast.literal_eval(n.value) for n in tree.body if isinstance(n, ast.Assign)
             for t in n.targets if isinstance(t, ast.Name) and t.id in names}
    assert found == {'GUARDED': rp.GUARDED, 'EXPLICIT': rp.EXPLICIT, 'FROM_A': rp.FROM_A}


def test_shipped_real_yaml_fails_closed():
    result = rp.report(rp.DEFAULT_YAML)
    assert result['verdict'] == 'FAIL'
    text = '\n'.join(result['errors'])
    for key in ('point_base', 'point_handover', 'sim_map_version', 'sim_loaded',
                'sim_frame_timeout_ns', 'sim_stop_timeout_ns'):
        assert key in text
    assert len(result['external_unverified']) == len(rp.EXTERNAL)


def test_filled_yaml_passes_offline_but_external_items_remain(tmp_path):
    result = rp.report(write(tmp_path, FILLED))
    assert result['errors'] == [] and result['verdict'] == 'OFFLINE_OK'
    owners = {x['owner'] for x in result['external_unverified']}
    assert {'A', 'B', 'D', '팀'} <= owners
    assert any('CCTV' in x['item'] for x in result['external_unverified'])
    assert rp.main(['--yaml', str(write(tmp_path, FILLED))]) == 0


@pytest.mark.parametrize('edit,word', [
    (('sim_map_version: test_only_map', 'sim_map_version: <실물 지도 파일과 해시>'), '자리표시'),
    (('sim_loaded: true', 'sim_loaded: TBD'), '자리표시'),
    (('env: real', 'env: gazebo'), "env 는 'real'"),
    (('    sim_loaded: true\n', ''), 'sim_loaded must be set'),
    (('point_base: [10.5, 20.5, 0.0]', 'point_base: [10.5, 20.5]'), 'point_base'),
    (('sim_min_battery: 0.3', 'sim_min_battery: 1.5'), 'sim_min_battery'),
    (('sim_frame_timeout_ns: 1500000000', 'sim_frame_timeout_ns: 0'), 'sim_frame_timeout_ns'),
    (('point_base: [10.5, 20.5, 0.0]', 'point_base: [0.0, -3.2, 0.5]'), 'Gazebo'),
    (('map_frame: map', 'map_frame: map\n    use_sim_time: true'), 'use_sim_time'),
    (('map_frame: map', 'map_frame: map\n    heartbeat_enable: false'), 'heartbeat_enable'),
    (('map_frame: map', 'map_frame: map\n    demo_approve_once: true'), 'demo_approve_once'),
    (('map_frame: map', 'map_frame: map\n    point_hanover: [1, 2, 3]'), '모르는 키'),
    (('dock_radius_m: 0.3', 'dock_radius_m: -1'), 'dock_radius_m'),
    (('map_frame: map', 'map_frame: map\n    d_tcp_port: 70000'), 'd_tcp_port'),
])
def test_each_problem_fails(tmp_path, edit, word):
    old, new = edit
    assert old in FILLED
    result = rp.report(write(tmp_path, FILLED.replace(old, new)))
    assert result['verdict'] == 'FAIL', result
    assert any(word in e for e in result['errors']), result['errors']


def test_warnings_and_strict(tmp_path):
    text = FILLED.replace('map_frame: map', 'map_frame: map\n'
                          '    d_tcp_enable: true\n    d_tcp_host: 192.168.0.10\n'
                          '    cancel_all_on_unknown_goal: true\n'
                          '    status_timeout_sec: 2.0   # [C 임의](A 확인 필요)')
    path = write(tmp_path, text)
    result = rp.report(path)
    assert result['verdict'] == 'OFFLINE_OK'
    joined = '\n'.join(result['warnings'])
    assert '인증' in joined and 'C-A1 #9' in joined and 'status_timeout_sec' in joined
    assert rp.report(path, strict=True)['verdict'] == 'FAIL'


@pytest.mark.parametrize('text', ['- a\n- b\n', 'other:\n  ros__parameters: {}\n', ':\n:'])
def test_unreadable_yaml_fails(tmp_path, text):
    assert rp.report(write(tmp_path, text))['verdict'] == 'FAIL'


def test_missing_file_fails(tmp_path):
    assert rp.main(['--yaml', str(tmp_path / 'none.yaml'), '--json']) == 1


def test_preflight_never_writes(tmp_path):
    path = write(tmp_path, FILLED)
    before = path.read_bytes(), path.stat().st_mtime_ns
    rp.report(path)
    assert (path.read_bytes(), path.stat().st_mtime_ns) == before
    assert sorted(p.name for p in tmp_path.iterdir()) == ['m.yaml']


def test_agrees_with_the_node_start_check(tmp_path):
    """같은 YAML 로 실제 노드가 시작을 거부/허용하는지와 오프라인 판정이 같다 (ROS 있으면)."""
    rclpy = pytest.importorskip('rclpy')
    pytest.importorskip('project_robot_interfaces.msg')
    from robot_mission import mission_node
    for path, refused in ((rp.DEFAULT_YAML, True), (write(tmp_path, FILLED), False)):
        assert (rp.report(path)['verdict'] == 'FAIL') is refused
        rclpy.try_shutdown()
        rclpy.init(args=['--ros-args', '--params-file', str(path)])
        try:
            if refused:
                with pytest.raises(mission_node.StartRefused):
                    mission_node.MissionNode()
            else:
                node = mission_node.MissionNode()
                node.bridge.close()
                node.destroy_node()
        finally:
            rclpy.try_shutdown()
