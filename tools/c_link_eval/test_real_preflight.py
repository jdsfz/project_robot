"""real_preflight 시험. 시험용 값은 모두 시험 전용이고 실물 값이 아니다 (C 임의)."""

import ast
import json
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


# 노드는 env=real 에서 시작을 거부하는 시뮬 전용 설정. 앞의 둘은 Gazebo 에서는 유효한 값이다.
SIM_ONLY_OPTIONS = [
    ('sim_locker_enabled', 'true'),
    ('sim_frame_receipt_timeout_ns', '2000000000'),
    ('sim_load_timeout_ns', '0'),
]
LOCKER_OFF = '    sim_locker_enabled: false\n    sim_load_timeout_ns: 120000000000\n'


@pytest.mark.parametrize('key,value', SIM_ONLY_OPTIONS)
def test_sim_only_options_fail_for_real(tmp_path, key, value):
    result = rp.report(write(tmp_path, FILLED + f'    {key}: {value}\n'))
    assert result['verdict'] == 'FAIL', result
    assert len(result['errors']) == 1 and key in result['errors'][0], result['errors']


def test_locker_explicitly_off_is_ok(tmp_path):
    result = rp.report(write(tmp_path, FILLED + LOCKER_OFF))
    assert result['errors'] == [] and result['verdict'] == 'OFFLINE_OK'


def swap(old, new):
    assert old in FILLED
    return FILLED.replace(old, new)


# ROS 가 값을 그대로 넘기거나(null 은 문자열 'null') 파일 해석에서 거부하는 잘못된 형식.
# 실제 노드는 모두 시작하지 못한다.
BAD_TYPES = [
    *((f'sim_loaded={v}', 'sim_loaded', swap('sim_loaded: true', f'sim_loaded: {v}'))
      for v in ('1', 'null', '"false"')),
    *((f'{k}={v}', k, FILLED + f'    {k}: {v}\n') for k, v in (
        ('sim_sensors_ok', '1'), ('sim_sensors_ok', 'null'), ('sim_sensors_ok', '"true"'),
        ('sim_frame_receipt_timeout_ns', 'null'),
        ('odom_topic', '""'), ('odom_topic', '"   "'), ('odom_topic', '"/bad topic"'),
        ('heartbeat_topic', '""'), ('heartbeat_topic', '"   "'))),
    ('nav_action-space', 'nav_action',
     swap('nav_action: /navigate_to_pose', 'nav_action: "/bad action"')),
    ('mixed-base', 'point_base', swap('[10.5, 20.5, 0.0]', '[10, 20.5, 0.0]')),
    ('mixed-handover', 'point_handover', swap('[11.5, 21.5, 1.0]', '[11.5, 21, 1.0]')),
    ('mixed-dock', 'dock_point', swap('[12.0, 22.0]', '[12, 22.5]')),
]
# 노드가 받아들이는 비슷한 값: 정수만 있는 좌표, 진짜 false. 지나치게 막지 않는지 본다.
GOOD_TYPES = [swap('[10.5, 20.5, 0.0]', '[10, 20, 0]'),
              swap('sim_loaded: true', 'sim_loaded: false')]


@pytest.mark.parametrize('key,text', [c[1:] for c in BAD_TYPES], ids=[c[0] for c in BAD_TYPES])
def test_bad_types_fail(tmp_path, key, text):
    result = rp.report(write(tmp_path, text))
    assert result['verdict'] == 'FAIL', result
    assert any(key in e for e in result['errors']), result['errors']


@pytest.mark.parametrize('text', GOOD_TYPES, ids=['int-only-point', 'loaded-false'])
def test_similar_good_types_pass(tmp_path, text):
    assert rp.report(write(tmp_path, text))['errors'] == []


# 현장 확인 기록(--verified-points). 좌표는 Gazebo 설정과 같은 값이고, 기록은 시험용 가짜다.
# 실제 현장 확인이 아니다. C 제안, 다른 파트 미합의.
GAZEBO_POINTS = {'point_base': [0.0, -3.2, 1.5708], 'point_handover': [0.0, 2.8, -0.70],
                 'dock_point': [-2.0, -3.455]}
SAME_AS_GAZEBO = (FILLED.replace('[10.5, 20.5, 0.0]', '[0.0, -3.2, 1.5708]')
                  .replace('[11.5, 21.5, 1.0]', '[0.0, 2.8, -0.70]')
                  .replace('[12.0, 22.0]', '[-2.0, -3.455]'))


def record(tmp_path, drop=None, **change):
    doc = {'map_version': 'test_only_map', 'map_frame': 'map', 'frame_verified': True,
           'evidence': 'test_only_record', 'points': GAZEBO_POINTS} | change
    doc.pop(drop, None)
    return write(tmp_path, json.dumps(doc), 'verified.json')


def gazebo_errors(result):
    """Gazebo 값과 같다는 오류가 난 지점 이름들."""
    return {k for k in GAZEBO_POINTS for e in result['errors']
            if e.startswith(k) and 'Gazebo 값과 같다' in e}


def test_gazebo_points_are_blocked_without_a_record(tmp_path):
    result = rp.report(write(tmp_path, SAME_AS_GAZEBO))
    assert result['verdict'] == 'FAIL' and gazebo_errors(result) == set(GAZEBO_POINTS)


def test_matching_record_lifts_only_the_gazebo_block(tmp_path):
    path = write(tmp_path, SAME_AS_GAZEBO)
    result = rp.report(path, verified_points=record(tmp_path))
    assert result['errors'] == [] and result['verdict'] == 'OFFLINE_OK'
    # 현장 미확인 목록과 경고는 줄지 않는다.
    plain = rp.report(path)
    assert result['external_unverified'] == plain['external_unverified']
    assert set(plain['warnings']) <= set(result['warnings'])


def test_record_accepts_integers_for_the_same_numbers(tmp_path):
    points = GAZEBO_POINTS | {'point_base': [0, -3.2, 1.5708]}
    result = rp.report(write(tmp_path, SAME_AS_GAZEBO),
                       verified_points=record(tmp_path, points=points))
    assert result['errors'] == []


@pytest.mark.parametrize('name', sorted(GAZEBO_POINTS))
def test_record_for_one_point_leaves_the_others_blocked(tmp_path, name):
    result = rp.report(write(tmp_path, SAME_AS_GAZEBO),
                       verified_points=record(tmp_path, points={name: GAZEBO_POINTS[name]}))
    assert result['verdict'] == 'FAIL'
    assert gazebo_errors(result) == set(GAZEBO_POINTS) - {name}


BAD_RECORDS = {
    'wrong-map': {'map_version': 'other_map'}, 'no-map': {'drop': 'map_version'},
    'wrong-frame': {'map_frame': 'odom'}, 'no-frame': {'drop': 'map_frame'},
    'frame-false': {'frame_verified': False}, 'frame-1': {'frame_verified': 1},
    'frame-string': {'frame_verified': 'true'}, 'no-frame-check': {'drop': 'frame_verified'},
    'no-evidence': {'drop': 'evidence'}, 'empty-evidence': {'evidence': ''},
    'blank-evidence': {'evidence': '  '}, 'evidence-not-text': {'evidence': True},
    'no-points': {'drop': 'points'}, 'empty-points': {'points': {}},
    'points-list': {'points': [[0.0, -3.2, 1.5708]]},
    'unknown-point': {'points': GAZEBO_POINTS | {'point_locker': [1.0, 2.0, 0.0]}},
    **{f'{name}-{what}': {'points': GAZEBO_POINTS | {name: value}} for name, what, value in (
        ('point_base', 'changed-yaw', [0.0, -3.2, 0.0]),
        ('point_base', 'no-yaw', [0.0, -3.2]),
        ('point_base', 'nan', [0.0, -3.2, float('nan')]),
        ('point_base', 'bool', [False, -3.2, 1.5708]),
        ('point_base', 'text', ['0.0', -3.2, 1.5708]),
        ('point_base', 'null', None),
        ('point_base', 'huge', [10**400, -3.2, 1.5708]),
        ('point_handover', 'changed-yaw', [0.0, 2.8, 0.70]),
        ('point_handover', 'changed-x', [0.1, 2.8, -0.70]),
        ('dock_point', 'changed-y', [-2.0, -3.4]),
        ('dock_point', 'extra-yaw', [-2.0, -3.455, 0.0]))},
}


@pytest.mark.parametrize('text', [SAME_AS_GAZEBO, FILLED], ids=['gazebo', 'other'])
@pytest.mark.parametrize('change', BAD_RECORDS.values(), ids=BAD_RECORDS)
def test_bad_record_fails(tmp_path, change, text):
    # 'other': Gazebo 와 다른 좌표라 기록이 필요 없어도, 틀린 기록을 주면 FAIL 이다.
    if text is FILLED and 'points' not in change:
        change = change | {'points': {'point_base': [10.5, 20.5, 0.0]}}
    result = rp.report(write(tmp_path, text), verified_points=record(tmp_path, **change))
    assert result['verdict'] == 'FAIL', result


@pytest.mark.parametrize('change', [
    BAD_RECORDS[k] for k in ('wrong-map', 'wrong-frame', 'frame-1', 'blank-evidence')])
def test_bad_record_header_lifts_nothing(tmp_path, change):
    result = rp.report(write(tmp_path, SAME_AS_GAZEBO),
                       verified_points=record(tmp_path, **change))
    assert gazebo_errors(result) == set(GAZEBO_POINTS)


@pytest.mark.parametrize('body', ['', '{', '[]', 'null', '"x"'])
def test_unreadable_record_fails(tmp_path, body):
    bad = write(tmp_path, body, 'verified.json')
    assert rp.report(write(tmp_path, FILLED), verified_points=bad)['verdict'] == 'FAIL'


def test_missing_record_file_fails(tmp_path):
    result = rp.report(write(tmp_path, FILLED), verified_points=tmp_path / 'none.json')
    assert result['verdict'] == 'FAIL'


def test_record_for_a_point_missing_from_the_yaml_fails(tmp_path):
    text = SAME_AS_GAZEBO.replace('    dock_point: [-2.0, -3.455]\n    dock_radius_m: 0.3\n', '')
    assert 'dock_point' not in text
    result = rp.report(write(tmp_path, text), verified_points=record(tmp_path))
    assert result['verdict'] == 'FAIL'


@pytest.mark.parametrize('edit,word', [
    (('sim_loaded: true', 'sim_loaded: 1'), 'sim_loaded'),
    (('    sim_min_battery: 0.3\n', ''), 'sim_min_battery'),
    (('map_frame: map', 'map_frame: map\n    heartbeat_enable: false'), 'heartbeat_enable'),
    (('map_frame: map', 'map_frame: map\n    sim_locker_enabled: true'), 'sim_locker_enabled'),
])
def test_record_does_not_lift_other_blocks(tmp_path, edit, word):
    result = rp.report(write(tmp_path, SAME_AS_GAZEBO.replace(*edit)),
                       verified_points=record(tmp_path))
    assert result['verdict'] == 'FAIL' and any(word in e for e in result['errors'])


def test_strict_still_fails_on_warnings_with_a_record(tmp_path):
    text = SAME_AS_GAZEBO.replace('map_frame: map', 'map_frame: map\n'
                                  '    status_timeout_sec: 2.0   # [C 임의](A 확인 필요)')
    path, rec = write(tmp_path, text), record(tmp_path)
    assert rp.report(path, verified_points=rec)['verdict'] == 'OFFLINE_OK'
    assert rp.report(path, strict=True, verified_points=rec)['verdict'] == 'FAIL'


def test_shipped_real_yaml_still_fails_with_a_record(tmp_path):
    assert rp.report(rp.DEFAULT_YAML, verified_points=record(tmp_path))['verdict'] == 'FAIL'


def test_verified_points_command_line(tmp_path, capsys):
    path, rec = str(write(tmp_path, SAME_AS_GAZEBO)), str(record(tmp_path))
    before = Path(rec).read_bytes()
    assert rp.main(['--yaml', path]) == 1
    assert rp.main(['--yaml', path, '--verified-points', rec]) == 0
    capsys.readouterr()
    assert rp.main(['--yaml', path, '--verified-points', rec, '--json']) == 0
    assert json.loads(capsys.readouterr().out)['verdict'] == 'OFFLINE_OK'
    assert Path(rec).read_bytes() == before
    # 실수로 바꿀 수 없는 큰 정수도 예외 없이 FAIL 로 끝나야 한다.
    for change in ({'map_version': 'other_map'}, BAD_RECORDS['point_base-huge']):
        record(tmp_path, **change)
        assert rp.main(['--yaml', path, '--verified-points', rec]) == 1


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
    assert 'cancel·auto_off 만' in joined and 'remote_blocked' in joined   # 실물 d_tcp 제어 금지
    assert rp.report(path, strict=True)['verdict'] == 'FAIL'
    local = rp.report(write(tmp_path, text.replace('192.168.0.10', '127.0.0.1')))
    assert 'remote_blocked' not in '\n'.join(local['warnings'])


def test_onboard_rules_are_listed_as_unverified_and_add_no_parameter(tmp_path):
    from robot_mission import onboard_control
    items = [x['item'] for x in rp.report(write(tmp_path, FILLED))['external_unverified']]
    assert any(onboard_control.CCTV_TOPIC in item and '[C 임의]' in item for item in items)
    assert any('ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST' in item for item in items)
    assert {name for name in rp.node_parameter_names()
            if 'onboard' in name or 'cctv' in name} == {'cctv_dispatch'}
    invalid = rp.report(write(tmp_path, FILLED.replace(
        'map_frame: map', 'map_frame: map\n    cctv_dispatch: 1')))
    assert invalid['verdict'] == 'FAIL' and 'cctv_dispatch' in str(invalid['errors'])
    # 노드가 모르는 키로 온보드 값을 넣으려 하면 막는다 (설정 키가 없다).
    bad = rp.report(write(tmp_path, FILLED.replace(
        'map_frame: map', 'map_frame: map\n    onboard_cctv_timeout_sec: 5.0')))
    assert bad['verdict'] == 'FAIL' and 'onboard_cctv_timeout_sec' in '\n'.join(bad['errors'])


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


class NoOnboard:
    """온보드 판단기와 판단 기록기 자리의 가짜: 스레드도 네트워크도 없다."""

    closed = False

    def update(self, context):
        return {}

    def submit(self, event):
        return False

    def close(self):
        self.closed = True


def test_agrees_with_the_node_start_check(tmp_path, monkeypatch):
    """같은 YAML 로 실제 노드가 시작을 거부/허용하는지와 오프라인 판정이 같다 (ROS 있으면)."""
    rclpy = pytest.importorskip('rclpy')
    pytest.importorskip('project_robot_interfaces.msg')
    from rclpy._rclpy_pybind11 import RCLError
    from rclpy.exceptions import InvalidTopicNameException
    from robot_mission import mission_node
    made = []
    # 실물 노드가 시작되면 인터넷 점검과 기록 전송 스레드를 만든다: 시험에서는 가짜만 쓴다.
    monkeypatch.setattr(mission_node, 'onboard_parts',
                        lambda: made.append((NoOnboard(), NoOnboard())) or made[-1])
    refusals = (mission_node.StartRefused, RCLError, InvalidTopicNameException)
    texts = [(FILLED, False), (FILLED + LOCKER_OFF, False), *((x, False) for x in GOOD_TYPES)]
    texts += [(FILLED + f'    {key}: {value}\n', True) for key, value in SIM_ONLY_OPTIONS]
    texts += [(text, True) for _, _, text in BAD_TYPES]
    cases = [(rp.DEFAULT_YAML, True)]
    cases += [(write(tmp_path, x, f'{i}.yaml'), refused) for i, (x, refused) in enumerate(texts)]
    wrong = []
    for path, refused in cases:
        rclpy.try_shutdown()
        try:
            rclpy.init(args=['--ros-args', '--params-file', str(path),
                             '-p', f'db_path:={tmp_path / "mission.db"}'])
            node = mission_node.MissionNode()
            node.close_onboard()
            node.bridge.close()
            node.destroy_node()
            started = True
        except refusals:
            started = False
        except ValueError as error:   # 액션 이름이 잘못되면 rclpy 가 ValueError 를 낸다
            assert 'invalid topic name' in str(error)
            started = False
        finally:
            rclpy.try_shutdown()
        assert started is not refused, path.read_text(encoding='utf-8')
        if (rp.report(path)['verdict'] == 'FAIL') is not refused:
            wrong.append(path.read_text(encoding='utf-8'))
    assert not wrong, f'{len(wrong)}개 설정에서 노드와 판정이 다름: {wrong}'
    # 시작된 실물 노드는 모두 가짜를 받았고 닫혔다. 실제 판단기·기록기는 한 번도 만들어지지 않았다.
    assert made and all(part.closed for parts in made for part in parts)
