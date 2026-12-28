"""
실행 파일(console.launch.py) 인자 시험 (작업 27 R1, 작업 29 R1~R3·R5, 작업 30 R1·R2).

launch 인자가 console_node 파라미터로 넘어가고, 그 파라미터로 띄운 실제 노드의 구독 목록이 기대와 같은지 본다.
기대값 출처: _workspace/27_instruction_real_input_prep.md R1 (기본 raw = 전과 같은 구독, compressed면 압축 구독),
_workspace/29_instruction_multi_robot_launch.md R1~R3 (로봇 목록 인자, 기본은 r1·R1·접두어 빈 값 하나),
_workspace/30_instruction_multi_robot_polish.md R1 (목록이 아닌 값의 거부 사유), R2 (console.yaml에 같은 값이 있는
다섯 인자는 준 경우에만 노드에 넘김. 안 주면 yaml 값).
"""
import contextlib
import importlib.util
import json
import os
import pathlib

import pytest

LAUNCH = pathlib.Path(__file__).resolve().parents[1] / 'launch' / 'console.launch.py'
RAW, COMPRESSED = '/camera/image_raw', '/camera/image_raw/compressed'
# 인자 없이 띄울 때의 입력 구독 (README 「입력」 표: 카메라·위치·정지 사유·로봇 상태·관측·지도)
DEFAULT_TOPICS = {RAW, '/odom', '/safety/stop_reason', '/robot/status',
                  '/perception/observations', '/map'}


def _description():
    spec = importlib.util.spec_from_file_location('console_launch', LAUNCH)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module.generate_launch_description()


def _console_params(launch_args):
    """인자를 준 것처럼 launch를 풀어 console_node에 넘어갈 (파라미터 파일, 덮어쓰는 값)을 돌려준다."""
    from launch import LaunchContext
    from launch.actions import DeclareLaunchArgument, OpaqueFunction
    from launch_ros.actions import Node
    from launch_ros.utilities import evaluate_parameters
    context = LaunchContext()
    context.launch_configurations.update(launch_args)
    console = None
    for entity in _description().entities:
        if isinstance(entity, DeclareLaunchArgument):
            entity.execute(context)          # 안 준 인자는 기본값으로 채운다
            continue
        # console_node는 인자를 본 뒤에 만들어진다 (OpaqueFunction, 작업 30 R2)
        made = entity.execute(context) if isinstance(entity, OpaqueFunction) else [entity]
        for action in made or []:
            if isinstance(action, Node) and action.node_executable == 'console_node':
                console = action
    assert console is not None
    files, values = [], {}
    # launch_ros에 파라미터를 읽는 공개 속성이 없어 이름이 바뀐 비공개 속성을 읽는다 (Jazzy에서 확인)
    for item in evaluate_parameters(context, console._Node__parameters):
        if isinstance(item, dict):
            values.update(item)
        else:
            files.append(str(item))
    return files, values


def _yaml_values(path=None):
    """파라미터 파일(기본은 저장소의 console.yaml)의 robot_console 값을 읽는다."""
    import yaml
    path = path or LAUNCH.parents[1] / 'config' / 'console.yaml'
    return yaml.safe_load(pathlib.Path(path).read_text())['robot_console']['ros__parameters']


def _declared():
    from launch.actions import DeclareLaunchArgument
    return {e.name: e for e in _description().entities if isinstance(e, DeclareLaunchArgument)}


def _default(arg):
    return ''.join(s.text for s in arg.default_value)


def _cli_value(value):
    """파라미터 값을 명령줄 -p 인자 글자로 바꾼다 (목록은 YAML 목록, 빈 문자열도 따옴표로 남긴다)."""
    if isinstance(value, (list, tuple)):
        return json.dumps(list(value))
    return str(value)


@contextlib.contextmanager
def _node(files, values):
    """그 파라미터로 실제 ConsoleNode를 띄워 넘기고, 끝나면 정리한다."""
    os.environ['ROS_DOMAIN_ID'] = '96'
    import rclpy
    from robot_console.console_node import ConsoleNode
    args = ['--ros-args']
    for path in files:
        args += ['--params-file', path]
    for key, value in values.items():
        args += ['-p', f'{key}:={_cli_value(value)}']
    rclpy.init(args=args + ['-p', 'http_port:=0'])
    node = None
    try:
        node = ConsoleNode()
        yield node
    finally:
        if node is not None:
            # tcp로 띄운 시험이 접속 스레드를 남기지 않게 닫는다 (노드 main의 종료 순서와 같다)
            assert node.link.close(2.0), '임무 연결 스레드가 끝나지 않음'
            node.server.shutdown()
            node.server.server_close()
            node.destroy_node()
        rclpy.try_shutdown()


def _topics(files, values):
    """그 파라미터로 실제 ConsoleNode를 띄워 구독 토픽 목록을 얻는다."""
    with _node(files, values) as node:
        return sorted(s.topic_name for s in node.subscriptions)


def test_camera_transport_argument_is_declared_and_defaults_to_yaml():
    """camera_transport 인자가 있고, 안 주면 노드에 넘기지 않아 console.yaml의 raw가 쓰인다 (작업 30 R2)."""
    declared = _declared()
    assert 'camera_transport' in declared
    assert _default(declared['camera_transport']) == ''
    assert 'camera_transport' not in _console_params({})[1]
    assert _yaml_values()['camera_transport'] == 'raw'


def test_mission_link_argument_defaults_to_yaml_and_passes_through():
    """mission_link 인자를 안 주면 넘기지 않고(console.yaml의 mock), tcp를 주면 그대로 노드 파라미터로 넘어간다."""
    assert _default(_declared()['mission_link']) == ''
    assert 'mission_link' not in _console_params({})[1]
    assert _yaml_values()['mission_link'] == 'mock'
    assert _console_params({'mission_link': 'tcp'})[1]['mission_link'] == 'tcp'


def test_existing_arguments_keep_their_defaults():
    """전부터 있던 인자와 기본값은 그대로다."""
    declared = _declared()
    got = {n: _default(declared[n])
           for n in ('fake_observations', 'scenario', 'mock_mode', 'use_sim_time')}
    assert got == {'fake_observations': 'true', 'scenario': 'demo', 'mock_mode': 'normal',
                   'use_sim_time': 'false'}


def test_no_argument_keeps_previous_subscriptions():
    """인자 없이 띄우면 구독 목록이 전과 같다: 비압축 카메라를 구독하고 압축은 구독하지 않는다."""
    files, values = _console_params({})
    assert 'camera_transport' not in values     # 안 준 인자는 넘기지 않는다: console.yaml의 raw
    topics = _topics(files, values)
    assert DEFAULT_TOPICS <= set(topics)
    assert COMPRESSED not in topics


def test_compressed_argument_subscribes_compressed_only():
    """camera_transport:=compressed면 압축 토픽만 구독하고 나머지 구독은 기본과 같다."""
    base = _topics(*_console_params({}))
    files, values = _console_params({'fake_observations': 'false',
                                     'camera_transport': 'compressed'})
    assert values['camera_transport'] == 'compressed'
    topics = _topics(files, values)
    assert COMPRESSED in topics and RAW not in topics
    assert sorted(set(topics) - {COMPRESSED}) == sorted(set(base) - {RAW})


def test_unknown_camera_transport_refuses_to_start():
    """모르는 값은 조용히 raw로 바꾸지 않고 노드가 시작하지 않는다."""
    files, values = _console_params({'camera_transport': 'jpeg'})
    with pytest.raises(ValueError, match='camera_transport'):
        _topics(files, values)


ROBOT_ARGS = ('robots', 'robot_names', 'robot_prefixes')
# 로봇마다 접두어를 붙여 구독하는 입력 (README 「입력」 표: 카메라·위치·정지 사유·로봇 상태)
PER_ROBOT = (RAW, '/odom', '/safety/stop_reason', '/robot/status')
TWO_ROBOTS = {'robots': '[r1,r2]', 'robot_names': '[R1,R2]', 'robot_prefixes': '[/r1,/r2]'}


def test_robot_list_arguments_are_declared_and_default_to_yaml():
    """로봇 목록 인자 세 개가 있고, 안 주면 넘기지 않아 console.yaml의 r1·R1·빈 접두어 하나가 쓰인다."""
    declared = _declared()
    assert set(ROBOT_ARGS) <= set(declared)
    values = _console_params({})[1]
    assert not set(ROBOT_ARGS) & set(values)
    assert [_yaml_values()[n] for n in ROBOT_ARGS] == [['r1'], ['R1'], ['']]


def test_no_robot_argument_keeps_single_robot_without_prefix():
    """인자 없이 띄운 노드는 로봇 r1 하나를 접두어 없는 토픽으로 구독한다 (작업 29 R2)."""
    with _node(*_console_params({})) as node:
        robots = [(r.robot_id, r.name, r.prefix) for r in node.robots]
        topics = {s.topic_name for s in node.subscriptions}
        estop = {rid: pub.topic_name for rid, pub in node.estop_pubs.items()}
    assert robots == [('r1', 'R1', '')]
    assert set(PER_ROBOT) <= topics
    assert not [t for t in topics if t.startswith(('/r1/', '/r2/'))]
    assert estop == {'r1': '/safety/estop'}


def test_two_robot_arguments_reach_node_and_subscribe_both_prefixes():
    """로봇 2대 인자가 노드 파라미터로 넘어가 두 접두어의 입력을 구독하고 정지 발행도 둘 다 둔다 (작업 29 R1)."""
    files, values = _console_params(dict(TWO_ROBOTS, fake_observations='false'))
    assert [list(values[n]) for n in ROBOT_ARGS] == [['r1', 'r2'], ['R1', 'R2'], ['/r1', '/r2']]
    with _node(files, values) as node:
        robots = [(r.robot_id, r.name, r.prefix) for r in node.robots]
        topics = {s.topic_name for s in node.subscriptions}
        estop = {rid: pub.topic_name for rid, pub in node.estop_pubs.items()}
    assert robots == [('r1', 'R1', '/r1'), ('r2', 'R2', '/r2')]
    assert {prefix + name for prefix in ('/r1', '/r2') for name in PER_ROBOT} <= topics
    assert not set(PER_ROBOT) & topics          # 접두어 없는 로봇 토픽은 구독하지 않는다
    assert estop == {'r1': '/r1/safety/estop', 'r2': '/r2/safety/estop'}


def test_robot_list_length_mismatch_refuses_to_start():
    """길이가 다른 목록은 launch가 맞춰 주지 않고 노드가 사유와 함께 시작을 거부한다 (작업 29 R3)."""
    files, values = _console_params({'robots': '[r1,r2]'})
    assert list(values['robots']) == ['r1', 'r2']
    assert not {'robot_names', 'robot_prefixes'} & set(values)   # 안 준 둘은 console.yaml의 한 대짜리 목록
    with pytest.raises(ValueError, match='길이가 다릅니다'):
        _topics(files, values)


@pytest.mark.parametrize('args, reason', [
    (dict(TWO_ROBOTS, robots='[r1,r1]'), '같은 ID'),
    (dict(TWO_ROBOTS, robot_prefixes='[/r1,r2]'), '접두어는 빈 값이거나'),
])
def test_bad_robot_lists_refuse_to_start(args, reason):
    """같은 ID·접두어 형식 오류도 노드가 사유와 함께 시작을 거부한다 (작업 29 R3)."""
    with pytest.raises(ValueError, match=reason):
        _topics(*_console_params(args))


YAML_BACKED = ('camera_transport', 'mission_link') + ROBOT_ARGS


def test_yaml_backed_arguments_say_they_fall_back_to_console_yaml():
    """console.yaml에 같은 값이 있는 다섯 인자는 기본이 빈 값이고 설명에 「안 주면 console.yaml 값」이 있다 (R2 c)."""
    declared = _declared()
    for name in YAML_BACKED:
        assert _default(declared[name]) == '', name
        assert '안 주면 console.yaml 값' in declared[name].description, name


def test_only_given_arguments_are_passed_to_node():
    """다섯 인자는 준 것만 노드에 넘어간다. 전부터 넘기던 mock_mode·use_sim_time은 그대로 넘어간다 (R2)."""
    assert set(_console_params({})[1]) == {'mock_mode', 'use_sim_time'}
    values = _console_params(dict(TWO_ROBOTS, camera_transport='compressed'))[1]
    assert set(values) == {'mock_mode', 'use_sim_time', 'camera_transport'} | set(ROBOT_ARGS)


def _changed_yaml(tmp_path):
    """console.yaml 사본에서 로봇 목록·카메라 방식·임무 연결을 바꿔 그 경로를 돌려준다."""
    import yaml
    data = yaml.safe_load((LAUNCH.parents[1] / 'config' / 'console.yaml').read_text())
    data['robot_console']['ros__parameters'].update(
        robots=['a1', 'a2'], robot_names=['가', '나'], robot_prefixes=['/a1', '/a2'],
        camera_transport='compressed', mission_link='tcp')
    path = tmp_path / 'console_changed.yaml'
    path.write_text(yaml.safe_dump(data, allow_unicode=True))
    return str(path)


def test_without_arguments_changed_yaml_values_are_used(tmp_path):
    """인자 없이 띄우면 yaml 사본의 바뀐 값(로봇 2대·압축 영상·tcp)이 그대로 쓰인다 (R2 b)."""
    _, values = _console_params({})
    with _node([_changed_yaml(tmp_path)], values) as node:
        robots = [(r.robot_id, r.name, r.prefix) for r in node.robots]
        topics = {s.topic_name for s in node.subscriptions}
        transport, link = node.camera_transport, node.get_parameter('mission_link').value
    assert robots == [('a1', '가', '/a1'), ('a2', '나', '/a2')]
    assert {'/a1' + COMPRESSED, '/a2' + COMPRESSED} <= topics
    assert (transport, link) == ('compressed', 'tcp')


def test_given_arguments_override_changed_yaml(tmp_path):
    """인자를 주면 yaml 사본 값이 아니라 인자 값이 쓰인다 (R2 b)."""
    _, values = _console_params(dict(TWO_ROBOTS, camera_transport='raw', mission_link='mock'))
    with _node([_changed_yaml(tmp_path)], values) as node:
        robots = [(r.robot_id, r.name, r.prefix) for r in node.robots]
        topics = {s.topic_name for s in node.subscriptions}
        transport, link = node.camera_transport, node.get_parameter('mission_link').value
    assert robots == [('r1', 'R1', '/r1'), ('r2', 'R2', '/r2')]
    assert {'/r1' + RAW, '/r2' + RAW} <= topics and not [t for t in topics if '/a1/' in t]
    assert (transport, link) == ('raw', 'mock')


# 목록이 아닌 값·문자열 목록이 아닌 값 (작업 30 R1): 틀린 인자 이름과 형식 예가 사유에 있어야 한다
BAD_LISTS = [
    ({'robots': 'r1'}, 'robots', '[r1,r2]'),
    ({'robot_names': 'R1'}, 'robot_names', '[R1,R2]'),
    ({'robot_prefixes': '/r1'}, 'robot_prefixes', '[/r1,/r2]'),
    (dict(TWO_ROBOTS, robot_names='[1,2]'), 'robot_names', '[R1,R2]'),
    (dict(TWO_ROBOTS, robots='[r1,2]'), 'robots', '[r1,r2]'),     # 섞인 목록
    ({'robots': '[r1'}, 'robots', '[r1,r2]'),                     # 닫지 않은 대괄호
]


def _assert_list_reason(text, name, example):
    assert text.startswith(f'{name}=') and f'{name}:={example}' in text
    assert '목록이어야 합니다' in text


@pytest.mark.parametrize('args, name, example', BAD_LISTS)
def test_non_list_robot_argument_stops_launch_with_name_and_example(args, name, example):
    """목록이 아닌 로봇 인자는 고쳐서 받지 않고, launch가 틀린 인자 이름과 형식 예를 담은 사유로 끝난다."""
    with pytest.raises(ValueError) as info:
        _console_params(args)
    _assert_list_reason(str(info.value), name, example)


# 노드를 직접 띄울 때(-p)도 같은 사유로 거부한다. 값은 rclpy가 읽은 형 그대로 (글자, 정수 목록)
BAD_NODE_VALUES = [
    ({'robots': 'r1'}, 'robots', '[r1,r2]'),
    ({'robot_names': 'R1'}, 'robot_names', '[R1,R2]'),
    ({'robot_prefixes': '/r1'}, 'robot_prefixes', '[/r1,/r2]'),
    ({'robot_names': [1, 2]}, 'robot_names', '[R1,R2]'),
]


@pytest.mark.parametrize('values, name, example', BAD_NODE_VALUES)
def test_non_list_robot_parameter_refuses_node_with_name_and_example(values, name, example):
    """노드에 목록이 아닌 로봇 파라미터를 직접 주면 rclpy 형 오류가 아니라 같은 한국어 사유로 거부한다."""
    files, _ = _console_params({})
    with pytest.raises(ValueError) as info:
        _topics(files, values)
    _assert_list_reason(str(info.value), name, example)
