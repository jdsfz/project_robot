"""
실행 파일(console.launch.py) 인자 시험 (작업 27 R1).

launch 인자가 console_node 파라미터로 넘어가고, 그 파라미터로 띄운 실제 노드의 구독 목록이 기대와 같은지 본다.
기대값 출처: _workspace/27_instruction_real_input_prep.md R1 (기본 raw = 전과 같은 구독, compressed면 압축 구독).
"""
import importlib.util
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
    from launch.actions import DeclareLaunchArgument
    from launch_ros.actions import Node
    from launch_ros.utilities import evaluate_parameters
    context = LaunchContext()
    context.launch_configurations.update(launch_args)
    console = None
    for entity in _description().entities:
        if isinstance(entity, DeclareLaunchArgument):
            entity.execute(context)          # 안 준 인자는 기본값으로 채운다
        elif isinstance(entity, Node) and entity.node_executable == 'console_node':
            console = entity
    assert console is not None
    files, values = [], {}
    # launch_ros에 파라미터를 읽는 공개 속성이 없어 이름이 바뀐 비공개 속성을 읽는다 (Jazzy에서 확인)
    for item in evaluate_parameters(context, console._Node__parameters):
        if isinstance(item, dict):
            values.update(item)
        else:
            files.append(str(item))
    return files, values


def _declared():
    from launch.actions import DeclareLaunchArgument
    return {e.name: e for e in _description().entities if isinstance(e, DeclareLaunchArgument)}


def _default(arg):
    return ''.join(s.text for s in arg.default_value)


def _topics(files, values):
    """그 파라미터로 실제 ConsoleNode를 띄워 구독 토픽 목록을 얻는다."""
    os.environ['ROS_DOMAIN_ID'] = '96'
    import rclpy
    from robot_console.console_node import ConsoleNode
    args = ['--ros-args']
    for path in files:
        args += ['--params-file', path]
    for key, value in values.items():
        args += ['-p', f'{key}:={value}']
    rclpy.init(args=args + ['-p', 'http_port:=0'])
    node = None
    try:
        node = ConsoleNode()
        return sorted(s.topic_name for s in node.subscriptions)
    finally:
        if node is not None:
            node.server.shutdown()
            node.server.server_close()
            node.destroy_node()
        rclpy.try_shutdown()


def test_camera_transport_argument_defaults_to_raw():
    """camera_transport 인자가 있고 기본값이 raw다 (기본 동작을 바꾸지 않음)."""
    declared = _declared()
    assert 'camera_transport' in declared
    assert _default(declared['camera_transport']) == 'raw'


def test_mission_link_argument_defaults_to_mock_and_passes_through():
    """mission_link 인자의 기본은 mock(전과 같음)이고, tcp를 주면 그대로 노드 파라미터로 넘어간다."""
    assert _default(_declared()['mission_link']) == 'mock'
    assert _console_params({})[1]['mission_link'] == 'mock'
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
    assert values['camera_transport'] == 'raw'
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
