"""
Pi 한 대에서 C 장비 응답기(device_agent) 하나만 실행한다.

  export ROS_DOMAIN_ID=<팀 값> ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET
  ros2 launch robot_mission device_agent.launch.py device_id:=sub-pi

인자
  device_id     필수. devices.json에 등록된 ID (robot-pi, sub-pi, cctv-pi)
  devices_file  다른 장비 목록의 절대 경로. 비우면 설치된 config/devices.json

ROS_DOMAIN_ID와 ROS_AUTOMATIC_DISCOVERY_RANGE가 없거나 등록한 board_id와 다른 보드이면 시작하지 않는다.
LOCALHOST와 ROS_STATIC_PEERS를 함께 지정해도 거부한다. board_id를 등록하지 않은 장비는 경고만 한다.
응답기가 먼저 끝나면 launch도 실패로 끝난다.
도메인·탐색 범위 제한은 C 임의, 다른 파트 미합의. 실물 Pi에서 확인하지 않았다.
"""
import os
import re
from pathlib import Path

DISCOVERY = ('SUBNET', 'LOCALHOST')


class DeviceAgentFailed(RuntimeError):
    """Makes `ros2 launch` exit non-zero."""


def plan(default_file, env, device_id, devices_file='', root=Path('/')):
    """Return the agent's parameters. ValueError on anything missing or unregistered."""
    from robot_mission.device_identity import Device, load_inventory
    domain = env.get('ROS_DOMAIN_ID', '')
    if not re.fullmatch(r'[0-9]{1,3}', domain) or int(domain) > 101:
        raise ValueError('ROS_DOMAIN_ID를 0~101로 지정하세요')
    if env.get('ROS_AUTOMATIC_DISCOVERY_RANGE') not in DISCOVERY:
        raise ValueError(f'ROS_AUTOMATIC_DISCOVERY_RANGE를 {" 또는 ".join(DISCOVERY)}로 지정하세요')
    if env['ROS_AUTOMATIC_DISCOVERY_RANGE'] == 'LOCALHOST' and env.get('ROS_STATIC_PEERS'):
        raise ValueError('LOCALHOST에서는 ROS_STATIC_PEERS를 쓸 수 없습니다. SUBNET을 쓰거나 해제하세요')
    if env.get('ROS_LOCALHOST_ONLY'):
        raise ValueError('ROS_LOCALHOST_ONLY가 탐색 범위와 충돌합니다. 해제하세요')
    if devices_file and not Path(devices_file).is_absolute():
        raise ValueError('devices_file은 절대 경로여야 합니다')
    path = devices_file or str(default_file)
    inventory = load_inventory(path)
    if device_id not in inventory:
        raise ValueError(f'등록되지 않은 장비 {device_id!r}. 가능한 ID: {", ".join(inventory)}')
    board = Device(inventory, device_id, root).board_id     # refuses a board pinned to another ID
    pin = inventory[device_id].get('board_id')
    if pin and pin != board:
        raise ValueError(f'{device_id}에 등록한 보드가 아닙니다 (현재 {board or "ID 없음"})')
    if not pin:
        print(f'[device_agent] 주의: {device_id} 보드 미등록. 같은 모델끼리 바뀌어도 감지할 수 없습니다',
              flush=True)
    return {'device_id': device_id, 'devices_file': path}


def _on_exit(event, context):
    if not context.is_shutdown:
        raise DeviceAgentFailed(f'device_agent가 먼저 끝났습니다 (종료 코드 {event.returncode})')


def _launch(context):
    from ament_index_python.packages import get_package_share_directory
    from launch.actions import RegisterEventHandler
    from launch.event_handlers import OnProcessExit
    from launch_ros.actions import Node
    from launch_ros.parameter_descriptions import ParameterValue

    default = Path(get_package_share_directory('robot_mission')) / 'config/devices.json'
    values = plan(default, os.environ, context.launch_configurations['device_id'],
                  context.launch_configurations['devices_file'])
    agent = Node(package='robot_mission', executable='device_agent', output='screen',
                 parameters=[{k: ParameterValue(v, value_type=str) for k, v in values.items()}])
    return [RegisterEventHandler(OnProcessExit(target_action=agent, on_exit=_on_exit)), agent]


def generate_launch_description():
    from launch import LaunchDescription
    from launch.actions import DeclareLaunchArgument, OpaqueFunction
    return LaunchDescription([
        DeclareLaunchArgument('device_id', description='devices.json에 등록된 이 Pi의 ID (필수)'),
        DeclareLaunchArgument('devices_file', default_value='',
                              description='다른 장비 목록의 절대 경로'),
        OpaqueFunction(function=_launch),
    ])
