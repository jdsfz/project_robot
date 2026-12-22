"""
B 전체 실행: 로봇 카메라 노드와 CCTV 노드를 한 번에 띄운다 (12-22).

두 launch를 그대로 포함하므로 각각 따로 띄울 때와 같다. 공통 인자만 한 번에 준다.
인식 모델 경로 준비(PYTHONPATH)는 perception.launch.py와 같다.

    # Gazebo (로봇 + CCTV, A가 CCTV TF를 냄)
    ros2 launch robot_perception perception_all.launch.py
    # 실물 (압축 영상, use_sim_time false, 실물 설정 파일 덧씌움)
    ros2 launch robot_perception perception_all.launch.py profile:=real
    # 위험구역 파일을 두 노드에 같이
    ros2 launch robot_perception perception_all.launch.py \
        zones_file:=src/robot_perception/config/zones_classroom.yaml
    # 한쪽만
    ros2 launch robot_perception perception_all.launch.py cctv:=false
    ros2 launch robot_perception perception_all.launch.py robot:=false

토픽 이름(`image_topic`)처럼 노드마다 다른 값은 여기서 받지 않는다. 바꿔야 하면 각각의
launch를 따로 띄운다. A가 CCTV TF를 내지 않는 시험이면 `static_tf:=true`.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, IncludeLaunchDescription, PopLaunchConfigurations,
    PushLaunchConfigurations)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration

# 두 launch가 같은 이름으로 받는 인자
SHARED = ('profile', 'use_sim_time', 'recognition', 'zones_file',
          'map_version', 'calibration_id')


def generate_launch_description():
    share = get_package_share_directory('robot_perception')
    lc = LaunchConfiguration

    def include(name, switch, extra=()):
        return IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(share, 'launch', name)),
            launch_arguments={k: lc(k) for k in SHARED + tuple(extra)}.items(),
            condition=IfCondition(lc(switch)))

    robot = include('perception.launch.py', 'robot', ('source', 'scenario'))
    cctv = include('cctv_perception.launch.py', 'cctv', ('static_tf',))
    return LaunchDescription([
        DeclareLaunchArgument('robot', default_value='true',
                              choices=['true', 'false']),
        DeclareLaunchArgument('cctv', default_value='true',
                              choices=['true', 'false']),
        DeclareLaunchArgument('profile', default_value='gazebo',
                              choices=['gazebo', 'real']),
        DeclareLaunchArgument('use_sim_time', default_value=''),
        DeclareLaunchArgument('recognition', default_value='true'),
        DeclareLaunchArgument('zones_file', default_value=''),
        DeclareLaunchArgument('map_version', default_value=''),
        DeclareLaunchArgument('calibration_id', default_value=''),
        DeclareLaunchArgument('source', default_value='real',
                              choices=['real', 'fake']),
        DeclareLaunchArgument('scenario', default_value='demo'),
        DeclareLaunchArgument('static_tf', default_value='false',
                              choices=['true', 'false']),
        # 두 launch가 같은 이름(params_file, input_type 등)의 인자를 각자 기본값으로 선언한다.
        # 설정을 나누지 않으면 먼저 뜬 쪽 값을 다른 쪽이 그대로 쓴다 (CCTV 노드가 로봇
        # 설정 파일을 읽는 문제가 12-22 시험에서 났다). 포함마다 Push/Pop으로 가른다.
        PushLaunchConfigurations(),
        robot,
        PopLaunchConfigurations(),
        PushLaunchConfigurations(),
        cctv,
        PopLaunchConfigurations(),
    ])
