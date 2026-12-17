"""
B 관측 노드 실행 (영상 입력 → 사람·안전모 인식 → 임시 추적 → 발행).

인식 모델(rfdetr·torch)은 학습용 가상환경에만 있으므로, 실행 전에 그
site-packages를 PYTHONPATH에 붙입니다 (12-15 B 제안, 시스템 Python 그대로):

    export PYTHONPATH=$PYTHONPATH:~/venvs/ppe-train/lib/python3.12/site-packages

인식 없이 입력 상태만 보려면 recognition:=false (빈 관측 목록).

가짜 관측 노드로 바꾸려면(시연 대체 경로) source:=fake scenario:=demo|static.
두 노드는 같은 /perception/observations를 쓰므로 한 번에 하나만 뜹니다.
Gazebo 없이 가짜 노드만 쓸 때는 use_sim_time:=false를 함께 줍니다.

Gazebo:  ros2 launch robot_perception perception.launch.py
압축:    ros2 launch robot_perception perception.launch.py \
           input_type:=compressed image_topic:=/camera/image_raw/compressed
파일:    ros2 launch robot_perception perception.launch.py \
           use_sim_time:=false input_type:=file file_path:=/path/to/clip.mp4

가림·재등장 확인 클립(12-15): ~/ppe_runs/tracking_1215/occlusion.mp4 (git 밖)

Gazebo에서는 영상 stamp가 시뮬레이션 시각이므로 use_sim_time:=true(기본)이고
/clock이 ROS로 브리지되어 있어야 합니다.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import EqualsSubstitution, LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    default_params = os.path.join(
        get_package_share_directory('robot_perception'),
        'config', 'perception.yaml')
    lc = LaunchConfiguration
    args = [
        DeclareLaunchArgument('source', default_value='real',
                              choices=['real', 'fake']),
        DeclareLaunchArgument('scenario', default_value='demo'),
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('params_file', default_value=default_params),
        DeclareLaunchArgument('input_type', default_value='image'),
        DeclareLaunchArgument('image_topic', default_value='/camera/image_raw'),
        DeclareLaunchArgument('file_path', default_value=''),
        DeclareLaunchArgument('file_loop', default_value='false'),
        DeclareLaunchArgument('recognition', default_value='true'),
    ]
    return LaunchDescription(args + [
        Node(
            condition=IfCondition(EqualsSubstitution(lc('source'), 'fake')),
            package='robot_perception',
            executable='fake_observation_publisher',
            parameters=[{'scenario': lc('scenario'),
                         'use_sim_time': lc('use_sim_time')}],
            output='screen',
        ),
        Node(
            condition=IfCondition(EqualsSubstitution(lc('source'), 'real')),
            package='robot_perception',
            executable='perception_node',
            parameters=[
                lc('params_file'),
                {
                    'use_sim_time': lc('use_sim_time'),
                    'input_type': lc('input_type'),
                    'image_topic': lc('image_topic'),
                    'file_path': lc('file_path'),
                    'file_loop': lc('file_loop'),
                    'recognition.enabled': lc('recognition'),
                },
            ],
            output='screen',
        ),
    ])
