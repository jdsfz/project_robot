"""
B 관측 노드 실행 (현재: 영상 입력 상태만 발행).

Gazebo:  ros2 launch robot_perception perception.launch.py
압축:    ros2 launch robot_perception perception.launch.py \
           input_type:=compressed image_topic:=/camera/image_raw/compressed
파일:    ros2 launch robot_perception perception.launch.py \
           use_sim_time:=false input_type:=file file_path:=/path/to/clip.mp4

Gazebo에서는 영상 stamp가 시뮬레이션 시각이므로 use_sim_time:=true(기본)이고
/clock이 ROS로 브리지되어 있어야 합니다.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    default_params = os.path.join(
        get_package_share_directory('robot_perception'),
        'config', 'perception.yaml')
    lc = LaunchConfiguration
    args = [
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('params_file', default_value=default_params),
        DeclareLaunchArgument('input_type', default_value='image'),
        DeclareLaunchArgument('image_topic', default_value='/camera/image_raw'),
        DeclareLaunchArgument('file_path', default_value=''),
        DeclareLaunchArgument('file_loop', default_value='false'),
    ]
    return LaunchDescription(args + [
        Node(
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
                },
            ],
            output='screen',
        ),
    ])
