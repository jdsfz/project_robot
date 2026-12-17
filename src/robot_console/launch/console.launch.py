"""
D 관제 화면 실행.

    ros2 launch robot_console console.launch.py                 # 화면 + 가짜 B 관측
    ros2 launch robot_console console.launch.py fake_observations:=false   # 화면만
    ros2 launch robot_console console.launch.py mock_mode:=a_silent        # A 무응답 시험

Gazebo 영상·위치까지 보려면 다른 터미널에서 raspbot_bringup sim.launch.py를 띄운다.
브라우저: http://127.0.0.1:8080/
"""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

CONFIG = Path(get_package_share_directory('robot_console')) / 'config' / 'console.yaml'


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('fake_observations', default_value='true',
                              description='가짜 B 관측 발행 노드도 함께 띄울지'),
        DeclareLaunchArgument('scenario', default_value='demo',
                              description='가짜 관측 시나리오 demo|static'),
        DeclareLaunchArgument('mock_mode', default_value='normal',
                              description='모의 C 응답 normal|c_reject|c_silent|a_silent|a_fail'),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        Node(
            package='robot_console', executable='console_node',
            parameters=[str(CONFIG), {
                'mock_mode': LaunchConfiguration('mock_mode'),
                'use_sim_time': LaunchConfiguration('use_sim_time'),
            }],
            output='screen',
        ),
        Node(
            package='robot_perception', executable='fake_observation_publisher',
            parameters=[{'scenario': LaunchConfiguration('scenario')}],
            condition=IfCondition(LaunchConfiguration('fake_observations')),
            output='screen',
        ),
    ])
