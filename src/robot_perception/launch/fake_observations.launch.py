"""가짜 대상 관측 발행 노드 실행 (scenario:=demo|static)."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    scenario = LaunchConfiguration('scenario')
    return LaunchDescription([
        DeclareLaunchArgument('scenario', default_value='demo'),
        Node(
            package='robot_perception',
            executable='fake_observation_publisher',
            parameters=[{'scenario': scenario}],
            output='screen',
        ),
    ])
