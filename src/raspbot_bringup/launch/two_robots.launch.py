"""
로봇 2대 가상 시연: 모의 로봇 r1·r2 + Nav2 두 벌 + RViz (Gazebo 없음, 팀 결정 12-24·12-28).

실행: ros2 launch raspbot_bringup two_robots.launch.py   (화면 없이: rviz:=false)
이동: RViz 위쪽 2D Goal Pose 두 개 중 첫째는 r1, 둘째는 r2. 또는 /r1·/r2/navigate_to_pose 액션
"""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

PKG = Path(get_package_share_directory('raspbot_bringup'))
# 시작 위치 (map). r1 은 원래 위치(make_classroom.py ROBOT, 사용자 결정 12-28), r2 는 그 옆 0.7 m
STARTS = {'r1': ('0.0', '-3.2', '1.5708'), 'r2': ('0.7', '-3.2', '1.5708')}


def include(name, args):
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(PKG / 'launch' / f'{name}.launch.py')),
        launch_arguments=args.items())


def robot(name):
    x, y, yaw = STARTS[name]
    # 묶음마다 설정이 따로여야 r1 의 값(camera·sim_truth_loc 기본값 등)이 r2 로 새지 않음
    return GroupAction([
        include('real', {'mock': 'true', 'camera': 'false', 'namespace': name,
                         'battery': LaunchConfiguration(f'{name}_battery')}),
        include('nav', {'use_sim_time': 'false', 'sim_truth_loc': 'false', 'namespace': name,
                        'start_x': x, 'start_y': y, 'start_yaw': yaw}),
    ])


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('r1_battery', default_value='100.0', description='r1 시작 배터리 %'),
        DeclareLaunchArgument('r2_battery', default_value='100.0', description='r2 시작 배터리 %'),
        DeclareLaunchArgument('rviz', default_value='true'),
        *(robot(name) for name in STARTS),
        Node(package='raspbot_bringup', executable='fleet_view', output='screen',
             parameters=[{'robots': list(STARTS)}]),
        # map 프레임이 있어야 그려지므로 r1 의 TF 를 씀. 두 로봇은 fleet_view 표시로 보임
        Node(package='rviz2', executable='rviz2', output='log',
             arguments=['-d', str(PKG / 'rviz' / 'two_robots.rviz')],
             remappings=[('/tf', '/r1/tf'), ('/tf_static', '/r1/tf_static')],
             condition=IfCondition(LaunchConfiguration('rviz'))),
    ])
