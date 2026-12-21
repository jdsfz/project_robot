"""
B CCTV 관측 노드 실행 (DEC-011). 로봇 카메라 노드와 따로, 같은 perception_node를 하나 더 띄운다.

출력은 /perception/cctv/observations, camera_id는 cctv_0 (C-5 #3 제안, 합의 전).
인식 모델 경로 준비는 perception.launch.py와 같다 (PYTHONPATH).

    ros2 launch robot_perception cctv_perception.launch.py

지도 좌표에는 map → cctv_optical_frame TF가 필요하다. 시뮬이나 A가 TF를
내지 않으면 static_tf:=true로 여기서 낸다 (기본 위치는 A-3 제안: 뒷벽 왼쪽
모서리, 아래로 25°). A가 TF를 내면 켜지 않는다.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from robot_perception.cctv_pose import optical_rpy

# 설치 자세 (A-3.1 #1·#2 B 제안, 합의 전): 위치 m, 각 rad
POSE_DEFAULTS = {
    'cctv_x': '-4.0',
    'cctv_y': '-3.65',
    'cctv_z': '2.5',
    'cctv_yaw': '0.7397',
    'cctv_pitch_down': '0.4363',
}


def _static_tf(context):
    value = {k: LaunchConfiguration(k).perform(context) for k in POSE_DEFAULTS}
    if LaunchConfiguration('static_tf').perform(context).lower() != 'true':
        return []
    roll, pitch, yaw = optical_rpy(float(value['cctv_yaw']),
                                   float(value['cctv_pitch_down']))
    return [Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='cctv_static_tf',
        arguments=[
            '--x', value['cctv_x'], '--y', value['cctv_y'],
            '--z', value['cctv_z'], '--roll', str(roll),
            '--pitch', str(pitch), '--yaw', str(yaw),
            '--frame-id', 'map', '--child-frame-id', 'cctv_optical_frame'],
        output='screen',
    )]


def generate_launch_description():
    default_params = os.path.join(
        get_package_share_directory('robot_perception'),
        'config', 'perception_cctv.yaml')
    lc = LaunchConfiguration
    args = [
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('params_file', default_value=default_params),
        DeclareLaunchArgument('input_type', default_value='image'),
        DeclareLaunchArgument('image_topic', default_value='/cctv/image_raw'),
        DeclareLaunchArgument('file_path', default_value=''),
        DeclareLaunchArgument('file_loop', default_value='false'),
        DeclareLaunchArgument('recognition', default_value='true'),
        DeclareLaunchArgument('static_tf', default_value='false',
                              choices=['true', 'false']),
    ] + [DeclareLaunchArgument(k, default_value=v)
         for k, v in POSE_DEFAULTS.items()]
    return LaunchDescription(args + [
        OpaqueFunction(function=_static_tf),
        Node(
            package='robot_perception',
            executable='perception_node',
            name='cctv_perception_node',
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
