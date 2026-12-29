"""
로봇 2대 Gazebo 시연: 교실 월드에 라즈봇 r1·r2 를 실제 모델로 넣음 (서로 부딪힘, 사용자 결정 12-28).

실행: ros2 launch raspbot_bringup two_robots_gazebo.launch.py
화면 없이: gui:=false rviz:=false
교실 월드 파일은 그대로 두고, 켤 때마다 두 대짜리 월드와 브리지 설정을 임시 폴더에 만든다.
"""
import math
from pathlib import Path
import sys
import tempfile

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, GroupAction,
                            IncludeLaunchDescription, SetEnvironmentVariable)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import ComposableNodeContainer, Node, PushRosNamespace, SetRemap
from launch_ros.descriptions import ComposableNode
from launch_ros.parameter_descriptions import ParameterValue

PKG = Path(get_package_share_directory('raspbot_bringup'))
REPO = Path(get_package_prefix('raspbot_bringup')).parents[1]
CLASSROOM = REPO / 'simulation' / 'examples' / 'classroom'
MODELS = REPO / 'simulation' / 'models'

sys.path.insert(0, str(MODELS / 'raspbot'))
sys.path.insert(0, str(CLASSROOM))
import make_classroom as classroom  # noqa: E402
import make_raspbot as raspbot  # noqa: E402
from nav2_common.launch import RewrittenYaml  # noqa: E402
from raspbot_bringup.fleet_world import fleet_bridge, fleet_world  # noqa: E402
import yaml  # noqa: E402

# 시작 위치 = 대기 구역 (map). 사용자가 Gazebo 에서 뒷벽 쪽으로 옮긴 자리(12-28), r2 는 r1 옆 0.7 m
STARTS = {'r1': (0.0, -3.54, 1.5708), 'r2': (0.7, -3.54, 1.5708)}


def include(path, args):
    return IncludeLaunchDescription(PythonLaunchDescriptionSource(str(path)),
                                    launch_arguments=args.items())


def static_tf(parent, child, robot='', x=0.0, y=0.0, z=0.0, roll=0.0, pitch=0.0, yaw=0.0):
    cr, sr = math.cos(roll / 2), math.sin(roll / 2)
    cp, sp = math.cos(pitch / 2), math.sin(pitch / 2)
    cy, sy = math.cos(yaw / 2), math.sin(yaw / 2)
    return ComposableNode(
        package='tf2_ros', plugin='tf2_ros::StaticTransformBroadcasterNode',
        name='tf_' + child.replace('/', '_'), namespace=robot,
        remappings=[('/tf_static', 'tf_static')],
        parameters=[{'frame_id': parent, 'child_frame_id': child, 'translation.x': float(x),
                     'translation.y': float(y), 'translation.z': float(z),
                     'rotation.x': sr * cp * cy - cr * sp * sy,
                     'rotation.y': cr * sp * cy + sr * cp * sy,
                     'rotation.z': cr * cp * sy - sr * sp * cy,
                     'rotation.w': cr * cp * cy + sr * sp * sy}])


def static_tfs():
    """
    센서·CCTV 고정 위치를 프로세스 하나로 모두 냄.

    ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST 에서는 33번째부터 켜진 프로세스끼리 서로 못 찾음(12-28 실측).
    하나씩 띄우면(8개) 2대 + RViz 만으로 33개라 대시보드·임무 노드가 로봇을 못 찾는다.
    """
    cctv = classroom.CCTV
    tfs = [static_tf('map', 'cctv_link', x=cctv['x'], y=cctv['y'], z=cctv['z'],
                     yaw=cctv['yaw'], pitch=cctv['pitch']),
           static_tf('cctv_link', classroom.CCTV_FRAME, x=0.07,
                     roll=-math.pi / 2, yaw=-math.pi / 2)]
    for name in STARTS:
        tfs += [static_tf('base_link', 'camera_link', name,
                          x=raspbot.CAM_X, z=raspbot.CAM_Z, pitch=raspbot.CAM_PITCH),
                static_tf('camera_link', raspbot.CAM_FRAME, name,
                          roll=-math.pi / 2, yaw=-math.pi / 2),
                static_tf('base_link', f'{name}/base_link/ultrasonic', name,
                          x=raspbot.US_X, z=raspbot.US_Z)]
    return ComposableNodeContainer(package='rclcpp_components', executable='component_container',
                                   name='static_tfs', namespace='', output='screen',
                                   composable_node_descriptions=tfs)


def nav2_params(name, folder):
    """nav2.yaml 에 다른 로봇·사람 지도 층(fleet_layer)을 더한 사본. 1대·실물 설정은 그대로 둠."""
    params = yaml.safe_load((PKG / 'config' / 'nav2.yaml').read_text())
    for costmap in ('local_costmap', 'global_costmap'):
        p = params[costmap][costmap]['ros__parameters']
        p['plugins'].insert(p['plugins'].index('inflation_layer'), 'fleet_layer')
        p['fleet_layer'] = {'plugin': 'nav2_costmap_2d::StaticLayer',
                            'map_topic': f'/{name}/fleet_obstacles',
                            'map_subscribe_transient_local': True}
        p['use_maximum'] = True     # 층 안에 쓰면 무시되고, fleet_layer 의 빈칸이 랙을 지움 (12-28)
    out = folder / f'nav2_{name}.yaml'
    out.write_text(yaml.safe_dump(params))
    return str(out)


def robot(name, folder):
    x, y, yaw = STARTS[name]

    def node(exe, config=None, **extra):
        # 설정 파일 키가 이름 붙은 노드(/r1/…)에도 맞게 씀 (real.launch.py 와 같음)
        params = [RewrittenYaml(source_file=str(PKG / 'config' / f'{config}.yaml'),
                                root_key=name, param_rewrites={}, convert_types=True)
                  ] if config else []
        return Node(package='raspbot_bringup', executable=exe, output='screen',
                    parameters=params + ([extra] if extra else []))

    return GroupAction([
        GroupAction([
            PushRosNamespace(name),
            SetRemap('/tf', 'tf'), SetRemap('/tf_static', 'tf_static'),
            node('safety_monitor', 'safety'),
            node('robot_status'),
            node('battery_sim', 'battery', tf_clock=True, **{
                key: ParameterValue(LaunchConfiguration(arg), value_type=float)
                for key, arg in (('initial_percent', f'{name}_battery'),
                                 ('speed', 'battery_speed'))}),
        ]),
        include(PKG / 'launch' / 'nav.launch.py',
                {'use_sim_time': 'true', 'namespace': name, 'sim_model': name,
                 'nav2_params': nav2_params(name, folder),
                 'start_x': str(x), 'start_y': str(y), 'start_yaw': str(yaw)}),
    ])


def generate_launch_description():
    tmp = Path(tempfile.mkdtemp(prefix='two_robots_'))
    world, bridge = tmp / 'classroom_fleet.sdf', tmp / 'bridge.yaml'
    world.write_text(fleet_world((CLASSROOM / 'classroom.sdf').read_text(), STARTS, MODELS))
    bridge.write_text(yaml.safe_dump(
        fleet_bridge(yaml.safe_load((PKG / 'config' / 'bridge.yaml').read_text()), STARTS)))
    return LaunchDescription([
        # 공유 메모리 통신이 꼬이면 쉬는 노드가 CPU 를 50 % 씩 쓰고 r2 가 위치를 못 받음(12-28) → UDP.
        # 수신 버퍼도 키움: 기본 크기로는 노드끼리 찾는 메시지가 버려져 한 로봇이 안 움직임(12-28)
        SetEnvironmentVariable('FASTRTPS_DEFAULT_PROFILES_FILE',
                               str(PKG / 'config' / 'fastdds_udp.xml')),
        DeclareLaunchArgument('gui', default_value='true', description='Gazebo 창을 띄울지'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('r1_battery', default_value='100.0', description='r1 시작 배터리 %'),
        DeclareLaunchArgument('r2_battery', default_value='100.0', description='r2 시작 배터리 %'),
        DeclareLaunchArgument('battery_speed', default_value='1.0',
                              description='배터리가 닳고 차는 배속'),
        include(Path(get_package_share_directory('ros_gz_sim')) / 'launch' / 'gz_sim.launch.py',
                {'gz_args': f'-r -s --headless-rendering {world}', 'on_exit_shutdown': 'true'}),
        # 창은 따로 띄움: WSL 화면 프로그램(weston)이 죽어도(12-28) 시뮬은 계속되고 창만 다시 뜸.
        # 창을 닫아도 다시 뜨므로 끝낼 때는 Ctrl+C
        ExecuteProcess(cmd=['gz', 'sim', '-g'], respawn=True, respawn_delay=3.0, output='log',
                       condition=IfCondition(LaunchConfiguration('gui'))),
        Node(package='ros_gz_bridge', executable='parameter_bridge', output='screen',
             parameters=[{'config_file': str(bridge), 'use_sim_time': True}]),
        static_tfs(),
        *(robot(name, tmp) for name in STARTS),
        Node(package='raspbot_bringup', executable='fleet_obstacles', output='screen',
             parameters=[{'robots': list(STARTS),
                          'people': [float(w[k]) for w in classroom.WORKERS for k in 'xy']}]),
        Node(package='raspbot_bringup', executable='fleet_view', output='screen',
             parameters=[{'robots': list(STARTS)}]),
        Node(package='rviz2', executable='rviz2', output='log',
             arguments=['-d', str(PKG / 'rviz' / 'two_robots.rviz')],
             remappings=[('/tf', '/r1/tf'), ('/tf_static', '/r1/tf_static')],
             condition=IfCondition(LaunchConfiguration('rviz'))),
    ])
