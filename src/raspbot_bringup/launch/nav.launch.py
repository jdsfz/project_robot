"""
지도 + Nav2 자율 주행 (A-NAV-02·03·04). sim.launch.py 를 먼저 띄운 뒤 실행.

실행: ros2 launch raspbot_bringup nav.launch.py
명령 흐름: Nav2 → /cmd_vel → safety_monitor → /cmd_vel_safe → 로봇
"""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node, PushRosNamespace, SetRemap
from launch_ros.parameter_descriptions import ParameterValue
from nav2_common.launch import RewrittenYaml

PKG = Path(get_package_share_directory('raspbot_bringup'))
BT_XML = str(PKG / 'config' / 'navigate_to_pose.xml')  # 회복 횟수만 줄인 기본 트리
NAV_NODES = ['map_server', 'planner_server', 'controller_server', 'behavior_server',
             'velocity_smoother', 'bt_navigator']


def params_of(name, rewrites=None, source=None):
    """config/<name>.yaml 을 이름 붙은 노드(/r1/…)에도 맞게 씀 (파일 키만으로는 안 맞음)."""
    return RewrittenYaml(source_file=source or str(PKG / 'config' / f'{name}.yaml'),
                         root_key=LaunchConfiguration('namespace'),
                         param_rewrites=rewrites or {}, convert_types=True)


def generate_launch_description():
    sim = {'use_sim_time': LaunchConfiguration('use_sim_time')}
    # 장애물 층은 상대 이름을 로봇 이름 아래로 안 붙임(12-24 확인) → 이름이 있으면 /r1/ultrasonic 으로 바꿔 넣음
    ns = ["'", LaunchConfiguration('namespace'), "'.strip('/')"]
    ultrasonic = PythonExpression(["'/' + ", *ns, " + '/ultrasonic' if ", *ns,
                                   " else '/ultrasonic'"])
    params = params_of('nav2', {'topic': ultrasonic}, LaunchConfiguration('nav2_params'))

    def nav2(pkg, exe, remap=()):
        return Node(package=pkg, executable=exe, name=exe, output='screen',
                    parameters=[params, sim], remappings=list(remap))

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('namespace', default_value='',
                              description='로봇 이름 (real.launch.py 와 같은 값, D-A2)'),
        DeclareLaunchArgument('nav2_params', default_value=str(PKG / 'config' / 'nav2.yaml')),
        DeclareLaunchArgument('map', default_value=str(PKG / 'maps' / 'classroom.yaml')),
        # 로봇 시작 위치 (make_classroom.py 의 ROBOT). odom 원점 = 시작 위치
        DeclareLaunchArgument('start_x', default_value='0.0'),
        DeclareLaunchArgument('start_y', default_value='-3.2'),
        DeclareLaunchArgument('start_yaw', default_value='1.5708'),
        # C 생존 신호 감시 (T-C-15). C 가 신호를 아직 안 보내므로 기본은 끔
        DeclareLaunchArgument('mission_watchdog', default_value='false'),
        # 시뮬 전용: Gazebo 정답 위치로 map→odom 보정. 기본은 use_sim_time 과 같게 (실물에서는 꺼짐)
        DeclareLaunchArgument('sim_truth_loc', default_value=LaunchConfiguration('use_sim_time')),
        DeclareLaunchArgument('sim_model', default_value='raspbot',
                              description='보정에 쓸 Gazebo 모델 이름 (2대면 r1·r2)'),

        GroupAction([
            PushRosNamespace(LaunchConfiguration('namespace')),
            # 로봇마다 TF 는 /r1/tf. 지도는 모두 같은 /map 하나를 씀 (D 가 /map 을 구독)
            SetRemap('/tf', 'tf'), SetRemap('/tf_static', 'tf_static'), SetRemap('map', '/map'),
            # 시뮬 odom(Gazebo MecanumDrive)은 미끄러짐으로 이동 거리를 ~15 % 크게 셈(12-21 실측) → 보정
            Node(package='raspbot_bringup', executable='sim_truth_localizer', output='screen',
                 parameters=[{k: ParameterValue(LaunchConfiguration(k), value_type=float)
                              for k in ('start_x', 'start_y', 'start_yaw')},
                             {'model': LaunchConfiguration('sim_model')}, sim],
                 condition=IfCondition(LaunchConfiguration('sim_truth_loc'))),
            # shortcut: 보정을 끄면 map→odom 을 시작 위치로 고정. 오차가 쌓임 → 실물은 위치 보정 방법 필요 (실습 09)
            Node(package='tf2_ros', executable='static_transform_publisher',
                 arguments=['--x', LaunchConfiguration('start_x'),
                            '--y', LaunchConfiguration('start_y'),
                            '--yaw', LaunchConfiguration('start_yaw'),
                            '--frame-id', 'map', '--child-frame-id', 'odom'],
                 parameters=[sim],
                 condition=UnlessCondition(LaunchConfiguration('sim_truth_loc'))),
            Node(package='nav2_map_server', executable='map_server', name='map_server',
                 output='screen',
                 parameters=[{'yaml_filename': LaunchConfiguration('map')}, sim]),
            nav2('nav2_planner', 'planner_server'),
            nav2('nav2_controller', 'controller_server', [('cmd_vel', 'cmd_vel_nav')]),
            nav2('nav2_behaviors', 'behavior_server', [('cmd_vel', 'cmd_vel_nav')]),
            nav2('nav2_velocity_smoother', 'velocity_smoother',
                 [('cmd_vel', 'cmd_vel_nav'), ('cmd_vel_smoothed', 'cmd_vel')]),
            Node(package='nav2_bt_navigator', executable='bt_navigator', name='bt_navigator',
                 output='screen',
                 parameters=[params, sim, {'default_nav_to_pose_bt_xml': BT_XML}]),
            Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
                 name='lifecycle_manager_navigation', output='screen',
                 parameters=[{'autostart': True, 'node_names': NAV_NODES}, sim]),
            Node(package='raspbot_bringup', executable='mission_watchdog', output='screen',
                 parameters=[params_of('mission_watchdog')],
                 condition=IfCondition(LaunchConfiguration('mission_watchdog'))),
        ]),
    ])
