"""C integration only. No hardware driver, Gazebo server, test controller or D copy."""
# 실물 드라이버 없이 C 통합을 진단하려고 시험 상대편(peer) 구성을 따로 둔다.
# 이 실행 구성은 Gazebo 통합 진단용이며, Sync 01(CCTV 제외)은 battery_parameters() 값만 빌려 쓴다.
import math
import os
import sys
from pathlib import Path
import runpy

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, GroupAction, IncludeLaunchDescription,
                            OpaqueFunction, Shutdown)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from robot_mission.onboard_control import ros_local_only
import yaml

ROOT = Path(__file__).resolve().parents[2]


BATTERY_SOURCE = 'https://mobile-industrial-robots.com/products/robots/mir250/specifications'


def battery_parameters():
    """Linear percentage points per simulated minute from MiR250 maximum runtimes."""
    return dict(tf_clock=True, initial_percent=100.0, speed=1.0,
                move_drain_per_min=100.0 / (13 * 60),
                idle_drain_per_min=100.0 / (22 * 60))


def frames():
    # Use A's classroom/model geometry without starting sim.launch.py on the Pi.
    model = runpy.run_path(str(ROOT/'simulation/models/raspbot/make_raspbot.py'))
    room = runpy.run_path(str(ROOT/'simulation/examples/classroom/make_classroom.py'))
    cctv = room['CCTV']

    def tf(parent, child, **pose):
        values = [s for key, value in pose.items() for s in ('--' + key, str(value))]
        return Node(package='tf2_ros', executable='static_transform_publisher',
                    arguments=[*values, '--frame-id', parent, '--child-frame-id', child])

    optical = dict(roll=-math.pi/2, yaw=-math.pi/2)
    return [
        tf('base_link', 'camera_link', x=model['CAM_X'], z=model['CAM_Z'],
           pitch=model['CAM_PITCH']),
        tf('camera_link', model['CAM_FRAME'], **optical),
        tf('base_link', 'raspbot/base_link/ultrasonic', x=model['US_X'], z=model['US_Z']),
        tf('base_link', 'raspbot/base_link/lidar', x=model['LIDAR_X'], z=model['LIDAR_Z']),
        tf('map', 'cctv_link', **{k: cctv[k] for k in ('x', 'y', 'z', 'yaw', 'pitch')}),
        tf('cctv_link', room['CCTV_FRAME'], x=.07, **optical)]


def camera_profile(profile, name):
    """Apply the trial load only to the chassis camera. Keep the fixed CCTV at 640."""
    stage = profile.get('headless_stage')
    if stage is not None and (type(stage) is not int or stage not in (1, 2, 3)):
        raise ValueError('invalid headless stage')
    detectors = profile['perception_node']['ros__parameters']['recognition']
    params = {'recognition': detectors}
    if stage is not None:
        chassis = name == 'perception_node'
        params['publish_rate_hz'] = 2.0 if chassis and stage == 1 else 5.0
        if chassis and detectors['ppe_detector']['backend'] == 'yolo':
            ppe = dict(detectors['ppe_detector'], input_width=416, input_height=320,
                       weights='~/ppe_runs/pi/helmet_416x320_ncnn_model')
            params['recognition'] = dict(detectors, ppe_detector=ppe)
    return params


def stack(context):
    def get(name):
        return LaunchConfiguration(name).perform(context)

    domain = get('sim_domain')
    if (not ros_local_only(os.environ) or os.getenv('ROS_DOMAIN_ID') != domain
            or int(domain) in (0, 40)):
        raise ValueError('select a dedicated localhost simulation domain')
    mission = Path(get('mission_file')).resolve(strict=True)
    config = yaml.safe_load(mission.read_text())['/**']['ros__parameters']
    if config['env'] != 'gazebo' or config.get('p0_enabled') or config.get('demo_approve_once'):
        raise ValueError('expected a Gazebo mission without fake approval or P0')
    if get('no_d') == 'true' and get('ctm2_port'):
        raise ValueError('no_d excludes CTM2')
    x, y, yaw = config['point_base']
    a = Path(get_package_share_directory('raspbot_bringup'))
    b = Path(get_package_share_directory('robot_perception'))
    profile = yaml.safe_load(Path(get('recognition_file')).read_text())
    def camera(name, config_name):
        return Node(package='robot_perception', executable='perception_node', name=name,
                    parameters=[str(b/'config'/config_name), camera_profile(profile, name),
                                {'use_sim_time': True, 'recognition.enabled': True,
                                 'timing_log': True}],
                    output='screen', on_exit=Shutdown(reason=name + ' stopped'))

    def include(path, **args):
        return GroupAction([IncludeLaunchDescription(PythonLaunchDescriptionSource(str(path)),
                                                     launch_arguments=args.items())])

    actions = [
        *frames(),
        Node(package='raspbot_bringup', executable='safety_monitor',
             parameters=[str(a/'config/safety.yaml')], on_exit=Shutdown(reason='safety stopped')),
        Node(package='raspbot_bringup', executable='robot_status',
             on_exit=Shutdown(reason='status stopped')),
        include(a/'launch/nav.launch.py', use_sim_time='true', sim_truth_loc='false',
                start_x=str(x), start_y=str(y), start_yaw=str(yaw)),
        camera('perception_node', 'perception.yaml'),
        camera('cctv_perception_node', 'perception_cctv.yaml'),
        include(ROOT/'src/robot_mission/launch/mission.launch.py', env='gazebo',
                params_file=str(mission), gazebo_pi='true', use_sim_time='true',
                d_tcp_enable='false' if get('no_d') == 'true' else 'auto',
                use_fake_b='false', demo_approve_once='false')]
    if get('sim_battery') == 'true':
        battery_profile = battery_parameters()
        print(f'[simulated battery] MiR250 max payload 13h, standby 22h, '
              f'drain in percentage points/min {battery_profile} source={BATTERY_SOURCE}',
              file=sys.stderr, flush=True)
        # Only this process loads the repository simulator. Installed A drivers stay untouched.
        simulator = (ROOT/'src/raspbot_bringup/raspbot_bringup/battery_sim.py').resolve(strict=True)
        params = (ROOT/'src/raspbot_bringup/config/battery.yaml').resolve(strict=True)
        actions.append(Node(executable=sys.executable,
                            arguments=['-c', "import runpy,sys; runpy.run_path(sys.argv.pop(1))['main']()",
                                       str(simulator)],
                            parameters=[str(params), battery_profile],
                            on_exit=Shutdown(reason='simulation battery stopped')))
    if get('ctm2_port'):
        port = int(get('ctm2_port'))
        if not 1 <= port <= 65535:
            raise ValueError('invalid CTM2 port')
        actions.append(Node(package='robot_mission', executable='telemetry_server',
                            parameters=[{'camera_transport': 'compressed'}],
                            additional_env={'C_TELEMETRY_VERSION': '2', 'C_TELEMETRY_ROBOTS': 'r1',
                                            'C_TELEMETRY_PORT': str(port)},
                            on_exit=Shutdown(reason='CTM2 stopped')))
    return actions


def generate_launch_description():
    return LaunchDescription([DeclareLaunchArgument('sim_domain'),
                              DeclareLaunchArgument('mission_file'),
                              DeclareLaunchArgument('recognition_file'),
                              DeclareLaunchArgument('no_d', default_value='false',
                                                    choices=['true', 'false']),
                              DeclareLaunchArgument('sim_battery', default_value='false',
                                                    choices=['false', 'true']),
                              DeclareLaunchArgument('ctm2_port', default_value=''),
                              OpaqueFunction(function=stack)])
