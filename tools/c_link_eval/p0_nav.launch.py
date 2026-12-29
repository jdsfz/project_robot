"""Run the existing navigation stack behind the simulated chassis link."""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import GroupAction, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import SetRemap
from robot_mission.onboard_control import ros_local_only


def generate_launch_description():
    if not ros_local_only(os.environ):
        raise RuntimeError('P0 requires localhost discovery')
    path = os.path.join(get_package_share_directory('raspbot_bringup'), 'launch', 'nav.launch.py')
    return LaunchDescription([GroupAction([
        SetRemap(src='cmd_vel_smoothed', dst='/p0/nav_cmd_vel'),
        SetRemap(src='odom', dst='/p0/odom'),
        SetRemap(src='/ultrasonic', dst='/p0/ultrasonic'),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(path), launch_arguments={
            'start_x': '-1.6', 'start_y': '2.9', 'start_yaw': '0.0',
            'sim_truth_loc': 'false' if os.getenv('P2_FIXED_ODOM') == '1' else 'true',
            'mission_watchdog': 'true'}.items())
    ])])
