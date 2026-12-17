"""
Isolated rehearsal: fake B (optional), mock A and the C mission node. Nothing moves.

demo_clock:=true makes mock A publish a private steady clock on /mission_demo/clock and
puts the three nodes on it (use_sim_time, /clock remapped). It never touches the global
/clock. The default false keeps normal ROS time for an external B.

demo_approve_once takes effect only with use_fake_b:=true. With an external B the
mission waits for /mission_demo/approve.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo
from launch.conditions import IfCondition
from launch.substitutions import AndSubstitution, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    use_fake_b = LaunchConfiguration('use_fake_b')
    travel_sec = LaunchConfiguration('travel_sec')
    db_path = LaunchConfiguration('db_path')
    approve_once = AndSubstitution(use_fake_b, LaunchConfiguration('demo_approve_once'))
    boolean = ['true', 'false']
    demo_clock = LaunchConfiguration('demo_clock')
    clock = ParameterValue(demo_clock, value_type=bool)
    clock_remap = [('/clock', '/mission_demo/clock')]
    return LaunchDescription([
        DeclareLaunchArgument('use_fake_b', default_value='true', choices=boolean,
                              description='run the B fake publisher, scenario static'),
        DeclareLaunchArgument('demo_approve_once', default_value='true', choices=boolean,
                              description='approve one mission; ignored without fake B'),
        DeclareLaunchArgument('demo_clock', default_value='false', choices=boolean,
                              description='private steady clock on /mission_demo/clock'),
        DeclareLaunchArgument('travel_sec', default_value='1.0',
                              description='mock A travel time in seconds'),
        DeclareLaunchArgument('db_path', default_value=':memory:',
                              description='mission SQLite path'),
        LogInfo(msg=['mission_demo (mock, no motion): use_fake_b=', use_fake_b,
                     ' demo_approve_once=', approve_once,
                     ' demo_clock=', demo_clock, ' travel_sec=', travel_sec,
                     ' db_path=', db_path]),
        Node(package='robot_perception', executable='fake_observation_publisher',
             output='screen', condition=IfCondition(use_fake_b),
             remappings=clock_remap,
             parameters=[{'scenario': 'static', 'use_sim_time': clock}]),
        Node(package='robot_mission', executable='mock_a', output='screen',
             remappings=clock_remap,
             parameters=[{'travel_sec': ParameterValue(travel_sec, value_type=float),
                          'publish_clock': clock, 'use_sim_time': clock}]),
        Node(package='robot_mission', executable='mission_node', output='screen',
             remappings=clock_remap,
             parameters=[{
                 'demo_approve_once': ParameterValue(approve_once, value_type=bool),
                 'use_sim_time': clock,
                 'db_path': ParameterValue(db_path, value_type=str),
             }]),
    ])
