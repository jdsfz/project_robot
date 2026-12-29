from glob import glob

from setuptools import find_packages, setup

package_name = 'raspbot_bringup'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/config', glob('config/*.yaml') + glob('config/*.xml')),
        ('share/' + package_name + '/maps', glob('maps/*')),
        ('share/' + package_name + '/rviz', glob('rviz/*.rviz')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='jiyjjy',
    maintainer_email='applekiwiwi4@gmail.com',
    description='A 파트: 라즈봇 실행 구성, 안전 계층, 주행',
    license='TODO: License declaration',
    extras_require={'test': ['pytest']},
    entry_points={
        'console_scripts': [
            'safety_monitor = raspbot_bringup.safety_monitor:main',
            'add_zones = raspbot_bringup.add_zones:main',
            'robot_status = raspbot_bringup.robot_status:main',
            'battery_sim = raspbot_bringup.battery_sim:main',
            'raspbot_driver = raspbot_bringup.raspbot_driver:main',
            'mission_watchdog = raspbot_bringup.mission_watchdog:main',
            'estop_key = raspbot_bringup.estop_key:main',
            'sim_truth_localizer = raspbot_bringup.sim_truth_localizer:main',
            'sim_helmet = raspbot_bringup.sim_helmet:main',
            'stop_test = raspbot_bringup.stop_test:main',
            'fleet_view = raspbot_bringup.fleet_view:main',
            'fleet_obstacles = raspbot_bringup.fleet_obstacles:main',
        ],
    },
)
