from glob import glob

from setuptools import find_packages, setup

package_name = 'robot_mission'

setup(
    name=package_name,
    version='0.0.1',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
        ('share/' + package_name + '/config', ['config/devices.json']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='sub',
    maintainer_email='jdsfz@naver.com',
    description='C 파트 임무·운영 (관측 수신·분류, B confirmed_state 확인을 포함한 고정 인계점·추종 모의 임무)',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'device_agent = robot_mission.device_monitor:agent_main',
            'device_monitor = robot_mission.device_monitor:monitor_main',
            'observation_reader = robot_mission.observation_reader:main',
            'mission_node = robot_mission.mission_node:main',
            'mock_a = robot_mission.mock_a:main',
            'performance_monitor = robot_mission.performance_monitor:main',
            'telemetry_server = robot_mission.telemetry_server:main',
        ],
    },
)
