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
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='sub',
    maintainer_email='jdsfz@naver.com',
    description='C 파트 임무·운영 (2일차: B 관측 읽기 전용 수신·분류)',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'observation_reader = robot_mission.observation_reader:main',
        ],
    },
)
