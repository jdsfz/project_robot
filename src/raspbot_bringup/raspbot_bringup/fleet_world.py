"""교실 월드의 라즈봇 한 대를 이름·시작 위치가 다른 여러 대로 바꾼 월드와 브리지 설정을 만든다 (ROS 없음)."""
import copy
import xml.etree.ElementTree as ET

MODEL = 'raspbot'
GZ_NS = 'http://gazebosim.org/schema'   # 월드 파일의 gz:expressed_in 속성용
ET.register_namespace('gz', GZ_NS)
# (토픽, ROS 토픽, ROS 형식, Gazebo 형식, 방향). bridge.yaml 과 같은 연결을 로봇마다 하나씩
ROBOT_BRIDGE = [
    ('cmd_vel', 'cmd_vel_safe', 'geometry_msgs/msg/Twist', 'gz.msgs.Twist', 'ROS_TO_GZ'),
    ('odom', 'odom', 'nav_msgs/msg/Odometry', 'gz.msgs.Odometry', 'GZ_TO_ROS'),
    ('ultrasonic', 'ultrasonic', 'sensor_msgs/msg/LaserScan', 'gz.msgs.LaserScan', 'GZ_TO_ROS'),
    ('camera/image_raw', 'camera/image_raw', 'sensor_msgs/msg/Image', 'gz.msgs.Image',
     'GZ_TO_ROS'),
    ('camera/camera_info', 'camera/camera_info', 'sensor_msgs/msg/CameraInfo',
     'gz.msgs.CameraInfo', 'GZ_TO_ROS'),
]
# shortcut: 1 ms 로는 이 PC 에서 실시간의 0.3~0.4배(12-28) → 4 ms. 접촉 힘을 정밀하게 볼 때는 1 ms 로
PHYSICS_STEP = '0.004'
SHARED_TOPICS = ('/clock', '/cctv/image_raw', '/cctv/camera_info')


def fleet_world(sdf, starts, models_dir):
    """
    월드 글(sdf)의 라즈봇을 starts={이름: (x, y, yaw)} 로봇들로 바꾼 글을 돌려줌.

    토픽은 /<이름>/… 으로 나누고, 라이다(SLAM 지도 작성용)는 부하를 줄이려고 뺀다.
    """
    sdf = sdf.replace('../../models/', f'{models_dir}/')
    root = ET.fromstring(sdf.replace('<sdf ', f'<sdf xmlns:gz="{GZ_NS}" ', 1))
    world = root.find('world')
    world.find('physics/max_step_size').text = PHYSICS_STEP
    base = next(m for m in world.findall('model') if m.get('name') == MODEL)
    world.remove(base)
    standby = next(m for m in world.findall('model') if m.get('name') == 'standby_area')
    world.remove(standby)
    for name, (x, y, yaw) in starts.items():
        model = copy.deepcopy(base)
        model.set('name', name)
        model.find('pose').text = f'{x} {y} 0.01 0 0 {yaw}'
        for link in model.findall('link'):
            for sensor in link.findall("sensor[@name='lidar']"):
                link.remove(sensor)
        for e in model.iter('child_model'):     # 실은 안전모도 로봇마다 따로 (sim_helmet 과 같은 이름)
            e.text = f'{e.text.strip()}_{name}'
        for e in model.iter():
            if e.tag == 'topic' or e.tag.endswith('_topic'):
                e.text = f'/{name}' + e.text.strip().removeprefix(f'/{MODEL}')
        world.append(model)
        area = copy.deepcopy(standby)       # 로봇마다 자기 대기 구역 = 시작 위치 (바닥 초록 표시)
        area.set('name', f'standby_area_{name}')
        area.find('pose').text = f'{x} {y} 0 0 0 {yaw}'
        world.append(area)
    return ET.tostring(root, encoding='unicode')


def fleet_bridge(shared, names):
    """bridge.yaml 목록(shared)에서 로봇과 무관한 것만 남기고 로봇마다 연결을 더함."""
    out = [b for b in shared if b['ros_topic_name'] in SHARED_TOPICS]
    for name in names:
        rows = [(f'/{name}/{gz}', f'/{name}/{ros}', *rest) for gz, ros, *rest in ROBOT_BRIDGE]
        rows.append((f'/model/{name}/tf', f'/{name}/tf', 'tf2_msgs/msg/TFMessage',
                     'gz.msgs.Pose_V', 'GZ_TO_ROS'))
        out += [{'gz_topic_name': g, 'ros_topic_name': r, 'ros_type_name': rt,
                 'gz_type_name': gt, 'direction': d} for g, r, rt, gt, d in rows]
    return out
