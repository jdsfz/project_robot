"""
시뮬 전용: 라즈봇 받침판에 작은 안전모를 싣고(load) 내린다(unload).

사용: ros2 run raspbot_bringup sim_helmet load      # 보관함에서 사람이 올려 준 것처럼 받침판 위에 붙임
      ros2 run raspbot_bringup sim_helmet unload    # 작업자에게 건넨 것처럼 떼서 치움

- 처음 load 때 안전모 모델(carried_helmet)을 받침판 위에 만들면 라즈봇의 DetachableJoint 가 붙인다.
  그 뒤로는 같은 모델을 받침판 위로 옮기고 attach 토픽으로 다시 붙인다 (모델을 지우면 플러그인이 못 찾음).
- unload 는 detach 뒤 방 밖(PARK)으로 옮긴다. 작업자를 착용 모델로 바꾸는 것은 B 도구 tools/demo_front/swap.py.
- 크기는 실물의 0.3배(약 10 x 7 x 4 cm). 받침판 크기는 make_raspbot.py 의 TRAY.
- GZ_PARTITION 은 시뮬을 띄운 터미널과 같아야 한다.
"""
import math
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import threading
import time

from ament_index_python.packages import get_package_prefix

REPO = Path(get_package_prefix('raspbot_bringup')).parents[1]
sys.path.insert(0, str(REPO / 'simulation' / 'models' / 'raspbot'))
import make_raspbot as rb  # noqa: E402

WORLD = 'classroom'
ROBOT = 'raspbot'                # 1대 월드의 로봇 모델 이름
SCALE = 0.3
LIFT = 0.014 * SCALE + 0.001     # 메시 바닥이 원점보다 1.4 cm 아래라 그만큼 올림
PARK = (20.0, 20.0, 0.0)         # 내린 안전모를 치워 두는 곳 (방 밖)
MESH = REPO / 'simulation' / 'models' / 'hardhat' / 'hardhat.obj'


def names(robot):
    """로봇의 (안전모 모델, 붙이기 토픽, 떼기 토픽). 2대 월드(fleet_world.py)에서는 로봇마다 다름."""
    if robot == ROBOT:
        return rb.HELMET_MODEL, rb.HELMET_ATTACH, rb.HELMET_DETACH
    return (f'{rb.HELMET_MODEL}_{robot}', rb.HELMET_ATTACH.replace(ROBOT, robot),
            rb.HELMET_DETACH.replace(ROBOT, robot))


def helmet_sdf(model):
    # 중력·충돌 없음: 로봇 주행에 영향을 주지 않고, 떼어 놓아도 그 자리에 떠 있음
    return f"""<sdf version="1.9"><model name="{model}"><link name="link">
  <gravity>false</gravity>
  <inertial><mass>0.01</mass><inertia><ixx>1e-6</ixx><iyy>1e-6</iyy><izz>1e-6</izz></inertia></inertial>
  <visual name="v"><geometry><mesh><uri>file://{MESH}</uri>
    <scale>{SCALE} {SCALE} {SCALE}</scale></mesh></geometry>
    <material><ambient>1 0.75 0 1</ambient><diffuse>1 0.75 0 1</diffuse></material></visual>
</link></model></sdf>"""


def tray_pose(robot):
    """로봇 (x, y, z, yaw) → 받침판 위 안전모 자리 (x, y, z, yaw). 평평한 바닥이라 기울기는 0으로 봄."""
    x, y, z, yaw = robot
    tx = rb.TRAY['x']
    return (x + tx * math.cos(yaw), y + tx * math.sin(yaw), z + rb.TRAY['z'] + LIFT, yaw)


class Gz:
    def __init__(self):
        from gz.msgs10.pose_v_pb2 import Pose_V
        from gz.transport13 import Node
        self.sub = Node()
        self.poses, self.got = {}, threading.Event()
        self.sub.subscribe(Pose_V, f'/world/{WORLD}/pose/info', self.on_poses)

    def on_poses(self, msg):
        self.poses = {p.name: p for p in msg.pose}
        self.got.set()

    def pose(self, name):
        self.got.clear()
        if not self.got.wait(5):
            raise RuntimeError('Gazebo 위치 정보가 안 옴 (GZ_PARTITION 확인)')
        p = self.poses.get(name)
        if p is None:
            return None
        q = p.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        return p.position.x, p.position.y, p.position.z, yaw

    # 요청·발행은 gz 명령으로 (파이썬 gz Node 로 구독하며 요청하면 메시지 등록 충돌로 실패, 12-21 확인)
    def call(self, service, reqtype, req):
        out = subprocess.run(
            ['gz', 'service', '-s', f'/world/{WORLD}/{service}', '--reqtype', reqtype,
             '--reptype', 'gz.msgs.Boolean', '--timeout', '3000', '--req', req],
            capture_output=True, text=True, timeout=10).stdout
        if 'true' not in out:
            raise RuntimeError(f'Gazebo {service} 실패: {out!r}')

    def set_pose(self, name, x, y, z, yaw):
        self.call('set_pose', 'gz.msgs.Pose', f'name: "{name}" {pose_text(x, y, z, yaw)}')

    def create(self, sdf, x, y, z, yaw):
        with tempfile.NamedTemporaryFile('w', suffix='.sdf', delete=False) as f:
            f.write(sdf)
        try:
            self.call('create/blocking', 'gz.msgs.EntityFactory',   # 다 만든 뒤 답함 → 파일 지워도 됨
                      f'sdf_filename: "{f.name}" pose: {{{pose_text(x, y, z, yaw)}}}')
        finally:
            os.unlink(f.name)

    def send(self, topic):
        subprocess.run(['gz', 'topic', '-t', topic, '-m', 'gz.msgs.Empty', '-p', ''],
                       check=True, timeout=10)


def pose_text(x, y, z, yaw):
    return (f'position: {{x: {x}, y: {y}, z: {z}}} '
            f'orientation: {{z: {math.sin(yaw / 2)}, w: {math.cos(yaw / 2)}}}')


def load(gz, robot=ROBOT):
    model, attach, _ = names(robot)
    pose = gz.pose(robot)
    if pose is None:
        raise RuntimeError(f'{robot} 모델이 없음')
    x, y, z, yaw = tray_pose(pose)
    if gz.pose(model) is None:
        gz.create(helmet_sdf(model), x, y, z, yaw)   # 처음: 만들면 플러그인이 스스로 붙임
        time.sleep(0.5)
    else:
        gz.set_pose(model, x, y, z, yaw)
        time.sleep(0.3)
    for _ in range(3):          # 한 번은 놓칠 수 있음. 이미 붙어 있으면 플러그인이 무시함
        gz.send(attach)
        time.sleep(0.3)


def unload(gz, robot=ROBOT):
    model, _, detach = names(robot)
    if gz.pose(model) is None:
        raise RuntimeError('실린 안전모가 없음')
    # gz topic -p 는 한 번만 내서 플러그인이 놓칠 수 있음 (12-21: 1회 보냄 → 안 떨어짐) → 떨어질 때까지 다시
    for _ in range(5):
        gz.send(detach)
        time.sleep(0.5)
        gz.set_pose(model, *PARK, 0.0)   # 붙어 있으면 옮겨지지 않음
        time.sleep(0.5)
        h = gz.pose(model)
        if math.dist(h[:2], PARK[:2]) < 0.5:
            return
    raise RuntimeError('안전모가 떨어지지 않음')


def finish():
    """할 일을 마친 뒤 바로 끝냄. 보통 종료는 그 사이 온 Gazebo 콜백과 겹치면 파이썬이 죽어 실패로 보임 (12-28)."""
    sys.stdout.flush()
    os._exit(0)


def main():
    if sys.argv[1:2] not in (['load'], ['unload']):
        sys.exit(__doc__)
    gz = Gz()
    (load if sys.argv[1] == 'load' else unload)(gz)
    print('안전모 ' + ('실음' if sys.argv[1] == 'load' else '내림'))
    finish()
