#!/usr/bin/env python3
"""라즈봇 V2 Gazebo 모델 생성기.

위쪽 [설정] 숫자만 고치고 다시 실행하면 같은 폴더의 model.sdf 가 새로 만들어진다.
  만들기:  python3 make_raspbot.py
치수 출처: docs/parts/A_로봇기반_주행/라즈봇_V2_치수표.md
겉모양: Yahboom 공식 3D 파일(Raspbot-V2.STEP)을 step_to_meshes.py 로 바꾼 meshes/*.glb 를 그대로 쓴다.
       충돌 모양은 같은 CAD 에서 잰 상자 4개 + 바퀴 공(sphere) 4개로 단순화한다.

좌표 약속 (ROS 규약, base_link = 로봇 중심 바닥면)
  x : 로봇 앞(+)   y : 로봇 왼쪽(+)   z : 위(+)   단위 m, kg
구동: Gazebo 메카넘 플러그인. /cmd_vel 의 linear.x(앞뒤), linear.y(좌우), angular.z(회전)를 받는다.
"""
import math
import os

# ============================== [설정] ==============================
# 1. 바퀴 (공식 CAD 에서 잰 값. step_to_meshes.py 출력과 같아야 메시와 관절 위치가 맞는다)
WHEEL_R = 0.03024        # 바퀴 반지름: CAD 60.5 mm 지름 (실측 60 mm)
WHEEL_W = 0.030          # 바퀴 폭: 30 mm 실측
WHEELBASE = 0.11653      # 앞뒤 바퀴 중심 거리: CAD 116.53 mm (도면 117.20 mm)
TRACK = 0.13255          # 좌우 바퀴 중심 거리: CAD 132.55 mm (전체 폭 165.83 은 도면과 같음)
WHEEL_MASS = 0.04        # 바퀴 1개 무게 (미측정, 추정)

# 2. 차체 (base_link 원점 = 네 바퀴 중심의 가운데, 바닥 높이)
TOTAL_MASS = 0.885       # 전체 무게 885 g 실측 (Pi·배터리 포함)
# 충돌 상자 (CAD 에서 잰 범위): 이름, x 뒤..앞, y 반폭, z 아래..위  [m]
COLLISION_BOXES = [
    ("base_plate", -0.0880, 0.1055, 0.0455, 0.012, 0.045),  # 아래 판·모터 (바닥에서 12 mm 띄움)
    ("middle", -0.0723, 0.0750, 0.0420, 0.045, 0.095),      # 초음파 상자·위 판
    ("rear_top", -0.0520, 0.0280, 0.0420, 0.095, 0.1321),   # 뒤쪽 위 덮개
    ("camera_head", 0.0590, 0.1151, 0.0290, 0.075, 0.1274), # 카메라 짐벌
]

# 2-1. 안전모 받침판 (시뮬 전용, 12-21): 차체 뒤쪽 위에 얇은 판. 보관함에서 사람이 작은 안전모를 올려 줌.
#      안전모는 raspbot_bringup sim_helmet 이 받침판 위에 놓고 아래 DetachableJoint 로 붙였다 뗌.
#      x, z = 판 가운데 (base_link 기준), z 는 판 윗면. 라이다(0.15 m)보다 아래이고 라이다와 0.12 m 안이라 스캔에 안 찍힘.
TRAY = dict(x=-0.065, z=0.135, w=0.10, d=0.09, t=0.003)
HELMET_MODEL = "carried_helmet"          # sim_helmet 이 만드는 안전모 모델 이름
HELMET_ATTACH = "/raspbot/helmet/attach"
HELMET_DETACH = "/raspbot/helmet/detach"

# 3. 카메라 (CAD: 렌즈 앞면, 지름 14 mm 렌즈 가운데. 짐벌 정면 상태)
CAM_X = 0.1151           # base_link → 렌즈 앞면 (CAD)
CAM_Z = 0.1016           # 바닥 → 렌즈 가운데 높이 (CAD)
CAM_PITCH = -math.radians(20)  # 위로 20도 (pitch 는 음수가 위). 실물 tilt 49(B 실측 12-21), 협업요청 A-1 #4
CAM_FRAME = "camera_optical_frame"  # 영상 frame_id (z 앞, x 오른쪽, y 아래). TF 는 sim.launch.py
CAM_HFOV = 1.047         # 가로 화각 rad (60도, 임시)
CAM_W, CAM_H = 640, 480  # 시뮬레이션 해상도
CAM_RATE = 15            # 초당 프레임

# 4. 초음파 센서 (CAD: 눈 2개 앞면 가운데). 거리 2 cm ~ 4 m, 좌우 약 15도
US_X = 0.0795            # base_link → 센서 앞면 (CAD)
US_Z = 0.0610            # 바닥 → 센서 가운데 높이 (CAD)
US_MIN, US_MAX = 0.02, 4.0
US_FOV = 0.26            # 좌우 화각 rad (약 15도)
US_RATE = 10
# 가상 라이다 (시뮬 전용, 실물에는 없음): SLAM 지도 작성용
LIDAR_X, LIDAR_Z = -0.012, 0.150   # 차체 뒤쪽 윗면 위 (몸체에 가리지 않게)
LIDAR_MIN, LIDAR_MAX = 0.12, 8.0   # 최소 거리를 차체보다 길게 → 자기 몸이 안 찍힘
LIDAR_SAMPLES = 360                # 1도에 1개, 360도
LIDAR_RATE = 10
LIDAR_TOPIC = "/scan"

# 5. 토픽 (Gazebo 쪽 이름. ROS 로 쓰려면 ros_gz_bridge 로 연결)
CMD_TOPIC = "/cmd_vel"
ODOM_TOPIC = "/odom"
CAM_TOPIC = "/camera/image_raw"
US_TOPIC = "/ultrasonic"

# 6. 메시 (step_to_meshes.py 가 만든 파일, 이 폴더 기준 상대 경로)
MESH_DIR = "meshes"
# ============================ [설정 끝] ============================


def box_inertia(m, x, y, z):
    return (m * (y * y + z * z) / 12, m * (x * x + z * z) / 12, m * (x * x + y * y) / 12)


def inertial(m, ixx, iyy, izz, pose="0 0 0 0 0 0"):
    return f"""
        <inertial><pose>{pose}</pose><mass>{m:.4f}</mass>
          <inertia><ixx>{ixx:.3e}</ixx><ixy>0</ixy><ixz>0</ixz><iyy>{iyy:.3e}</iyy><iyz>0</iyz><izz>{izz:.3e}</izz></inertia>
        </inertial>"""


def mesh_visual(name, file, pose="0 0 0 0 0 0"):
    return f"""
        <visual name="{name}"><pose>{pose}</pose><geometry><mesh><uri>{MESH_DIR}/{file}</uri></mesh></geometry></visual>"""


def box_collision(name, x0, x1, hy, z0, z1):
    return f"""
        <collision name="{name}"><pose>{(x0 + x1) / 2:.4f} 0 {(z0 + z1) / 2:.4f} 0 0 0</pose>
          <geometry><box><size>{x1 - x0:.4f} {2 * hy:.4f} {z1 - z0:.4f}</size></box></geometry></collision>"""


def wheel(name, x, y, fdir):
    """메카넘 바퀴. 충돌 모양은 공(sphere) + 한 방향 마찰(fdir1)로 롤러를 흉내낸다 (Gazebo 공식 예제 방식)."""
    m = WHEEL_MASS
    i_xy = m * (3 * WHEEL_R ** 2 + WHEEL_W ** 2) / 12
    i_z = m * WHEEL_R ** 2 / 2
    return f"""
      <link name="{name}">
        <pose>{x:.4f} {y:.4f} {WHEEL_R:.4f} -1.5707963 0 0</pose>{inertial(m, i_xy, i_xy, i_z)}
{mesh_visual("v", name + ".glb", "0 0 0 1.5707963 0 0")}
        <collision name="c"><geometry><sphere><radius>{WHEEL_R}</radius></sphere></geometry>
          <surface><friction><ode><mu>1.0</mu><mu2>0.0</mu2><fdir1 gz:expressed_in="base_link">{fdir}</fdir1></ode></friction></surface>
        </collision>
      </link>
      <joint name="{name}_joint" type="revolute">
        <parent>base_link</parent><child>{name}</child>
        <axis><xyz>0 0 1</xyz><limit><lower>-1e16</lower><upper>1e16</upper></limit></axis>
      </joint>"""


def build():
    lx, ly = WHEELBASE / 2, TRACK / 2
    body_m = TOTAL_MASS - 4 * WHEEL_MASS
    # 관성: 충돌 상자 전체를 감싸는 상자 하나로 근사
    x0 = min(bx[1] for bx in COLLISION_BOXES)
    x1 = max(bx[2] for bx in COLLISION_BOXES)
    z0 = min(bx[4] for bx in COLLISION_BOXES)
    z1 = max(bx[5] for bx in COLLISION_BOXES)
    hy = max(bx[3] for bx in COLLISION_BOXES)
    ixx, iyy, izz = box_inertia(body_m, x1 - x0, 2 * hy, z1 - z0)
    body_pose = f"{(x0 + x1) / 2:.4f} 0 {(z0 + z1) / 2:.4f} 0 0 0"

    body = mesh_visual("body", "chassis.glb")
    for bx in COLLISION_BOXES:
        body += box_collision(*bx)
    tr = TRAY
    tray_pose = f"{tr['x']:.4f} 0 {tr['z'] - tr['t'] / 2:.4f} 0 0 0"
    tray_size = f"{tr['w']} {tr['d']} {tr['t']}"
    body += f"""
        <visual name="tray"><pose>{tray_pose}</pose><geometry><box><size>{tray_size}</size></box></geometry>
          <material><ambient>0.6 0.6 0.62 1</ambient><diffuse>0.6 0.6 0.62 1</diffuse><specular>0.8 0.8 0.8 1</specular></material></visual>"""

    sensors = f"""
        <sensor name="camera" type="camera">
          <pose>{CAM_X:.4f} 0 {CAM_Z:.4f} 0 {CAM_PITCH:.6f} 0</pose>
          <gz_frame_id>{CAM_FRAME}</gz_frame_id>
          <always_on>true</always_on><update_rate>{CAM_RATE}</update_rate><visualize>false</visualize>
          <topic>{CAM_TOPIC}</topic>
          <camera><horizontal_fov>{CAM_HFOV}</horizontal_fov>
            <image><width>{CAM_W}</width><height>{CAM_H}</height><format>R8G8B8</format></image>
            <clip><near>0.02</near><far>20</far></clip>
          </camera>
        </sensor>
        <sensor name="ultrasonic" type="gpu_lidar">
          <pose>{US_X:.4f} 0 {US_Z:.4f} 0 0 0</pose>
          <always_on>true</always_on><update_rate>{US_RATE}</update_rate><visualize>true</visualize>
          <topic>{US_TOPIC}</topic>
          <lidar>
            <scan><horizontal><samples>5</samples><resolution>1</resolution>
              <min_angle>{-US_FOV / 2:.3f}</min_angle><max_angle>{US_FOV / 2:.3f}</max_angle></horizontal>
              <vertical><samples>1</samples><resolution>1</resolution><min_angle>0</min_angle><max_angle>0</max_angle></vertical>
            </scan>
            <range><min>{US_MIN}</min><max>{US_MAX}</max><resolution>0.01</resolution></range>
          </lidar>
        </sensor>        <sensor name="lidar" type="gpu_lidar">
          <pose>{LIDAR_X:.4f} 0 {LIDAR_Z:.4f} 0 0 0</pose>
          <always_on>true</always_on><update_rate>{LIDAR_RATE}</update_rate><visualize>false</visualize>
          <topic>{LIDAR_TOPIC}</topic>
          <lidar>
            <scan><horizontal><samples>{LIDAR_SAMPLES}</samples><resolution>1</resolution>
              <min_angle>-3.14159</min_angle><max_angle>3.14159</max_angle></horizontal>
              <vertical><samples>1</samples><resolution>1</resolution><min_angle>0</min_angle><max_angle>0</max_angle></vertical>
            </scan>
            <range><min>{LIDAR_MIN}</min><max>{LIDAR_MAX}</max><resolution>0.01</resolution></range>
          </lidar>
        </sensor>
"""

    wheels = (wheel("front_left_wheel", lx, ly, "1 -1 0")
              + wheel("front_right_wheel", lx, -ly, "1 1 0")
              + wheel("rear_left_wheel", -lx, ly, "1 1 0")
              + wheel("rear_right_wheel", -lx, -ly, "1 -1 0"))

    sdf = f"""<?xml version="1.0"?>
<!-- make_raspbot.py 로 자동 생성된 파일. 직접 고치지 말고 make_raspbot.py 를 고친 뒤 다시 실행하세요. -->
<sdf version="1.9">
  <model name="raspbot">
    <link name="base_link">{inertial(body_m, ixx, iyy, izz, body_pose)}{body}{sensors}
    </link>{wheels}

    <plugin filename="gz-sim-mecanum-drive-system" name="gz::sim::systems::MecanumDrive">
      <front_left_joint>front_left_wheel_joint</front_left_joint>
      <front_right_joint>front_right_wheel_joint</front_right_joint>
      <back_left_joint>rear_left_wheel_joint</back_left_joint>
      <back_right_joint>rear_right_wheel_joint</back_right_joint>
      <wheel_separation>{TRACK}</wheel_separation>
      <wheelbase>{WHEELBASE}</wheelbase>
      <wheel_radius>{WHEEL_R}</wheel_radius>
      <min_acceleration>-1.0</min_acceleration>
      <max_acceleration>1.0</max_acceleration>
      <topic>{CMD_TOPIC}</topic>
      <odom_topic>{ODOM_TOPIC}</odom_topic>
      <frame_id>odom</frame_id>
      <child_frame_id>base_link</child_frame_id>
      <odom_publish_frequency>30</odom_publish_frequency>
    </plugin>
    <plugin filename="gz-sim-joint-state-publisher-system" name="gz::sim::systems::JointStatePublisher"/>
    <plugin filename="gz-sim-detachable-joint-system" name="gz::sim::systems::DetachableJoint">
      <parent_link>base_link</parent_link>
      <child_model>{HELMET_MODEL}</child_model>
      <child_link>link</child_link>
      <attach_topic>{HELMET_ATTACH}</attach_topic>
      <detach_topic>{HELMET_DETACH}</detach_topic>
      <suppress_child_warning>true</suppress_child_warning>
    </plugin>
  </model>
</sdf>
"""
    here = os.path.dirname(os.path.abspath(__file__))
    with open(os.path.join(here, "model.sdf"), "w", encoding="utf-8") as f:
        f.write(sdf)
    with open(os.path.join(here, "model.config"), "w", encoding="utf-8") as f:
        f.write("""<?xml version="1.0"?>
<model>
  <name>raspbot</name>
  <version>0.2</version>
  <sdf version="1.9">model.sdf</sdf>
  <description>Raspbot V2 (메카넘 4륜). 겉모양은 Yahboom 공식 STEP 에서 변환한 메시, 충돌은 상자 단순화. make_raspbot.py 로 생성.</description>
</model>
""")
    print(f"만들었어요: {os.path.join(here, 'model.sdf')}")
    print(f"바퀴 반지름 {WHEEL_R} m, 휠베이스 {WHEELBASE} m, 트레드 {TRACK} m, 무게 {TOTAL_MASS} kg")


if __name__ == "__main__":
    build()
