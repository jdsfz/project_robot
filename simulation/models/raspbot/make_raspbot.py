#!/usr/bin/env python3
"""라즈봇 V2 Gazebo 모델 생성기.

위쪽 [설정] 숫자만 고치고 다시 실행하면 같은 폴더의 model.sdf 가 새로 만들어진다.
  만들기:  python3 make_raspbot.py
치수 출처: docs/parts/A_로봇기반_주행/라즈봇_V2_치수표.md

좌표 약속 (ROS 규약, base_link = 로봇 중심 바닥면)
  x : 로봇 앞(+)   y : 로봇 왼쪽(+)   z : 위(+)   단위 m, kg
구동: Gazebo 메카넘 플러그인. /cmd_vel 의 linear.x(앞뒤), linear.y(좌우), angular.z(회전)를 받는다.
"""
import math
import os

# ============================== [설정] ==============================
# 1. 바퀴 (실측·도면)
WHEEL_R = 0.030          # 바퀴 반지름: 지름 60 mm 실측
WHEEL_W = 0.030          # 바퀴 폭: 30 mm 실측
WHEELBASE = 0.11720      # 앞뒤 바퀴 중심 거리: 117.20 mm 도면
TRACK = 0.13583          # 좌우 바퀴 중심 거리: 165.83(도면 전체 폭) - 30(바퀴 폭)
WHEEL_MASS = 0.04        # 바퀴 1개 무게 (미측정, 추정)

# 2. 차체 (도면 전체 크기 208.74 x 165.83 x 127.05 mm)
LENGTH = 0.20874         # 전체 길이 (도면)
HEIGHT = 0.12705         # 바닥 ~ 카메라 브래킷 위 (도면)
TOTAL_MASS = 0.885       # 전체 무게 885 g 실측 (Pi·배터리 포함)
BODY_W = 0.100           # 차체 판 폭 (바퀴 사이, 미측정 추정)
BODY_BOTTOM = 0.035      # 바닥 ~ 차체 아랫면 (미측정, 추정)
BODY_TOP = 0.080         # 바닥 ~ 위 판 (미측정, 추정)

# 3. 카메라 (위치 미측정 → 도면 모양 보고 임시 배치)
CAM_BRACKET_W = 0.05114  # 카메라 브래킷 폭 (도면)
CAM_X = 0.070            # 로봇 중심 → 렌즈 앞쪽 거리 (임시)
CAM_Z = 0.105            # 바닥 → 렌즈 높이 (임시)
CAM_HFOV = 1.047         # 가로 화각 rad (60도, 임시)
CAM_W, CAM_H = 640, 480  # 시뮬레이션 해상도
CAM_RATE = 15            # 초당 프레임

# 4. 초음파 센서 (위치 미측정 → 임시 배치). 거리 2 cm ~ 4 m, 좌우 약 15도
US_X = LENGTH / 2 - 0.005  # 로봇 중심 → 센서 앞면 (임시: 앞 끝에서 5 mm 안쪽)
US_Z = 0.045             # 바닥 → 센서 가운데 높이 (임시)
US_MIN, US_MAX = 0.02, 4.0
US_FOV = 0.26            # 좌우 화각 rad (약 15도)
US_RATE = 10

# 5. 토픽 (Gazebo 쪽 이름. ROS 로 쓰려면 ros_gz_bridge 로 연결)
CMD_TOPIC = "/cmd_vel"
ODOM_TOPIC = "/odom"
CAM_TOPIC = "/camera/image_raw"
US_TOPIC = "/ultrasonic"

# 6. 색
C_BODY = (0.15, 0.15, 0.15)
C_DECK = (0.10, 0.45, 0.80)
C_WHEEL = (0.85, 0.75, 0.10)
C_SENSOR = (0.20, 0.60, 0.90)
# ============================ [설정 끝] ============================


def material(c):
    r, g, b = c
    return f"<material><ambient>{r} {g} {b} 1</ambient><diffuse>{r} {g} {b} 1</diffuse></material>"


def box_inertia(m, x, y, z):
    return (m * (y * y + z * z) / 12, m * (x * x + z * z) / 12, m * (x * x + y * y) / 12)


def inertial(m, ixx, iyy, izz, pose="0 0 0 0 0 0"):
    return f"""
        <inertial><pose>{pose}</pose><mass>{m:.4f}</mass>
          <inertia><ixx>{ixx:.3e}</ixx><ixy>0</ixy><ixz>0</ixz><iyy>{iyy:.3e}</iyy><iyz>0</iyz><izz>{izz:.3e}</izz></inertia>
        </inertial>"""


def box_visual(name, x, y, z, sx, sy, sz, color, collide=True):
    geo = f"<geometry><box><size>{sx:.4f} {sy:.4f} {sz:.4f}</size></box></geometry>"
    s = f"""
        <visual name="{name}"><pose>{x:.4f} {y:.4f} {z:.4f} 0 0 0</pose>{geo}{material(color)}</visual>"""
    if collide:
        s += f"""
        <collision name="{name}_c"><pose>{x:.4f} {y:.4f} {z:.4f} 0 0 0</pose>{geo}</collision>"""
    return s


def wheel(name, x, y, fdir):
    """메카넘 바퀴. 충돌 모양은 공(sphere) + 한 방향 마찰(fdir1)로 롤러를 흉내낸다 (Gazebo 공식 예제 방식)."""
    m = WHEEL_MASS
    i_xy = m * (3 * WHEEL_R ** 2 + WHEEL_W ** 2) / 12
    i_z = m * WHEEL_R ** 2 / 2
    return f"""
      <link name="{name}">
        <pose>{x:.4f} {y:.4f} {WHEEL_R:.4f} -1.5707963 0 0</pose>{inertial(m, i_xy, i_xy, i_z)}
        <visual name="v"><geometry><cylinder><radius>{WHEEL_R}</radius><length>{WHEEL_W}</length></cylinder></geometry>{material(C_WHEEL)}</visual>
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
    body_h = BODY_TOP - BODY_BOTTOM
    body_z = (BODY_BOTTOM + BODY_TOP) / 2
    ixx, iyy, izz = box_inertia(body_m, LENGTH, BODY_W, body_h)

    # 차체: 아래 판 + 위 판 + 카메라 기둥·브래킷 (모양은 단순화)
    body = box_visual("body", 0, 0, body_z, LENGTH, BODY_W, body_h, C_BODY)
    body += box_visual("deck", -0.01, 0, BODY_TOP + 0.003, 0.15, 0.12, 0.006, C_DECK)
    post_h = HEIGHT - BODY_TOP - 0.03
    body += box_visual("cam_post", CAM_X - 0.025, 0, BODY_TOP + post_h / 2, 0.01, 0.02, post_h, C_BODY, collide=False)
    body += box_visual("cam_bracket", CAM_X - 0.016, 0, HEIGHT - 0.015, 0.03, CAM_BRACKET_W, 0.03, C_BODY)
    body += box_visual("ultrasonic_body", US_X - 0.005, 0, US_Z, 0.01, 0.045, 0.02, C_SENSOR, collide=False)

    sensors = f"""
        <sensor name="camera" type="camera">
          <pose>{CAM_X:.4f} 0 {CAM_Z:.4f} 0 0 0</pose>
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
        </sensor>"""

    wheels = (wheel("front_left_wheel", lx, ly, "1 -1 0")
              + wheel("front_right_wheel", lx, -ly, "1 1 0")
              + wheel("rear_left_wheel", -lx, ly, "1 1 0")
              + wheel("rear_right_wheel", -lx, -ly, "1 -1 0"))

    sdf = f"""<?xml version="1.0"?>
<!-- make_raspbot.py 로 자동 생성된 파일. 직접 고치지 말고 make_raspbot.py 를 고친 뒤 다시 실행하세요. -->
<sdf version="1.9">
  <model name="raspbot">
    <link name="base_link">{inertial(body_m, ixx, iyy, izz, f"0 0 {body_z:.4f} 0 0 0")}{body}{sensors}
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
  <version>0.1</version>
  <sdf version="1.9">model.sdf</sdf>
  <description>Raspbot V2 (메카넘 4륜) 단순화 모델. make_raspbot.py 로 생성.</description>
</model>
""")
    print(f"만들었어요: {os.path.join(here, 'model.sdf')}")
    print(f"바퀴 반지름 {WHEEL_R} m, 휠베이스 {WHEELBASE} m, 트레드 {TRACK} m, 무게 {TOTAL_MASS} kg")


if __name__ == "__main__":
    build()
