#!/usr/bin/env python3
"""작업장(랙 창고) Gazebo 월드 생성기. 방 크기와 배치는 학원 강의실 실측값 그대로다.

이 파일 위쪽 [설정] 부분의 숫자만 고치고 다시 실행하면 classroom.sdf 가 새로 만들어진다.
  1) 만들기:  python3 simulation/examples/classroom/make_classroom.py
  2) 보기:    gz sim simulation/examples/classroom/classroom.sdf

좌표 약속 (위에서 내려다본 그림 기준)
  x : 왼쪽(-) ↔ 오른쪽(+)
  y : 뒤쪽(-) ↔ 앞쪽(+)   앞쪽 = 기계 설비, 안내판, 출입문이 있는 벽
  z : 바닥(0) → 위
  방 한가운데 바닥이 (0, 0, 0). 단위는 m(미터).
"""
import math
import os

# ============================== [설정] ==============================
# 2026-12-08 학원 실측값 반영 (실측 기록표 그림 기준, cm → m)
# 12-14: 책상을 같은 자리·같은 크기의 랙으로 바꿈 (로봇이 밑으로 지나가지 못하게)
#   교실 845 x 775 cm, 1줄 책상 240/160/240 x 55 cm, 통로 85 cm,
#   앞벽 → 1줄 책상 앞 모서리 200 cm, 마지막 줄 → 뒷벽 빈 공간 135 cm

# 1. 방 크기
ROOM_W = 8.45      # 좌우 폭 (m)  실측 845 cm
ROOM_D = 7.75      # 앞뒤 길이 (m) 실측 775 cm
WALL_H = 2.6       # 벽 높이 (측정 생략, 기본값)
WALL_T = 0.1       # 벽 두께 (측정 생략, 기본값)

# 2. 랙 배치: 앞줄부터 한 줄씩, [왼쪽, 가운데, 오른쪽]. 숫자 = 랙 폭 (m), 0 이면 랙 없음.
#    실측한 책상 자리와 크기를 그대로 씀 (4줄)
LAYOUT = [
    [2.4, 1.6, 2.4],
    [2.4, 1.6, 2.4],
    [2.4, 1.6, 2.4],
    [2.4, 1.6, 2.4],
]
# 랙 중심 x: 랙 240+85+160+85+240 = 810 cm 를 방 가운데에 둠 (양쪽 벽과 약 17.5 cm)
COL_X = [-2.85, 0.0, 2.85]
# 1줄 랙 중심 y = 앞벽(3.875) - 2.00(앞벽→앞 모서리) - 0.275(깊이 절반)
FIRST_ROW_Y = 1.60
# 줄 간격(중심끼리): 1줄 앞 모서리~마지막 줄 뒤 모서리 4.40 m 에 4줄을 고르게 배치
#   빈 공간 (4.40 - 4 x 0.55) / 3 = 0.733 m, 간격 = 0.55 + 0.733
ROW_GAP = 1.283

# 3. 랙 크기
RACK_D = 0.55      # 랙 깊이 (책상 실측 55 cm)
RACK_H = 0.80      # 랙 높이 (책상 실측 높이와 같음)
BASE_H = 0.20      # 바닥까지 막힌 받침 높이. 로봇(약 0.15 m)과 초음파(0.06 m)보다 높아야 밑으로 못 지나감
SHELVES = [RACK_H]  # 선반 높이 (m). 맨 위 판 하나, 짐은 그 아래 받침 위에 놓임

# 4. 앞쪽 (기계 설비 + 위험구역, 안내판, 출입문)
# 기계 설비 둘레를 로봇이 들어가면 안 되는 위험구역으로 둔다 (가로 240 x 세로 200 cm, 실측).
# 앞벽·왼쪽 벽 모서리에 붙임 → 앞쪽 끝이 1줄 왼쪽 랙 앞 모서리(앞벽에서 200 cm)와 맞닿음.
# 바닥에 빨간 반투명 표시 + 보이지 않는 막(collision, 높이 FENCE_H)을 둘러 로봇이 못 들어가게 함.
DANGER_ZONE = dict(w=2.4, d=2.0)                    # 위험구역 크기 (실측)
FENCE_H = 1.0                                       # 보이지 않는 막 높이 (m)
MACHINE = dict(w=1.6, d=0.9, h=1.5)                 # 기계 설비 크기 (임의값). 위험구역 한가운데에 놓음
# 동그란 기둥 + 둘레 위험구역 (오른쪽 벽에 붙음). w = 가로(x), d = 세로(y), 실측.
#   front: 문 앞 오른쪽 벽, 앞벽 모서리 → 앞쪽 끝이 1줄 랙 앞 모서리(200 cm)와 맞닿음
#   back : 3분단 뒤쪽, 뒷벽 모서리 → 뒤쪽 빈 공간 135 cm 를 채움
PILLAR_D = 0.6                                      # 기둥 지름 (미측정, 기본값). 위험구역 한가운데에 놓음
PILLAR_ZONES = [
    dict(name="pillar_front", w=1.0, d=2.0, wall="front"),
    dict(name="pillar_back", w=1.0, d=1.35, wall="back"),
]
SIGN = dict(x=0.0, w=2.0, bottom=1.3, top=2.1)      # 안전 안내판 (앞벽에 붙음)
DOOR = dict(x=3.3, w=1.0, h=2.1, open=True)         # 출입문 (앞벽, 가운데 x 위치와 폭). open=False 면 닫힘

LINE_W = 0.06      # 통로 바닥의 노란 선 폭 (보이기만 하고 부딪히지 않음)

# 5. 라즈봇 시작 위치 (뒤쪽 빈 공간 가운데, 앞(+y)을 봄). None 이면 로봇 없이 작업장만.
#    모델은 simulation/models/raspbot/model.sdf (make_raspbot.py 로 생성) 를 월드에 그대로 넣음.
#    로봇 치수를 바꾸면 make_raspbot.py → make_classroom.py 순서로 다시 실행.
ROBOT = dict(x=0.00, y=-3.20, yaw=1.571)

# 6. 작업자: 안전모 착용·미착용 확인용 (B 파트 PPE 판정 시험, A-OBS-02 사람 장애물)
#    사람 모델은 Gazebo Fuel(CC0)에서 처음 실행할 때 내려받음 (인터넷 필요, ~/.gz/fuel 에 저장, 약 50 MB).
#    안전모는 simulation/models/hardhat/hardhat.obj (make_hardhat.py 로 생성).
#    PERSON_MODELS: Fuel 모델 주소 → 모델 좌표 기준 안전모 자리 (x, y, z). 사람은 yaw 0 일 때 -y 를 봄.
#    버전(/3, /4)을 고정해 둠. 바꾸면 안전모 자리를 다시 맞춰야 함 (렌더링으로 맞춘 값).
FUEL = "https://fuel.gazebosim.org/1.0/OpenRobotics/models/"
PERSON_MODELS = {
    "Standing person/3": (0.005, -0.10, 1.83),   # 남성, 키 약 1.9 m
    "Casual female/4": (0.0, -0.02, 1.58),       # 여성, 키 약 1.65 m
}
#    앞쪽 빈 공간(기계 위험구역과 기둥 위험구역 사이, 폭 약 5 m·깊이 2 m)에 앞뒤로 엇갈려 띄엄띄엄 둠 (서로 약 1.7 m).
#    카메라 20° 위 → 안전모는 약 1.7 m 부터 화면에 들어옴 (A-1 #4).
#    yaw: 앞·옆·뒤 모습이 다 나오게 섞음. helmet = 안전모 색 (r, g, b), None 이면 미착용.
#    같은 모델을 착용·미착용 한 번씩 써서 얼굴·옷이 아니라 안전모로만 구분되게 함.
HELMET_YELLOW, HELMET_WHITE = (1.0, 0.75, 0.0), (0.95, 0.95, 0.95)
WORKERS = [
    dict(name="worker1_helmet", model="Standing person/3", x=-1.30, y=3.30, yaw=0.300, helmet=HELMET_YELLOW),
    dict(name="worker2_no_helmet", model="Casual female/4", x=-0.58, y=-1.62, yaw=-0.600, helmet=None),
    dict(name="worker3_helmet", model="Casual female/4", x=-2.29, y=1.04, yaw=0.900, helmet=HELMET_WHITE),
    dict(name="worker4_no_helmet", model="Standing person/3", x=1.80, y=0.98, yaw=-1.000, helmet=None),
]

# 7. 로봇 집 (뒤쪽 빈 공간, 뒷벽 앞): 대기 구역, 충전소, 안전모 보관함
#    x, y = 물체 바닥 가운데, yaw = 물체 앞면 방향 (0 이면 앞면이 +y). Gazebo 에서 끌어 옮긴 뒤 켜 둔 채로
#    save_layout.py 를 실행하면 사람·충전소·보관함·대기 구역 위치가 이 파일에 저장됨.
#    *_POSE = 로봇이 서야 할 자리 (x, y, yaw), 물체 앞 gap 만큼 떨어져 물체를 봄. Nav2 목표·C 임무 위치로 씀.
#    대기 구역 = 로봇 시작 위치. 바닥에 초록 표시만 하고 부딪히지 않음.
STANDBY_POSE = (ROBOT["x"], ROBOT["y"], ROBOT["yaw"])
#    충전소: 충전기 + 앞 바닥 파란 표시. 로봇은 충전기를 보고 표시 위에 섬 (자동 충전, 12-19).
CHARGER = dict(x=-2.00, y=-3.77, yaw=0.000, w=0.30, d=0.12, h=0.15, gap=0.315)
#    안전모 보관함: 2단 선반, 칸마다 안전모 3개.
HELMET_SHELF = dict(x=1.80, y=-3.67, yaw=0.000, w=0.9, d=0.30, levels=(0.45, 0.90), top=1.30, gap=0.425)


# 8. CCTV (DEC-011, 12-21): 뒷벽 왼쪽 모서리 높은 곳에서 작업장을 비스듬히 내려다보는 고정 카메라.
#    값은 B 협업요청 A-3.1 제안 그대로 (B 12-21 임시 카메라 시험: 화면 안 60/60, 사람 검출 56/60).
#    오른쪽 뒤 모서리는 기둥에 가리고(B 검출 9/60), 40° 이상 숙이면 먼 사람 머리가 화면 밖.
#    pitch + = 아래로 숙임 (rad), yaw = 방 가운데 방향. 렌즈는 +x(yaw 방향)를 봄.
#    영상: Gazebo /cctv/image_raw, /cctv/camera_info → ROS 같은 이름 (raspbot_bringup bridge.yaml).
#    TF: sim.launch.py 가 이 값으로 map→cctv_link→cctv_optical_frame 을 냄 (시뮬 map = Gazebo 월드 좌표).
CCTV = dict(x=-4.00, y=-3.65, z=2.50, yaw=math.atan2(0.0 - -3.65, 0.0 - -4.00), pitch=0.436,
            hfov=1.047, width=640, height=480, rate=15)
CCTV_FRAME = "cctv_optical_frame"


def front_pose(o):
    """물체 o 앞 gap 만큼 떨어진 자리에서 물체를 보는 로봇 자세 (x, y, yaw)."""
    return (round(o["x"] - math.sin(o["yaw"]) * o["gap"], 3), round(o["y"] + math.cos(o["yaw"]) * o["gap"], 3),
            round(o["yaw"] - math.pi / 2, 4))


CHARGE_POSE = front_pose(CHARGER)
HELMET_POSE = front_pose(HELMET_SHELF)

# 8. 색 (빨강, 초록, 파랑) 0~1
C_WALL = (0.75, 0.77, 0.78)
C_FLOOR = (0.50, 0.51, 0.52)
C_POST = (0.10, 0.25, 0.60)
C_SHELF = (0.95, 0.45, 0.10)
C_BASE = (0.25, 0.25, 0.27)
C_BOXES = [(0.72, 0.55, 0.35), (0.62, 0.46, 0.28), (0.30, 0.45, 0.55)]
C_MACHINE = (0.35, 0.50, 0.42)
C_PANEL = (0.15, 0.15, 0.18)
C_LINE = (0.95, 0.80, 0.10)
C_DANGER = (0.90, 0.10, 0.10)
C_PILLAR = (0.80, 0.80, 0.78)
C_SIGN = (0.05, 0.45, 0.25)
C_DOOR = (0.40, 0.43, 0.47)
C_STANDBY = (0.10, 0.70, 0.25)
C_CHARGE = (0.10, 0.35, 0.90)
C_CHARGER = (0.20, 0.20, 0.22)
C_LED = (0.20, 1.00, 0.30)

# ============================ [설정 끝] ============================


def box(name, x, y, z, sx, sy, sz, color, yaw=0.0):
    """상자 모양 부품 하나 (보이는 모양 visual + 부딪히는 모양 collision)."""
    r, g, b = color
    return f"""
      <link name="{name}">
        <pose>{x:.3f} {y:.3f} {z:.3f} 0 0 {yaw:.3f}</pose>
        <collision name="c"><geometry><box><size>{sx:.3f} {sy:.3f} {sz:.3f}</size></box></geometry></collision>
        <visual name="v"><geometry><box><size>{sx:.3f} {sy:.3f} {sz:.3f}</size></box></geometry>
          <material><ambient>{r} {g} {b} 1</ambient><diffuse>{r} {g} {b} 1</diffuse></material></visual>
      </link>"""


def zone(name, x, y, sx, sy, color, fence_h=0.0, alpha=0.5):
    """바닥 표시용 얇은 판. fence_h > 0 이면 같은 넓이의 보이지 않는 막(collision)을 세워 못 들어가게 함."""
    r, g, b = color
    fence = ""
    if fence_h > 0:
        fence = (f'<collision name="fence"><pose>0 0 {fence_h / 2:.3f} 0 0 0</pose>'
                 f'<geometry><box><size>{sx:.3f} {sy:.3f} {fence_h:.3f}</size></box></geometry></collision>')
    return f"""
      <link name="{name}">
        <pose>{x:.3f} {y:.3f} 0.005 0 0 0</pose>{fence}
        <visual name="v"><geometry><box><size>{sx:.3f} {sy:.3f} 0.01</size></box></geometry>
          <transparency>{1 - alpha:.2f}</transparency>
          <material><ambient>{r} {g} {b} {alpha}</ambient><diffuse>{r} {g} {b} {alpha}</diffuse></material></visual>
      </link>"""


def cylinder(name, x, y, z, radius, length, color):
    """원기둥 부품 하나 (visual + collision)."""
    r, g, b = color
    geo = f"<cylinder><radius>{radius:.3f}</radius><length>{length:.3f}</length></cylinder>"
    return f"""
      <link name="{name}">
        <pose>{x:.3f} {y:.3f} {z:.3f} 0 0 0</pose>
        <collision name="c"><geometry>{geo}</geometry></collision>
        <visual name="v"><geometry>{geo}</geometry>
          <material><ambient>{r} {g} {b} 1</ambient><diffuse>{r} {g} {b} 1</diffuse></material></visual>
      </link>"""


def model(name, x, y, links, yaw=0.0):
    """움직이지 않는(static) 물체 하나. links 는 box() 들을 이어 붙인 글자."""
    return f"""
    <model name="{name}">
      <static>true</static>
      <pose>{x:.3f} {y:.3f} 0 0 0 {yaw:.4f}</pose>{links}
    </model>"""


def hardhat(name, x, y, z, yaw, color):
    """안전모 한 개 (보이기만 함). yaw 는 앞챙 방향."""
    r, g, b = color
    return f"""
      <link name="{name}">
        <pose>{x:.3f} {y:.3f} {z:.3f} 0 0 {yaw:.4f}</pose>
        <visual name="v"><geometry><mesh><uri>../../models/hardhat/hardhat.obj</uri></mesh></geometry>
          <material><ambient>{r} {g} {b} 1</ambient><diffuse>{r} {g} {b} 1</diffuse><specular>0.4 0.4 0.4 1</specular></material></visual>
      </link>"""


def worker(w):
    """사람 한 명 = Fuel 사람 모델 + (착용이면) 머리 위 안전모를 한 모델로 묶음 (Gazebo 에서 끌면 같이 움직임)."""
    hat = ""
    if w["helmet"]:
        hx, hy, hz = PERSON_MODELS[w["model"]]
        hat = hardhat("hardhat", hx, hy, hz, -math.pi / 2, w["helmet"])   # 앞챙을 사람이 보는 -y 로
    return model(w["name"], w["x"], w["y"], f"""
      <include>
        <name>person</name>
        <uri>{FUEL}{w['model']}</uri>
        <static>true</static>
      </include>{hat}""", w["yaw"])


def cctv():
    """고정 CCTV: 작은 상자 + 카메라 센서 하나 (static)."""
    c = CCTV
    return f"""
    <model name="cctv">
      <static>true</static>
      <pose>{c['x']:.3f} {c['y']:.3f} {c['z']:.3f} 0 {c['pitch']:.4f} {c['yaw']:.4f}</pose>
      <link name="link">
        <visual name="v"><geometry><box><size>0.12 0.08 0.08</size></box></geometry>
          <material><ambient>{C_PANEL[0]} {C_PANEL[1]} {C_PANEL[2]} 1</ambient><diffuse>{C_PANEL[0]} {C_PANEL[1]} {C_PANEL[2]} 1</diffuse></material></visual>
        <sensor name="cctv" type="camera">
          <pose>0.07 0 0 0 0 0</pose>
          <gz_frame_id>{CCTV_FRAME}</gz_frame_id>
          <always_on>true</always_on><update_rate>{c['rate']}</update_rate><visualize>false</visualize>
          <topic>/cctv/image_raw</topic>
          <camera><horizontal_fov>{c['hfov']}</horizontal_fov>
            <image><width>{c['width']}</width><height>{c['height']}</height><format>R8G8B8</format></image>
            <clip><near>0.05</near><far>15</far></clip>
          </camera>
        </sensor>
      </link>
    </model>"""


def rack_links(w, d):
    """랙 = 바닥까지 막힌 받침 + 기둥 4개 + 선반 + 칸마다 짐 상자."""
    t, post = 0.04, 0.05
    s = box("base", 0, 0, BASE_H / 2, w, d, BASE_H, C_BASE)
    for i, (sx, sy) in enumerate([(1, 1), (1, -1), (-1, 1), (-1, -1)]):
        s += box(f"post{i}", sx * (w - post) / 2, sy * (d - post) / 2, RACK_H / 2,
                 post, post, RACK_H, C_POST)
    for i, h in enumerate(SHELVES):
        s += box(f"shelf{i}", 0, 0, h - t / 2, w, d, t, C_SHELF)
    n = round(w / 0.8)                      # 0.8 m 마다 상자 하나
    for level, h in enumerate([BASE_H] + SHELVES[:-1]):
        for i in range(n):
            bh = 0.30 + 0.08 * ((i + level) % 3)
            s += box(f"load{level}_{i}", -w / 2 + 0.8 * (i + 0.5), 0, h + bh / 2,
                     0.5, 0.4, bh, C_BOXES[(i + level) % len(C_BOXES)])
    return s


def build():
    parts = []
    half_w, half_d = ROOM_W / 2, ROOM_D / 2
    zc = WALL_H / 2

    # ---- 벽: 뒤, 왼쪽, 오른쪽 + 앞벽(출입문 자리만 비움) ----
    walls = box("back", 0, -half_d, zc, ROOM_W, WALL_T, WALL_H, C_WALL)
    walls += box("left", -half_w, 0, zc, WALL_T, ROOM_D, WALL_H, C_WALL)
    walls += box("right", half_w, 0, zc, WALL_T, ROOM_D, WALL_H, C_WALL)
    door_l, door_r = DOOR["x"] - DOOR["w"] / 2, DOOR["x"] + DOOR["w"] / 2
    front_l = door_l - (-half_w)            # 왼쪽 끝 ~ 문 왼쪽
    walls += box("front_l", -half_w + front_l / 2, half_d, zc, front_l, WALL_T, WALL_H, C_WALL)
    front_r = half_w - door_r               # 문 오른쪽 ~ 오른쪽 끝
    if front_r > 0.01:
        walls += box("front_r", door_r + front_r / 2, half_d, zc, front_r, WALL_T, WALL_H, C_WALL)
    above = WALL_H - DOOR["h"]              # 문 위쪽 벽
    walls += box("front_top", DOOR["x"], half_d, DOOR["h"] + above / 2, DOOR["w"], WALL_T, above, C_WALL)
    parts.append(model("walls", 0, 0, walls))

    # ---- 출입문: 열림이면 방 안쪽으로 90도 열린 판, 닫힘이면 구멍을 막음 ----
    if DOOR["open"]:
        door = box("panel", door_r - 0.03, half_d - DOOR["w"] / 2, DOOR["h"] / 2,
                   0.04, DOOR["w"], DOOR["h"], C_DOOR)
    else:
        door = box("panel", DOOR["x"], half_d, DOOR["h"] / 2, DOOR["w"], 0.04, DOOR["h"], C_DOOR)
    parts.append(model("door", 0, 0, door))

    # ---- 안전 안내판 (앞벽에 붙은 초록 판) ----
    sh = SIGN["top"] - SIGN["bottom"]
    parts.append(model("safety_sign", SIGN["x"], half_d - WALL_T / 2 - 0.02,
                       box("sign", 0, 0, SIGN["bottom"] + sh / 2, SIGN["w"], 0.02, sh, C_SIGN)))

    # ---- 위험구역 (앞벽·왼쪽 벽 모서리) + 그 안의 기계 설비 ----
    dz = DANGER_ZONE
    zx, zy = -half_w + dz["w"] / 2, half_d - dz["d"] / 2
    parts.append(model("danger_zone", zx, zy,
                       zone("area", 0, 0, dz["w"], dz["d"], C_DANGER, fence_h=FENCE_H)))
    m = MACHINE
    links = box("body", 0, 0, m["h"] / 2, m["w"], m["d"], m["h"], C_MACHINE)
    links += box("panel", 0, -m["d"] / 2 - 0.01, m["h"] * 0.65, m["w"] * 0.6, 0.02, m["h"] * 0.4, C_PANEL)
    parts.append(model("machine", zx, zy, links))

    # ---- 기둥 + 위험구역 (오른쪽 벽에 붙음) ----
    for pz in PILLAR_ZONES:
        px = half_w - pz["w"] / 2
        py = half_d - pz["d"] / 2 if pz["wall"] == "front" else -half_d + pz["d"] / 2
        links = zone("area", 0, 0, pz["w"], pz["d"], C_DANGER, fence_h=FENCE_H)
        links += cylinder("pillar", 0, 0, WALL_H / 2, PILLAR_D / 2, WALL_H, C_PILLAR)
        parts.append(model(pz["name"], px, py, links))

    # ---- 랙 ----
    racks = 0
    for r, row in enumerate(LAYOUT):
        y = FIRST_ROW_Y - r * ROW_GAP
        for c, w in enumerate(row):
            if w > 0:
                parts.append(model(f"rack_r{r + 1}_c{c + 1}", COL_X[c], y, rack_links(w, RACK_D)))
                racks += 1

    # ---- 통로 바닥선: 세로 통로 2곳의 양쪽 가장자리 ----
    y_front = FIRST_ROW_Y + RACK_D / 2
    y_back = FIRST_ROW_Y - (len(LAYOUT) - 1) * ROW_GAP - RACK_D / 2
    lines = ""
    for c in (0, 1):
        left = COL_X[c] + LAYOUT[0][c] / 2
        right = COL_X[c + 1] - LAYOUT[0][c + 1] / 2
        for side, x in (("l", left + LINE_W / 2), ("r", right - LINE_W / 2)):
            lines += zone(f"line{c}_{side}", x, (y_front + y_back) / 2, LINE_W, y_front - y_back,
                          C_LINE, alpha=1.0)
    parts.append(model("aisle_lines", 0, 0, lines))

    # ---- 로봇 집: 대기 구역, 충전소, 안전모 보관함 ----
    parts.append(model("standby_area", STANDBY_POSE[0], STANDBY_POSE[1],
                       zone("area", 0, 0, 0.5, 0.5, C_STANDBY, alpha=1.0), STANDBY_POSE[2]))
    ch = CHARGER
    links = box("charger", 0, 0, ch["h"] / 2, ch["w"], ch["d"], ch["h"], C_CHARGER)
    links += box("led", 0, ch["d"] / 2 + 0.005, ch["h"] * 0.75, ch["w"] * 0.6, 0.01, 0.02, C_LED)
    links += zone("pad", 0, ch["gap"], 0.4, 0.4, C_CHARGE, alpha=1.0)
    parts.append(model("charging_station", ch["x"], ch["y"], links, ch["yaw"]))
    hs = HELMET_SHELF
    t, post = 0.03, 0.04
    links = ""
    for i, sx in enumerate((1, -1)):           # 옆판 2장 + 선반
        links += box(f"side{i}", sx * (hs["w"] - post) / 2, 0, hs["top"] / 2, post, hs["d"], hs["top"], C_POST)
    for i, h in enumerate((0.05,) + hs["levels"] + (hs["top"],)):
        links += box(f"shelf{i}", 0, 0, h - t / 2, hs["w"], hs["d"], t, C_SHELF)
        if h in hs["levels"]:                   # 칸마다 안전모 3개, 앞챙이 앞면(+y) 쪽
            for k in range(3):
                links += hardhat(f"helmet{i}_{k}", (k - 1) * 0.28, 0, h + 0.005, math.pi / 2,
                                 (HELMET_YELLOW, HELMET_WHITE)[(i + k) % 2])
    links += box("sign", 0, -hs["d"] / 2 + 0.01, hs["top"] + 0.2, hs["w"], 0.02, 0.3, HELMET_YELLOW)
    parts.append(model("helmet_station", hs["x"], hs["y"], links, hs["yaw"]))

    # ---- 작업자 (안전모 착용·미착용) ----
    parts += [worker(w) for w in WORKERS]
    parts.append(cctv())

    # ---- 라즈봇: simulation/models/raspbot/model.sdf 의 <model> 을 그대로 넣고 시작 위치만 붙임 ----
    robot = ""
    if ROBOT:
        here = os.path.dirname(os.path.abspath(__file__))
        model_sdf = os.path.join(here, "..", "..", "models", "raspbot", "model.sdf")
        with open(model_sdf, encoding="utf-8") as f:
            text = f.read()
        body = text[text.index("<model "):text.rindex("</model>") + len("</model>")]
        pose = f"<pose>{ROBOT['x']:.3f} {ROBOT['y']:.3f} 0.01 0 0 {ROBOT['yaw']:.4f}</pose>"
        body = body.replace(">", ">\n      " + pose, 1)   # <model name="raspbot"> 바로 뒤에 위치 추가
        # 메시 경로(model.sdf 기준 meshes/...)를 이 월드 파일 기준 상대 경로로 바꿈
        body = body.replace("<uri>meshes/", "<uri>../../models/raspbot/meshes/")
        robot = "\n    " + body

    world = f"""<?xml version="1.0"?>
<!-- make_classroom.py 로 자동 생성된 파일. 직접 고치지 말고 make_classroom.py 를 고친 뒤 다시 실행하세요. -->
<sdf version="1.9">
  <world name="classroom">
    <physics name="1ms" type="ignored">
      <max_step_size>0.001</max_step_size>
      <real_time_factor>1.0</real_time_factor>
    </physics>
    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
    <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors">
      <render_engine>ogre2</render_engine>
    </plugin>

    <scene>
      <ambient>0.6 0.6 0.6 1</ambient>
      <background>0.7 0.8 0.9 1</background>
    </scene>

    <light type="directional" name="sun">
      <cast_shadows>false</cast_shadows>
      <pose>0 0 10 0 0 0</pose>
      <diffuse>0.9 0.9 0.9 1</diffuse>
      <direction>-0.3 0.2 -1</direction>
    </light>

    <model name="ground_plane">
      <static>true</static>
      <link name="link">
        <collision name="c"><geometry><plane><normal>0 0 1</normal><size>50 50</size></plane></geometry></collision>
        <visual name="v"><geometry><plane><normal>0 0 1</normal><size>50 50</size></plane></geometry>
          <material><ambient>{C_FLOOR[0]} {C_FLOOR[1]} {C_FLOOR[2]} 1</ambient><diffuse>{C_FLOOR[0]} {C_FLOOR[1]} {C_FLOOR[2]} 1</diffuse></material></visual>
      </link>
    </model>
{''.join(parts)}{robot}
  </world>
</sdf>
"""
    out = os.path.join(os.path.dirname(os.path.abspath(__file__)), "classroom.sdf")
    with open(out, "w", encoding="utf-8") as f:
        f.write(world)
    print(f"만들었어요: {out}")
    print(f"랙 {racks}개, 작업자 {len(WORKERS)}명 (안전모 착용 {sum(1 for w in WORKERS if w['helmet'])}명)")
    for name, (x, y, yaw) in (("대기", STANDBY_POSE), ("충전", CHARGE_POSE), ("안전모", HELMET_POSE)):
        print(f"{name} 위치: x={x:.2f} y={y:.2f} yaw={yaw:.4f}")
    print(f"보기: gz sim {out}")


if __name__ == "__main__":
    build()
