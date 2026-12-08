#!/usr/bin/env python3
"""강의실 Gazebo 월드 생성기.

이 파일 위쪽 [설정] 부분의 숫자만 고치고 다시 실행하면 classroom.sdf 가 새로 만들어진다.
  1) 만들기:  python3 ~/classroom/make_classroom.py
  2) 보기:    gz sim ~/classroom/classroom.sdf

좌표 약속 (위에서 내려다본 그림 기준)
  x : 왼쪽(-) ↔ 오른쪽(+)
  y : 뒤쪽(-) ↔ 앞쪽(+)   앞쪽 = 강사님 자리, 스크린, 출입문이 있는 벽
  z : 바닥(0) → 위
  방 한가운데 바닥이 (0, 0, 0). 단위는 m(미터).
"""
import os

# ============================== [설정] ==============================
# 2026-12-08 학원 실측값 반영 (실측 기록표 그림 기준, cm → m)
#   교실 845 x 775 cm, 1줄 책상 240/160/240 x 55 cm, 통로 85 cm,
#   앞벽 → 1줄 책상 앞 모서리 200 cm, 마지막 줄 → 뒷벽 빈 공간 135 cm

# 1. 방 크기
ROOM_W = 8.45      # 좌우 폭 (m)  실측 845 cm
ROOM_D = 7.75      # 앞뒤 길이 (m) 실측 775 cm
WALL_H = 2.6       # 벽 높이 (측정 생략, 기본값)
WALL_T = 0.1       # 벽 두께 (측정 생략, 기본값)

# 2. 학생 책상 배치: 앞줄부터 한 줄씩, [왼쪽 분단, 가운데 분단, 오른쪽 분단]
#    숫자 = 그 책상에 앉는 사람 수. 0 이면 그 자리에 책상 없음.
#    240 cm = 3인, 160 cm = 2인 (SEAT_W 0.8 m). 4줄 (실측).
LAYOUT = [
    [3, 2, 3],
    [3, 2, 3],
    [3, 2, 3],
    [3, 2, 3],
]
# 분단 중심 x: 책상 240+85+160+85+240 = 810 cm 를 방 가운데에 둠 (양쪽 벽과 약 17.5 cm)
COL_X = [-2.85, 0.0, 2.85]
# 1줄 책상 중심 y = 앞벽(3.875) - 2.00(앞벽→앞 모서리) - 0.275(깊이 절반)
FIRST_ROW_Y = 1.60
# 줄 간격(중심끼리): 1줄 앞 모서리~마지막 줄 뒤 모서리 4.40 m 에 4줄을 고르게 배치
#   빈 공간 (4.40 - 4 x 0.55) / 3 = 0.733 m, 간격 = 0.55 + 0.733
ROW_GAP = 1.283

# 3. 책상 / 의자 크기
SEAT_W = 0.8       # 한 사람당 책상 폭 → 3인 = 2.4 m, 2인 = 1.6 m (실측)
DESK_D = 0.55      # 책상 깊이 (실측 55 cm)
DESK_H = 0.80      # 책상 높이 (실측 80 cm, 모든 책상 동일)
CHAIRS = False     # 의자도 놓을지 (False 면 책상만)

# 4. 앞쪽 (강사 책상 + 위험구역, 스크린, 출입문)
# 강사 책상 둘레를 로봇이 들어가면 안 되는 위험구역으로 둔다 (가로 240 x 세로 200 cm, 실측).
# 앞벽·왼쪽 벽 모서리에 붙임 → 앞쪽 끝이 1줄 왼쪽 책상 앞 모서리(앞벽에서 200 cm)와 맞닿음.
# 바닥에 빨간 반투명 표시 + 보이지 않는 막(collision, 높이 FENCE_H)을 둘러 로봇이 못 들어가게 함.
DANGER_ZONE = dict(w=2.4, d=2.0)                    # 위험구역 크기 (실측)
FENCE_H = 1.0                                       # 보이지 않는 막 높이 (m)
TEACHER_DESK = dict(w=1.6, d=0.7)                   # 강사 책상 크기 (미측정, 기본값). 위험구역 한가운데에 놓음
# 동그란 기둥 + 둘레 위험구역 (오른쪽 벽에 붙음). w = 가로(x), d = 세로(y), 실측.
#   front: 문 앞 오른쪽 벽, 앞벽 모서리 → 앞쪽 끝이 1줄 책상 앞 모서리(200 cm)와 맞닿음
#   back : 3분단 뒤쪽, 뒷벽 모서리 → 뒤쪽 빈 공간 135 cm 를 채움
PILLAR_D = 0.6                                      # 기둥 지름 (미측정, 기본값). 위험구역 한가운데에 놓음
PILLAR_ZONES = [
    dict(name="pillar_front", w=1.0, d=2.0, wall="front"),
    dict(name="pillar_back", w=1.0, d=1.35, wall="back"),
]
SCREEN = dict(x=0.0, w=3.0, bottom=0.9, top=2.4)    # 빔 프로젝터 스크린 (앞벽에 붙음)
DOOR = dict(x=3.3, w=1.0, h=2.1, open=True)         # 출입문 (앞벽, 가운데 x 위치와 폭). open=False 면 닫힘

# 5. 라즈봇 시작 위치 (뒤쪽 빈 공간 가운데, 앞(+y)을 봄). None 이면 로봇 없이 교실만.
#    모델은 simulation/models/raspbot/model.sdf (make_raspbot.py 로 생성) 를 월드에 그대로 넣음.
#    로봇 치수를 바꾸면 make_raspbot.py → make_classroom.py 순서로 다시 실행.
ROBOT = dict(x=0.0, y=-3.2, yaw=1.5708)

# 6. 색 (빨강, 초록, 파랑) 0~1
C_WALL = (0.85, 0.85, 0.80)
C_DESK = (0.72, 0.55, 0.35)
C_LEG = (0.30, 0.30, 0.30)
C_CHAIR = (0.20, 0.35, 0.60)
C_TEACHER = (0.45, 0.30, 0.20)
C_DANGER = (0.90, 0.10, 0.10)
C_PILLAR = (0.80, 0.80, 0.78)
C_SCREEN = (0.97, 0.97, 0.97)
C_DOOR = (0.55, 0.35, 0.20)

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


def model(name, x, y, links):
    """움직이지 않는(static) 물체 하나. links 는 box() 들을 이어 붙인 글자."""
    return f"""
    <model name="{name}">
      <static>true</static>
      <pose>{x:.3f} {y:.3f} 0 0 0 0</pose>{links}
    </model>"""


def desk_links(w, d, h, color):
    """책상 = 상판 1개 + 다리 4개."""
    t, leg = 0.04, 0.04
    s = box("top", 0, 0, h - t / 2, w, d, t, color)
    for i, (sx, sy) in enumerate([(1, 1), (1, -1), (-1, 1), (-1, -1)]):
        s += box(f"leg{i}", sx * (w / 2 - leg), sy * (d / 2 - leg), (h - t) / 2,
                 leg, leg, h - t, C_LEG)
    return s


def chair_links(prefix, x, y, facing):
    """의자 = 앉는 판 + 기둥 + 등받이. facing=+1 이면 앞(+y)을 봄."""
    back_y = y - facing * 0.2
    return (box(f"{prefix}_seat", x, y, 0.45, 0.4, 0.4, 0.04, C_CHAIR)
            + box(f"{prefix}_post", x, y, 0.215, 0.05, 0.05, 0.43, C_LEG)
            + box(f"{prefix}_back", x, back_y, 0.68, 0.4, 0.04, 0.42, C_CHAIR))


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

    # ---- 빔 프로젝터 스크린 (앞벽에 붙은 흰 판) ----
    sh = SCREEN["top"] - SCREEN["bottom"]
    parts.append(model("projector_screen", SCREEN["x"], half_d - WALL_T / 2 - 0.02,
                       box("screen", 0, 0, SCREEN["bottom"] + sh / 2, SCREEN["w"], 0.02, sh, C_SCREEN)))

    # ---- 위험구역 (앞벽·왼쪽 벽 모서리) + 그 안의 강사 책상 ----
    dz = DANGER_ZONE
    zx, zy = -half_w + dz["w"] / 2, half_d - dz["d"] / 2
    parts.append(model("danger_zone", zx, zy,
                       zone("area", 0, 0, dz["w"], dz["d"], C_DANGER, fence_h=FENCE_H)))
    td = TEACHER_DESK
    links = desk_links(td["w"], td["d"], DESK_H, C_TEACHER)
    if CHAIRS:
        links += chair_links("chair", 0, td["d"] / 2 + 0.35, facing=-1)
    parts.append(model("teacher_desk", zx, zy, links))

    # ---- 기둥 + 위험구역 (오른쪽 벽에 붙음) ----
    for pz in PILLAR_ZONES:
        px = half_w - pz["w"] / 2
        py = half_d - pz["d"] / 2 if pz["wall"] == "front" else -half_d + pz["d"] / 2
        links = zone("area", 0, 0, pz["w"], pz["d"], C_DANGER, fence_h=FENCE_H)
        links += cylinder("pillar", 0, 0, WALL_H / 2, PILLAR_D / 2, WALL_H, C_PILLAR)
        parts.append(model(pz["name"], px, py, links))

    # ---- 학생 책상 ----
    desks = seats = 0
    for r, row in enumerate(LAYOUT):
        y = FIRST_ROW_Y - r * ROW_GAP
        for c, n in enumerate(row):
            if n <= 0:
                continue
            w = n * SEAT_W
            links = desk_links(w, DESK_D, DESK_H, C_DESK)
            if CHAIRS:
                for i in range(n):
                    cx = -w / 2 + SEAT_W * (i + 0.5)
                    links += chair_links(f"chair{i}", cx, -(DESK_D / 2 + 0.3), facing=+1)
            parts.append(model(f"desk_r{r + 1}_c{c + 1}", COL_X[c], y, links))
            desks += 1
            seats += n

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
          <material><ambient>0.6 0.6 0.6 1</ambient><diffuse>0.6 0.6 0.6 1</diffuse></material></visual>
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
    print(f"학생 책상 {desks}개, 좌석 {seats}개")
    print(f"보기: gz sim {out}")


if __name__ == "__main__":
    build()
