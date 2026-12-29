#!/usr/bin/env python3
"""
상황 6(Gazebo)의 연출과 녹화: 장면마다 자리를 옮기는 카메라, 안전모 싣기·씌우기, 자막. battery_demo.py 가 부른다.

원본 월드는 안 바꾸고 카메라를 넣은 사본을 쓴다. 영상 시간은 시뮬 시간이다.
따로 실행: record.py <폴더>  → 이미 녹화한 폴더의 demo.mp4 만 다시 만듦
"""
import json
import math
from pathlib import Path
import re
import signal
import subprocess
import sys
import time

REPO = Path(__file__).resolve().parents[2]
CLASSROOM = REPO / 'simulation' / 'examples' / 'classroom'
sys.path[:0] = [str(REPO / 'tools' / 'demo_front'), str(CLASSROOM)]
FPS = 10
VIEWS = {'main': ('/rec/main', 1280, 720), 'cctv': ('/cctv/image_raw', 640, 480)}
HFOV = 1.25
FONT = '/mnt/c/Windows/Fonts/malgunbd.ttf'
# 카메라 자리: (눈 x y z), (보는 곳 x y z). 랙(높이 0.8 m)에 로봇이 안 가리는 통로·뒤쪽 공간에 둠
SHOTS = {
    'dock': ((-0.55, -2.70, 0.70), (-1.95, -3.50, 0.10)),       # 충전 자리
    'back': ((2.60, -2.75, 1.10), (-0.30, -3.30, 0.10)),        # 집 (뒤쪽 공간 전체)
    'shelf': ((1.00, -2.72, 0.62), (1.78, -3.42, 0.28)),        # 안전모 선반
    'leave': ((1.22, -0.20, 1.10), (1.45, -3.20, 0.15)),        # 선반에서 통로로 들어옴 (앞모습)
    'aisle': ((1.20, -3.75, 1.90), (1.35, -0.35, 0.53)),        # 통로를 지나감 (뒤에서)
    'person': ((1.00, -2.00, 1.50), (1.50, 0.97, 1.07)),        # 미착용자 얼굴과 로봇
}

# 장면이 바뀔 때 로봇이 화면 밖인 칸: (이전, 다음) → (바뀌기 전, 바뀐 뒤) 잘라낼 칸 수 (12-28 녹화에서 눈으로 잼)
TRIM = {('back', 'dock'): (0, 26), ('dock', 'back'): (30, 2),
        ('back', 'shelf'): (0, 18), ('shelf', 'leave'): (19, 2)}


def shot_for(x, y, now):
    """로봇 위치 → 카메라 자리. now = 지금 자리 (경계에서 왔다 갔다 하지 않게 0.15 m 겹침)."""
    def past(value, limit, shots):
        return value > limit - (0.15 if now in shots else 0.0)
    if past(y, 0.65, ('person',)):
        return 'person'
    if past(y, -1.55, ('person', 'aisle')):
        return 'aisle'
    if past(y, -2.80, ('leave', 'aisle')) and x > 0.8:
        return 'leave'
    if past(x, 1.35, ('shelf',)):
        return 'shelf'
    return 'back' if past(x, -0.55, ('back', 'shelf')) else 'dock'


def look(eye, target):
    """눈 → 보는 곳의 (pitch, yaw)."""
    dx, dy, dz = (t - e for t, e in zip(target, eye))
    return -math.atan2(dz, math.hypot(dx, dy)), math.atan2(dy, dx)


def given_model(name):
    """사람에게 씌워 줄 원래 크기 안전모 모델 글."""
    from raspbot_bringup.sim_helmet import MESH
    return f"""<sdf version="1.9"><model name="{name}"><static>true</static>
      <link name="link"><visual name="v">
        <geometry><mesh><uri>file://{MESH}</uri></mesh></geometry>
        <material><ambient>1 0.75 0 1</ambient><diffuse>1 0.75 0 1</diffuse>
          <specular>0.4 0.4 0.4 1</specular></material></visual></link></model></sdf>"""


def make_world(dest):
    """움직이는 카메라를 넣은 월드 사본."""
    from camera_world import _resolve_uris
    text, _ = _resolve_uris((CLASSROOM / 'classroom.sdf').read_text(), CLASSROOM)
    topic, w, h = VIEWS['main']
    eye, target = SHOTS['back']
    pitch, yaw = look(eye, target)
    extra = f"""
    <model name="rec_cam"><static>true</static>
      <pose>{eye[0]} {eye[1]} {eye[2]} 0 {pitch:.4f} {yaw:.4f}</pose>
      <link name="link"><sensor name="rec_cam" type="camera">
        <always_on>true</always_on><update_rate>{FPS}</update_rate><topic>{topic}</topic>
        <camera><horizontal_fov>{HFOV}</horizontal_fov>
          <image><width>{w}</width><height>{h}</height><format>R8G8B8</format></image>
          <clip><near>0.05</near><far>20</far></clip></camera>
      </sensor></link></model>
  </world>"""
    head, tail = text.rsplit('</world>', 1)
    dest.write_text(head + extra + tail)
    return dest


def helmet(action, robot, worker=None):
    """안전모를 robot 받침판에 싣거나(load), 받침판에서 떼어 worker 의 머리에 씌운다(give). off 는 worker 의 안전모를 벗긴다."""
    import make_classroom as room
    from raspbot_bringup import sim_helmet
    gz = sim_helmet.Gz()
    if action == 'load':
        sim_helmet.load(gz, robot)
        return
    w = next(w for w in room.WORKERS if w['name'] == worker)
    given = f'given_helmet_{worker}'
    if action == 'off':
        old = given if gz.pose(given) else worker       # 씌워 준 것이 없으면 처음부터 쓰고 있던 사람
        gz.call('remove', 'gz.msgs.Entity', f'name: "{old}" type: MODEL')
        if old == worker:       # 안전모가 사람 모델에 붙어 있어 안전모만 뺀 사람으로 바꿈
            bare = room.worker({**w, 'helmet': None})
            gz.create(f'<sdf version="1.9">{bare}</sdf>', w['x'], w['y'], 0.0, w['yaw'])
        return
    hx, hy, hz = room.PERSON_MODELS[w['model']]
    c, s = math.cos(w['yaw']), math.sin(w['yaw'])
    sim_helmet.unload(gz, robot)
    gz.create(given_model(given), w['x'] + c * hx - s * hy,
              w['y'] + s * hx + c * hy, hz, w['yaw'] - math.pi / 2)


class Camera:
    """장면 카메라를 옮긴다 (gz 구독이 없는 프로세스에서만 씀)."""

    def __init__(self):
        from gz.transport13 import Node
        self.node = Node()

    def move(self, shot):
        from gz.msgs10.boolean_pb2 import Boolean
        from gz.msgs10.pose_pb2 import Pose
        eye, target = SHOTS[shot]
        pitch, yaw = look(eye, target)
        p = Pose(name='rec_cam')
        p.position.x, p.position.y, p.position.z = eye
        cp, sp, cy, sy = (math.cos(pitch / 2), math.sin(pitch / 2),
                          math.cos(yaw / 2), math.sin(yaw / 2))
        q = p.orientation
        q.w, q.x, q.y, q.z = cp * cy, -sp * sy, sp * cy, cp * sy
        ok, reply = self.node.request('/world/classroom/set_pose', p, Pose, Boolean, 2000)
        return ok and reply.data


def encoder(path, w, h, fps, crf):
    return subprocess.Popen(
        ['ffmpeg', '-y', '-loglevel', 'error', '-f', 'rawvideo', '-pix_fmt', 'rgb24',
         '-s', f'{w}x{h}', '-r', str(fps), '-i', '-', '-c:v', 'libx264', '-preset', 'veryfast',
         '-crf', str(crf), '-pix_fmt', 'yuv420p', str(path)],
        stdin=subprocess.PIPE, start_new_session=True)


def record(out):
    """SIGINT 를 받을 때까지 두 영상을 저장. frames.jsonl 에 칸 번호와 벽시계를 남김(자막 맞추기)."""
    from project_robot_interfaces.msg import RobotStatus
    import rclpy
    from rclpy.node import Node
    from sensor_msgs.msg import Image

    rclpy.init()
    node = Node('battery_demo_record')
    camera, shot = Camera(), ['back']
    pipes = {v: encoder(out / f'{v}.mp4', w, h, FPS, 18) for v, (_, w, h) in VIEWS.items()}
    count, first = dict.fromkeys(VIEWS, 0), []
    index = open(out / 'frames.jsonl', 'w')

    def on_image(view, m):
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        if not first:
            first.append(t)
        target = int(round((t - first[0]) * FPS)) + 1       # 빠진 칸은 같은 그림으로 채움
        while count[view] < target:
            pipes[view].stdin.write(bytes(m.data))
            count[view] += 1
            if view == 'main':
                index.write(json.dumps([count[view], time.monotonic(), shot[0]]) + '\n')

    def on_status(m):
        want = shot_for(m.pose.position.x, m.pose.position.y, shot[0])
        if m.pose_valid and want != shot[0] and camera.move(want):
            shot[0] = want

    for view, (topic, _, _) in VIEWS.items():
        node.create_subscription(Image, topic, lambda m, v=view: on_image(v, m), 5)
    node.create_subscription(RobotStatus, '/robot/status', on_status, 1)
    signal.signal(signal.SIGINT, signal.default_int_handler)
    try:
        while True:
            rclpy.spin_once(node, timeout_sec=0.2)
    except KeyboardInterrupt:
        pass
    index.close()
    for p in pipes.values():
        p.stdin.close()
        p.wait()


def caption(text):
    """기록 문장을 영상 자막으로 (내부 이름·좌표를 뺌)."""
    text = re.sub(r'CCTV 인식: .*', 'CCTV: 안전모 미착용자 발견', text)
    text = re.sub(r'CCTV 확인: .*', 'CCTV: 안전모 착용 확인', text)
    text = re.sub(r'^끝: .*', '임무 완료', text)
    text = re.sub(r' ?\(track\d+\)', '', text)
    text = text.replace('실음', '실음 (선반에서 받음)')
    return re.sub(r'track\d+', '미착용자', re.sub(r'^r1 ', '로봇 ', text))


def spread(events):
    """거의 동시에 난 일은 40칸씩 늦춰 차례로 보여 줌 (아니면 뒤엣것이 앞엣것을 덮어씀)."""
    marks, last = {}, -40
    for i, text in events:
        last = i if i - last > 2 else last + 40
        marks[last] = text
    return marks


def status_line(text, age):
    """자막 한 줄. 일이 끝나고 다시 움직이는 동안(age 칸 뒤)에는 지금 하는 일로 바꿈."""
    later = {'안전모 실음': '안전모를 싣고 미착용자에게 가는 중', '충전 시작': '충전 중',
             '알림 보관': '알림은 보관하고 먼저 충전하러 가는 중', '출동': '안전모 선반으로 가는 중',
             '충전 끝': '충전을 마치고 원래 자리로 가는 중', 'CCTV 확인': '전달을 마치고 원래 자리로 복귀 중'}
    if age > 45:
        for word, line in later.items():
            if word in text:
                return line
    return caption(text)


def battery_at(events, wall):
    """이벤트에 적힌 배터리 사이를 직선으로 이은 값 (자막용)."""
    before = [e for e in events if e['wall'] <= wall] or events[:1]
    after = [e for e in events if e['wall'] > wall] or before[-1:]
    a, b = before[-1], after[0]
    span = b['wall'] - a['wall']
    part = min(1.0, max(0.0, (wall - a['wall']) / span)) if span > 0 else 0.0
    return a['battery']['r1'] + part * (b['battery']['r1'] - a['battery']['r1'])


def compose(out):
    """장면 카메라 + 자막·배터리, CCTV 는 발견·착용 확인 때만 작게 → demo.mp4. 이동 2·안전모 1·충전 8배속."""
    import cv2
    import numpy as np
    from PIL import Image, ImageDraw, ImageFont

    events = json.loads((out / 'scene6.json').read_text())['events']
    frames = [json.loads(line) for line in open(out / 'frames.jsonl')]
    big, mid, small = (ImageFont.truetype(FONT, n) for n in (30, 34, 19))
    caps = {v: cv2.VideoCapture(str(out / f'{v}.mp4')) for v in VIEWS}
    pipe = encoder(out / 'demo.mp4', 1280, 800, 2 * FPS, 20)
    walls = [f[1] for f in frames]

    def frame_of(wall):
        return next((i for i, w in enumerate(walls) if w >= wall), len(walls) - 1)

    start = frame_of(events[0]['wall'])
    marks = spread([(frame_of(e['wall']), e['text']) for e in events])
    hidden = set()
    for i in range(1, len(frames)):
        before, after = TRIM.get((frames[i - 1][2], frames[i][2]), (0, 0))
        hidden.update(range(i - before, i + after))
    slow = [i for i, t in marks.items()
            if any(w in t for w in ('CCTV 인식', '안전모 실음', '안전모 전달'))]
    pip = [i for i, t in marks.items() if 'CCTV' in t]
    text, since, bar, key = '', 0, None, None
    for i, (_, wall, _) in enumerate(frames):
        view = {v: c.read() for v, c in caps.items()}
        if i in marks:
            text, since = marks[i], i
        if i < start or i in hidden or not all(ok for ok, _ in view.values()):
            continue
        near = any(-25 <= i - k <= 45 for k in slow)
        speed = 1 if near else 8 if '충전 시작' in text and i - since > 45 else 2
        if speed == 8 and i % 4:
            continue
        line, level = status_line(text, i - since), round(battery_at(events, wall))
        if (line, level, speed) != key:
            key = (line, level, speed)
            image = Image.new('RGB', (1280, 80), (15, 17, 22))
            draw = ImageDraw.Draw(image)
            draw.text((24, 20), f'배터리 {level}%', font=big, fill=(120, 230, 120)
                      if level >= 37 else (255, 110, 90))
            draw.text((250, 16), line, font=mid, fill=(255, 255, 255))
            draw.text((1262, 52), f'Gazebo 시뮬레이션 · 모의 배터리 · {speed}배속', font=small,
                      fill=(170, 170, 170), anchor='ra')
            bar = np.asarray(image)
        frame = np.empty((800, 1280, 3), np.uint8)
        frame[:720] = cv2.cvtColor(view['main'][1], cv2.COLOR_BGR2RGB)
        frame[720:] = bar
        if any(0 <= i - k <= 60 for k in pip):          # CCTV 영상에서 미착용자 쪽만 확대
            zoom = cv2.resize(view['cctv'][1][:192, 230:486], (400, 300),
                              interpolation=cv2.INTER_CUBIC)
            frame[18:326, 856:1264] = (255, 255, 255)
            frame[22:322, 860:1260] = cv2.cvtColor(zoom, cv2.COLOR_BGR2RGB)
            tag = Image.new('RGB', (150, 30), (15, 17, 22))
            ImageDraw.Draw(tag).text((8, 2), 'CCTV (확대)', font=small, fill=(255, 255, 255))
            frame[22:52, 860:1010] = np.asarray(tag)
        for _ in range(2 if speed == 1 else 1):
            pipe.stdin.write(frame.tobytes())
    pipe.stdin.close()
    pipe.wait()


if __name__ == '__main__':
    if sys.argv[1] == '--live':
        record(Path(sys.argv[2]))
    elif sys.argv[1] == '--helmet':
        helmet(*sys.argv[2:])
        from raspbot_bringup import sim_helmet
        sim_helmet.finish()
    else:
        compose(Path(sys.argv[1]))
