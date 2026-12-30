#!/usr/bin/env python3
"""
통합 시연(상황 10)을 여러 각도에서 촬영한다. 카메라를 켠 채 시연하면 시뮬이 느려져 결과가 달라지므로 나눔:

1. film.py log <폴더>    시연이 도는 동안 로봇·실은 안전모의 위치와 CCTV 인식 영상만 기록 (Ctrl+C 로 끝냄)
2. film.py shoot <폴더> [i/n]  기록한 움직임을 그대로 다시 재생하며 카메라 여러 대로 찍음
3. film.py scenes <폴더> 중요 장면만 초당 30칸으로 한 번 더 찍음
4. film.py cut <폴더> <저장할 곳>  자막을 넣어 확인용·포트폴리오 영상으로 편집
"""
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import sys
import threading
import time
import xml.etree.ElementTree as ET

import numpy as np

sys.path.insert(0, str(Path(__file__).parent))
from battery_demo import PEOPLE, REPO, UNCOVER  # noqa: E402
from record import CLASSROOM, encoder, given_model, look, SHOTS  # noqa: E402

import make_classroom as room  # noqa: E402

RATE = 30                       # 위치 기록 주기 Hz (시뮬 시간)
FPS = 15                        # 촬영 칸 수 (시뮬 1 초당)
SIZE = (1920, 1080)
CAMS = {'top': 1.30, 'hero': 1.15, 'chase_r1': 1.25, 'chase_r2': 1.25,     # 이름: 화각 rad
        'close_a': 1.25, 'close_b': 1.25}
ROBOTS = ('r1', 'r2')
PARK = (20.0, 20.0, 0.0)        # 안 보이게 치워 두는 곳
BARE = (*(w for w in PEOPLE), UNCOVER)          # 안전모를 쓰고 벗는 작업자


def log(out):
    from gz.msgs10.pose_v_pb2 import Pose_V
    from gz.transport13 import Node as GzNode
    import rclpy
    from rclpy.node import Node
    from sensor_msgs.msg import Image
    out.mkdir(parents=True, exist_ok=True)
    poses, index = open(out / 'poses.jsonl', 'w'), open(out / 'labeled.jsonl', 'w')
    last, pipe = [-1.0], encoder(out / 'labeled.mp4', 640, 480, 5, 16)

    def on_poses(m):
        t = m.header.stamp.sec + m.header.stamp.nsec * 1e-9
        if t - last[0] < 1 / RATE - 1e-6:
            return
        last[0] = t
        row = {p.name: [round(v, 4) for v in (p.position.x, p.position.y, p.position.z,
                                              p.orientation.x, p.orientation.y, p.orientation.z,
                                              p.orientation.w)]
               for p in m.pose if p.name in ('r1', 'r2') or p.name.startswith('carried_helmet')}
        poses.write(json.dumps([round(t, 3), time.monotonic(), row]) + '\n')

    def on_image(m):
        pipe.stdin.write(bytes(m.data))
        index.write(json.dumps(m.header.stamp.sec + m.header.stamp.nanosec * 1e-9) + '\n')

    gz = GzNode()
    gz.subscribe(Pose_V, '/world/classroom/dynamic_pose/info', on_poses)
    rclpy.init()
    node = Node('film_log')
    node.create_subscription(Image, '/cctv/labeled', on_image, 10)
    signal.signal(signal.SIGINT, signal.default_int_handler)
    try:
        while True:
            rclpy.spin_once(node, timeout_sec=0.2)
    except KeyboardInterrupt:
        pass
    poses.close()
    index.close()
    pipe.stdin.close()
    pipe.wait()
    from raspbot_bringup import sim_helmet
    sim_helmet.finish()


class Run:
    """기록한 시연: 시뮬 시각마다의 로봇·안전모 위치와 있었던 일."""

    def __init__(self, out):
        rows = [json.loads(line) for line in open(out / 'poses.jsonl')]
        self.t = np.array([r[0] for r in rows])
        wall = np.array([r[1] for r in rows])
        self.pose = {}
        for name in (*ROBOTS, *(f'carried_helmet_{r}' for r in ROBOTS)):
            self.pose[name] = np.array([r[2].get(name, (*PARK, 0, 0, 0, 1)) for r in rows])
        self.events = json.loads((out / 'scene10.json').read_text())['events']
        for e in self.events:
            e['sim'] = float(np.interp(e['wall'], wall, self.t))
        self.start, self.end = self.events[0]['sim'], self.events[-1]['sim']
        self.who = {}                   # track 번호 → 작업자 이름
        for e in self.events:
            if 'CCTV 인식' in e['text']:
                w = e['text'].split()
                self.who[w[4]] = w[w.index('실제') + 1].rstrip(',')
        self.hats = {w: [] for w in BARE}       # 작업자가 안전모를 쓰고 있는 동안 [시작, 끝]
        for e in self.events:
            who = next((n for k, n in self.who.items() if k in e['text']), None)
            if '안전모 전달' in e['text']:       # 실은 안전모가 사라진 때 = 씌운 때
                x = self.pose[f"carried_helmet_{e['text'][:2]}"][:, 0]
                near = (self.t > e['sim'] - 8) & (self.t <= e['sim'] + 1) & (x > 10)
                self.hats[who].append([float(self.t[near][0]) if near.any() else e['sim'], 1e9])
            elif '안전모를 벗음' in e['text']:
                self.hats[who][-1][1] = e['sim']
        self.angle = {r: self.travel(r) for r in ROBOTS}
        self.close = self.close_shots()

    def at(self, name, t):
        """그 시각의 위치 [x y z qx qy qz qw]. 사이는 직선으로 이음."""
        i = min(max(int(np.searchsorted(self.t, t)), 1), len(self.t) - 1)
        a, b = self.pose[name][i - 1], self.pose[name][i]
        if math.dist(a[:2], b[:2]) > 0.5:       # 안전모를 옮긴 순간은 잇지 않음
            return b if t >= self.t[i] else a
        k = np.clip((t - self.t[i - 1]) / (self.t[i] - self.t[i - 1]), 0, 1)
        q = a[3:] + k * (b[3:] * (1 if a[3:] @ b[3:] >= 0 else -1) - a[3:])
        return np.concatenate([a[:3] + k * (b[:3] - a[:3]), q / np.linalg.norm(q)])

    def travel(self, r):
        """따라가는 카메라가 볼 방향: 로봇이 가는 쪽으로 초당 70° 까지만 돌림 (서 있으면 그대로)."""
        xy, out, now, back = self.pose[r][:, :2], [], math.pi / 2, int(RATE * 0.6)
        for i in range(len(xy)):
            d = xy[i] - xy[max(0, i - back)]
            if np.hypot(*d) > 0.06:
                turn = (math.atan2(d[1], d[0]) - now + math.pi) % (2 * math.pi) - math.pi
                now += float(np.clip(turn * 0.08, -1.22 / RATE, 1.22 / RATE))
            out.append(now)
        return np.array(out)

    def chase(self, r, t):
        x, y = self.at(r, t)[:2]
        a = self.angle[r][min(int(np.searchsorted(self.t, t)), len(self.t) - 1)]
        ex = float(np.clip(x - 1.1 * math.cos(a), -4.0, 4.0))
        ey = float(np.clip(y - 1.1 * math.sin(a), -3.7, 3.7))
        z = 0.85 + 0.6 * max(0.0, 1.1 - math.hypot(ex - x, ey - y))     # 벽에 막혀 가까우면 위로
        return (ex, ey, z), (x + 0.35 * math.cos(a), y + 0.35 * math.sin(a), 0.12)

    def close_shots(self):
        """[(이때까지, (눈, 보는 곳) A, B)]. 다음에 일어날 일의 자리를 미리 비춤."""
        shots = []
        for e in self.events:
            text, r = e['text'], e['text'][:2]
            if '안전모 실음' in text:
                pair = SHOTS['shelf'], ((2.65, -2.75, 0.80), (1.75, -3.45, 0.25))
            elif '충전 시작' in text:
                pair = SHOTS['dock'], ((-3.15, -2.80, 0.75), (-1.95, -3.50, 0.10))
            elif '집 도착' in text or '준비됨' in text:
                pair = SHOTS['back'], ((0.35, -2.30, 1.15), (0.35, -3.60, 0.10))
            elif '안전모 전달' in text or '안전모를 벗음' in text:
                who = next(n for k, n in self.who.items() if k in text)
                w = next(w for w in room.WORKERS if w['name'] == who)
                ax = 1.225 if w['x'] > 0 else -1.225
                mid = ((ax + w['x']) / 2, w['y'], 0.55 * room.PERSON_MODELS[w['model']][2])
                far = 1.5 if w['x'] < -2 else 2.4       # worker1 이 앞을 가리지 않게
                pair = ((ax, max(-3.7, w['y'] - 2.4), 1.7), mid), ((ax, w['y'] + far, 1.7), mid)
            elif '고장 감지' in text:
                x, y = self.at(r, e['sim'])[:2]
                pair = ((x, y - 1.5, 0.95), (x, y, 0.1)), ((x, y + 1.5, 0.85), (x, y, 0.1))
            else:
                continue
            shots.append([e['sim'], *pair])
        for a, b in zip(shots, shots[1:] + [[1e9]]):        # 일이 끝나고 4 초까지, 다음 일 5 초 전에는 넘어감
            a[0] += min(4.0, max(0.3, b[0] - 5.0 - a[0]))
        return shots

    def when(self, *words, last=False):
        """이 말이 모두 든 첫(마지막) 기록의 시뮬 시각."""
        found = [e['sim'] for e in self.events if all(w in e['text'] for w in words)]
        return found[-1 if last else 0]

    def scenes(self):
        """중요 장면 {이름: (시작, 끝, 볼 만한 카메라)}."""
        w, close = self.when, ('close_a', 'close_b')
        return {
            '1_출동': (self.start, w('r2 출동') + 5, (*close, 'chase_r2', 'top')),
            '2_안전모_싣기': (w('r2 선반 도착') - 4, w('r2 안전모 실음') + 4, (*close, 'chase_r2')),
            '3_안전모_전달': (w('r2 미착용자 도착') - 5, w('r2 안전모 전달') + 4,
                        (*close, 'chase_r2', 'hero')),
            '4_충전': (w('r2 충전 자리 도착') - 5, w('r2 충전 자리 도착') + 4, (*close, 'chase_r2')),
            '5_대기_장소_복귀': (w('r1 집 도착') - 6, w('r1 집 도착') + 3, (*close, 'chase_r1')),
            '6_다시_벗음_재출동': (w('안전모를 벗음') - 3, w('재인식') + 5, (*close, 'hero')),
            '7_로봇_고장': (w('고장 감지') - 6, w('고장 감지') + 4, (*close, 'chase_r2', 'hero')),
            '8_이어받아_전달': (w('r1 미착용자 도착', last=True) - 5, w('r1 안전모 전달', last=True) + 4,
                         (*close, 'chase_r1', 'hero')),
        }

    def views(self, t):
        _, a, b = next((s for s in self.close if t <= s[0]), self.close[-1])
        return {'top': ((0.0, -0.26, 9.6), (0.0, -0.25, 0.0)),
                'hero': ((0.5, 3.8, 4.3), (0.0, -1.2, 0.0)),
                'chase_r1': self.chase('r1', t), 'chase_r2': self.chase('r2', t),
                'close_a': a, 'close_b': b}


def shoot_whole(out, part='0/1'):
    """전체를 찍음. part 'i/n' 은 n 등분한 i 번째만 (따로 켜서 동시에 찍고 cut 이 이어 붙임)."""
    run, (i, n) = Run(out), map(int, part.split('/'))
    times = np.array_split(np.arange(run.start, run.end, 1 / FPS), n)[i]
    shoot(out, f'views{i}', ('top', 'hero', 'chase_r1', 'chase_r2'), times)


def concat(parts, dest):
    names = dest.with_suffix('.txt')
    names.write_text(''.join(f"file '{p.resolve()}'\n" for p in parts))
    subprocess.run(['ffmpeg', '-y', '-loglevel', 'error', '-f', 'concat', '-safe', '0', '-i', names,
                    '-c', 'copy', '-movflags', '+faststart', dest], check=True)
    names.unlink()


def join_whole(out):
    parts = sorted(out.glob('views[0-9]'))
    (out / 'views').mkdir(exist_ok=True)
    for cam in ('top', 'hero', 'chase_r1', 'chase_r2'):
        concat([p / f'{cam}.mp4' for p in parts], out / 'views' / f'{cam}.mp4')
    times = [t for p in parts for t in json.loads((p / 'times.json').read_text())]
    (out / 'views' / 'times.json').write_text(json.dumps(times))
    return times


def shoot_scenes(out):
    times = [t for a, b, _ in Run(out).scenes().values() for t in np.arange(a, b, 1 / 30)]
    shoot(out, 'scenes', times=times, fps=30)


def quaternion(eye, target):
    pitch, yaw = look(eye, target)
    cp, sp, cy, sy = (math.cos(pitch / 2), math.sin(pitch / 2), math.cos(yaw / 2),
                      math.sin(yaw / 2))
    return -sp * sy, sp * cy, cp * sy, cp * cy


def make_world(dest, homes, cams):
    """재생용 월드: 모두 고정 물체라 기록한 자리로만 움직임. 작업자의 안전모는 따로 뗀 모델."""
    from raspbot_bringup.fleet_world import fleet_world
    from raspbot_bringup.sim_helmet import helmet_sdf
    models = REPO / 'simulation' / 'models'
    root = ET.fromstring(fleet_world((CLASSROOM / 'classroom.sdf').read_text(), homes, models))
    world = root.find('world')
    world.find('physics/max_step_size').text = '0.02'
    world.find('physics/real_time_factor').text = '0'
    for sun in world.iter('cast_shadows'):
        sun.text = 'true'
    for sun in world.iter('direction'):
        sun.text = '-0.10 0.06 -1'          # 벽 그림자가 대기·충전 자리를 덮지 않게 거의 바로 위에서

    def fixed(model):
        for tag in ('plugin', 'static'):
            for e in model.findall(tag):
                model.remove(e)
        for link in model.findall('link'):
            for e in link.findall('sensor') + link.findall('gravity'):
                link.remove(e)
        ET.SubElement(model, 'static').text = 'true'

    for model in world.findall('model'):
        name = model.get('name')
        if name in ROBOTS or name == 'cctv':
            fixed(model)
        elif name in BARE:
            world.remove(model)
            w = next(w for w in room.WORKERS if w['name'] == name)
            world.append(ET.fromstring(room.worker({**w, 'helmet': None})))
    for sdf in [helmet_sdf(f'carried_helmet_{r}') for r in ROBOTS] \
            + [given_model(f'hat_{w}') for w in BARE]:
        model = ET.fromstring(sdf).find('model')
        fixed(model)
        ET.SubElement(model, 'pose').text = '20 20 0 0 0 0'
        world.append(model)
    for cam in cams:
        world.append(ET.fromstring(f"""<model name="cam_{cam}"><static>true</static>
          <pose>0 0 5 0 0 0</pose><link name="link"><sensor name="{cam}" type="camera">
          <always_on>true</always_on><update_rate>100</update_rate><topic>/film/{cam}</topic>
          <camera><horizontal_fov>{CAMS[cam]}</horizontal_fov><image><width>{SIZE[0]}</width>
            <height>{SIZE[1]}</height><format>R8G8B8</format></image>
            <clip><near>0.05</near><far>40</far></clip></camera></sensor></link></model>"""))
    dest.write_text(ET.tostring(root, encoding='unicode'))


def drive():
    """한 줄(물체 자리 목록)을 받을 때마다 옮기고 한 칸 진행. gz 는 구독과 요청을 한 프로세스에서 못 함."""
    from gz.msgs10.boolean_pb2 import Boolean
    from gz.msgs10.pose_v_pb2 import Pose_V
    from gz.msgs10.world_control_pb2 import WorldControl
    from gz.transport13 import Node
    node = Node()
    for line in sys.stdin:
        poses = Pose_V()
        for name, v in json.loads(line).items():
            p = poses.pose.add()
            p.name = name
            p.position.x, p.position.y, p.position.z = v[:3]
            q = p.orientation
            q.x, q.y, q.z, q.w = v[3:]
        good = node.request('/world/classroom/set_pose_vector', poses, Pose_V, Boolean, 5000)[0]
        good &= node.request('/world/classroom/control', WorldControl(pause=True, multi_step=1),
                             WorldControl, Boolean, 5000)[0]
        print('ok' if good else 'fail', flush=True)


def shoot(out, folder, cams=tuple(CAMS), times=(), fps=FPS):
    """기록을 재생하며 cams 를 한 번에 찍어 <folder>/<카메라>.mp4 로 남긴다."""
    from gz.msgs10.image_pb2 import Image
    from gz.transport13 import Node
    from battery_demo import HOMES
    run, dest = Run(out), out / folder
    dest.mkdir(exist_ok=True)
    make_world(dest / 'world.sdf', HOMES, cams)
    os.environ['GZ_PARTITION'] = f'film_{os.getpid()}'
    server = subprocess.Popen(['gz', 'sim', '-s', '--headless-rendering', str(dest / 'world.sdf')],
                              stdout=open(dest / 'gz.log', 'w'), stderr=subprocess.STDOUT,
                              start_new_session=True)
    hand = subprocess.Popen([sys.executable, __file__, 'drive'], stdin=subprocess.PIPE,
                            stdout=subprocess.PIPE, text=True)
    got, ready, node = {}, threading.Condition(), Node()

    def on_image(cam, m):
        with ready:
            got[cam] = m.data
            ready.notify()
    for cam in cams:
        node.subscribe(Image, f'/film/{cam}', lambda m, c=cam: on_image(c, m))

    def frame(t, patience):
        with ready:
            got.clear()
        poses = {n: [float(v) for v in run.at(n, t)] for n in run.pose}
        for w in BARE:
            on = any(a <= t < b for a, b in run.hats[w])
            p = next(p for p in room.WORKERS if p['name'] == w)
            hx, hy, hz = room.PERSON_MODELS[p['model']]
            c, s, yaw = math.cos(p['yaw']), math.sin(p['yaw']), p['yaw'] - math.pi / 2
            poses[f'hat_{w}'] = [p['x'] + c * hx - s * hy, p['y'] + s * hx + c * hy, hz, 0, 0,
                                 math.sin(yaw / 2), math.cos(yaw / 2)] if on else [*PARK, 0, 0, 0, 1]
        views = run.views(t)
        for cam in cams:
            poses[f'cam_{cam}'] = [*map(float, views[cam][0]), *quaternion(*views[cam])]
        hand.stdin.write(json.dumps(poses) + '\n')
        hand.stdin.flush()
        if hand.stdout.readline().strip() != 'ok':
            return None
        with ready:
            return dict(got) if ready.wait_for(lambda: len(got) == len(cams), patience) else None

    pipes = {c: encoder(dest / f'{c}.mp4', *SIZE, fps, 18) for c in cams}
    began = time.monotonic()
    try:
        warm = 0
        while warm < 5:                 # 모델·그림을 다 읽을 때까지. 처음 몇 칸은 버림
            warm += frame(times[0], 3.0) is not None
            if time.monotonic() - began > 120 or server.poll() is not None:
                raise RuntimeError(f'재생용 Gazebo 가 안 켜짐 ({dest}/gz.log)')
        began = time.monotonic()
        for i, t in enumerate(times):
            images = frame(t, 20.0) or frame(t, 20.0)
            if images is None:
                raise RuntimeError(f'{i}번째 칸에서 영상이 안 옴')
            for c in cams:
                pipes[c].stdin.write(images[c])
            if i % 150 == 149:
                print(f'{i + 1}/{len(times)}칸, 초당 {(i + 1) / (time.monotonic() - began):.1f}칸',
                      flush=True)
    finally:
        hand.stdin.close()
        for p in pipes.values():
            p.stdin.close()
            p.wait()
        os.killpg(server.pid, signal.SIGINT)
        try:
            server.wait(10)
        except subprocess.TimeoutExpired:
            os.killpg(server.pid, signal.SIGKILL)
    (dest / 'times.json').write_text(json.dumps([round(float(t), 3) for t in times]))
    print(f'끝: {len(times)}칸, {time.monotonic() - began:.0f}초', flush=True)
    sys.stdout.flush()
    os._exit(0)


def sync_cctv(out, times):
    """초당 5 장쯤인 CCTV 인식 영상을 촬영한 칸 시각에 맞춰 다시 씀 (칸마다 그때까지의 마지막 장면)."""
    stamps = np.array([json.loads(line) for line in open(out / 'labeled.jsonl')])
    want = np.clip(np.searchsorted(stamps, times, side='right') - 1, 0, len(stamps) - 1)
    size, now, frame = 640 * 480 * 3, -1, None
    read = subprocess.Popen(['ffmpeg', '-loglevel', 'error', '-i', out / 'labeled.mp4', '-f',
                             'rawvideo', '-pix_fmt', 'rgb24', '-'], stdout=subprocess.PIPE)
    pipe = encoder(out / 'views' / 'cctv.mp4', 640, 480, FPS, 16)
    for i in want:
        while now < i:
            frame, now = read.stdout.read(size) or frame, now + 1
        pipe.stdin.write(frame)
    pipe.stdin.close()
    pipe.wait()
    read.kill()


def ass(path, lines):
    """자막 파일. lines = [(시작, 끝, 모양, 글)]. 모양: Note 아래 설명, Side 왼쪽 아래(근접용), Info 왼쪽 위, Tag 오른쪽 위, Title 가운데."""
    def clock(t):
        return f'{int(t // 3600)}:{int(t % 3600 // 60):02}:{t % 60:05.2f}'
    style = ('Style: {},Malgun Gothic,{},&H00FFFFFF,&H00FFFFFF,&H90000000,&H90000000,1,0,0,0,'
             '100,100,0,0,3,10,0,{},40,40,{},1')
    path.write_text('\n'.join([
        '[Script Info]', 'ScriptType: v4.00+', 'PlayResX: 1920', 'PlayResY: 1080',
        'WrapStyle: 0', '', '[V4+ Styles]',
        'Format: Name,Fontname,Fontsize,PrimaryColour,SecondaryColour,OutlineColour,BackColour,'
        'Bold,Italic,Underline,StrikeOut,ScaleX,ScaleY,Spacing,Angle,BorderStyle,Outline,Shadow,'
        'Alignment,MarginL,MarginR,MarginV,Encoding',
        style.format('Note', 46, 2, 56), style.format('Side', 46, 1, 56), style.format('Info', 32, 7, 34),
        style.format('Tag', 28, 9, 34), style.format('Title', 64, 5, 0), '', '[Events]',
        'Format: Layer,Start,End,Style,Name,MarginL,MarginR,MarginV,Effect,Text',
        *(f'Dialogue: 0,{clock(a)},{clock(b)},{kind},,0,0,0,,{text}' for a, b, kind, text in lines)
    ]))
    return f"ass='{path}':fontsdir='{path.parent}/font'"


def battery(run, r, t):
    """배터리 %. 기록은 일이 있을 때마다라 그 사이는 직선으로 이음."""
    return np.interp(t, [e['sim'] for e in run.events], [e['battery'][r] for e in run.events])


def facts(run, a, b, note='Note'):
    """a~b 초 구간의 시각·배터리와 있었던 일 자막."""
    lines = []
    for t in np.arange(a, b, 1.0):
        s = int(t - run.start)
        lines.append((t - a, min(t + 1, b) - a, 'Info', f'{s // 60:02}:{s % 60:02}   배터리  '
                      + '   '.join(f'{r} {battery(run, r, t):.0f}%' for r in ROBOTS)))
    for e, after in zip(run.events, [*run.events[1:], {'sim': 1e9}]):
        x, y = max(a, e['sim']), min(b, after['sim'], e['sim'] + 8)
        if y - x > 0.05:
            lines.append((x - a, y - a, note, e['text']))
    return lines


def ffmpeg(inputs, graph, dest, fps):
    subprocess.run(['ffmpeg', '-y', '-loglevel', 'error', *map(str, inputs), '-filter_complex',
                    graph + ',format=yuv420p[v]', '-map', '[v]', '-r', str(fps), '-c:v', 'libx264',
                    '-preset', 'veryfast', '-crf', '20', '-threads', '3', '-movflags', '+faststart',
                    str(dest)], check=True)


KOREAN = {'cctv': 'CCTV 인식', 'top': '천장', 'hero': '대각선', 'chase_r1': 'r1 따라가기',
          'chase_r2': 'r2 따라가기', 'close_a': '근접 1', 'close_b': '근접 2'}
SIM = 'Gazebo 시뮬레이션 · 모의 배터리'


def cut(out, dest):
    """확인용(전체 4분할, 장면별 각도별)과 포트폴리오용(전체 4배속, 하이라이트) 편집."""
    from concurrent.futures import ThreadPoolExecutor
    run, tmp = Run(out), out / 'cut'
    (tmp / 'font').mkdir(parents=True, exist_ok=True)
    font = tmp / 'font' / 'malgunbd.ttf'
    if not font.exists():
        font.symlink_to('/mnt/c/Windows/Fonts/malgunbd.ttf')
    check, show = dest / '확인용', dest / '포트폴리오'
    (check / '장면별').mkdir(parents=True, exist_ok=True)
    show.mkdir(exist_ok=True)
    whole = join_whole(out)
    sync_cctv(out, whole)
    fine, at = json.loads((out / 'scenes' / 'times.json').read_text()), {}
    starts = [0] + [i for i in range(1, len(fine)) if not 0 < fine[i] - fine[i - 1] < 0.1]
    for i, j in zip(starts, [*starts[1:], len(fine)]):
        at[i / 30] = (fine[i], fine[j - 1])

    def source(cam, t, length):
        """그 시각의 영상 (파일, 파일 안 위치). 30 칸짜리 장면 촬영이 있으면 그것을 씀."""
        if cam != 'cctv':
            for pos, (a, b) in at.items():
                if a - 0.05 <= t and t + length <= b + 0.1:
                    return out / 'scenes' / f'{cam}.mp4', pos + max(0.0, t - a)
        return out / 'views' / f'{cam}.mp4', t - whole[0]

    def clip(cam, t, length):
        path, pos = source(cam, t, length)
        return ['-ss', f'{pos:.3f}', '-t', f'{length:.3f}', '-i', path]
    # 1920x1080 에 맞춤. CCTV 는 4:3 이라 양옆이 검게 남음
    fit = ('scale=1920:1080:force_original_aspect_ratio=decrease,'
           'pad=1920:1080:(ow-iw)/2:(oh-ih)/2,setsar=1')
    jobs = []

    # 확인용: 전체 4분할
    quad, end = ('top', 'cctv', 'chase_r1', 'chase_r2'), whole[-1]
    tags = ass(tmp / 'quad.ass', facts(run, whole[0], end))
    names = {c: ass(tmp / f'name_{c}.ass', [(0, 9999, 'Tag', rf'{{\fs60}}{KOREAN[c]}')]) for c in quad}
    graph = ';'.join(f'[{i}:v]{fit},{names[c]},scale=960:540[q{i}]' for i, c in enumerate(quad))
    graph += f';[q0][q1][q2][q3]xstack=inputs=4:layout=0_0|w0_0|0_h0|w0_h0,{tags}'
    jobs.append(([a for c in quad for a in ('-i', out / 'views' / f'{c}.mp4')], graph,
                 check / '전체_4분할.mp4', FPS))

    # 확인용: 중요 장면 × 각도
    for name, (a, b, cams) in run.scenes().items():
        for cam in ('cctv', *cams):
            text = ass(tmp / f'{name}_{cam}.ass',
                       [*facts(run, a, b, 'Side' if 'close' in cam else 'Note'),
                        (0, b - a, 'Tag', KOREAN[cam])])
            place = fit.replace('(ow-iw)/2', 'ow-iw') if cam == 'cctv' else fit      # 글씨가 라벨을 안 가리게
            jobs.append((clip(cam, a, b - a), f'[0:v]{place},{text}',
                         check / '장면별' / f'{name}_{KOREAN[cam].replace(" ", "_")}.mp4', 30))

    # 포트폴리오: 전체 4배속 (대각선 + CCTV)
    lines = [(a / 4, b / 4, k, x) for a, b, k, x in facts(run, whole[0], end) if k == 'Info']
    for a, b, text in story(run):
        lines.append(((a - whole[0]) / 4, (min(b, end) - whole[0]) / 4, 'Note', text))
    text = ass(tmp / 'fast.ass', lines + [(0, 9999, 'Tag', f'4배속 · {SIM}')])
    jobs.append((['-i', out / 'views' / 'hero.mp4', '-i', out / 'views' / 'cctv.mp4'],
                 '[0:v]setpts=PTS/4[a];[1:v]setpts=PTS/4,scale=560:-1,pad=iw+6:ih+6:3:3:white[b];'
                 f'[a][b]overlay=W-w-34:100,{text}', show / '전체_4배속.mp4', 30))

    # 포트폴리오: 하이라이트
    parts, note = [], tmp / 'parts'
    note.mkdir(exist_ok=True)
    done = sum('안전모 전달' in e['text'] for e in run.events)
    cards = [(4, r'2대의 로봇이 안전모를 배달합니다\N{\fs36}CCTV 인식 → 출동 → 전달 → 충전 → 고장 시 이어받기'
              rf'\N{{\fs28}}{SIM}'),
             (5, rf'사람 개입 없이 {(run.end - run.start) / 60:.0f}분 연속 시연, 안전모 전달 {done}건'
              rf'\N{{\fs28}}{SIM} · 싣기와 착용은 시뮬에서 자동 처리')]
    for i, (secs, text) in ((0, cards[0]), (99, cards[1])):
        parts.append(note / f'{i:02}.mp4')
        jobs.append((['-f', 'lavfi', '-i', f'color=0x15202b:s=1920x1080:r=30:d={secs}'],
                     f"[0:v]{ass(tmp / f'card{i}.ass', [(0, secs, 'Title', text)])}", parts[-1], 30))
    for i, (cam, t, length, speed, text) in enumerate(highlight(run), 1):
        name = ass(tmp / f'part{i}.ass', [(0, 99, 'Side' if 'close' in cam else 'Note', text), (
            0, 99, 'Tag', SIM + (f' · {speed}배속' if speed > 1 else ''))])
        parts.append(note / f'{i:02}.mp4')
        jobs.append((clip(cam, t, length), f'[0:v]setpts=PTS/{speed},{fit},{name}', parts[-1], 30))
    with ThreadPoolExecutor(3) as pool:
        list(pool.map(lambda j: ffmpeg(*j), jobs))
    concat(sorted(parts), show / '하이라이트.mp4')
    print(f'{dest}: 확인용 {1 + len(list((check / "장면별").glob("*.mp4")))}개, 포트폴리오 2개')


def story(run):
    """4배속 전체 영상의 설명 [(시작, 끝, 글)]."""
    w = run.when
    marks = [
        (run.start, 'CCTV 가 안전모 미착용 3명을 찾고, 두 로봇이 나눠 출동'),
        (w('r2 안전모 전달'), 'r2 전달 완료, r1 은 다음 사람에게'),
        (w('r1 안전모 전달'), '배터리가 적은 r2 부터 충전, r1 은 집에서 차례 대기'),
        (w('r2 충전 끝'), 'r2 가 남은 1명에게 출동, r1 은 이어서 충전'),
        (w('r1 충전 끝'), 'r1 충전 100%, r2 는 마지막 전달'),
        (w('CCTV 확인: track2'), '할 일이 없으면 대기 장소로 돌아감'),
        (w('안전모를 벗음'), '한 명이 안전모를 벗음 → CCTV 가 다시 찾아 출동'),
        (w('고장 감지'), 'r2 고장(모의) → r1 이 하던 일을 이어받음'),
        (w('r1 안전모 전달', last=True), '이어받은 전달 완료, 대기 장소로 복귀'), (run.end, '')]
    assert marks == sorted(marks), '설명 순서가 시간과 안 맞음 (자막이 겹침)'
    return [(a, b, text) for (a, text), (b, _) in zip(marks, marks[1:])]


def highlight(run):
    """하이라이트 조각 [(카메라, 시작 시각, 길이, 배속, 글)]."""
    w = run.when
    return [
        ('cctv', run.start, 5, 1, 'CCTV 가 안전모 미착용 작업자를 찾음'),
        ('close_b', w('r2 출동') - 0.5, 5, 1, '두 로봇이 작업자를 나눠 맡아 출동'),
        ('close_a', w('r2 안전모 실음') - 3, 6, 1, '선반에서 안전모를 실음'),
        ('chase_r2', w('r2 안전모 실음') + 6, 14, 2, '통로를 따라 작업자에게 이동'),
        ('close_a', w('r2 안전모 전달') - 3, 6, 1, '작업자에게 안전모 전달'),
        ('cctv', w('착용', 'CCTV 확인: track3') - 3, 5, 1, 'CCTV 로 착용까지 확인해야 완료'),
        ('close_b', w('r2 충전 자리 도착') - 4, 7, 1, '배터리가 부족하면 스스로 충전 자리로'),
        ('chase_r2', w('r2 집 도착') - 7, 8, 2, '할 일이 없으면 대기 장소에서 기다림'),
        ('cctv', w('안전모를 벗음') - 2, 6, 1, '안전모를 다시 벗으면 CCTV 가 알아챔'),
        ('close_a', w('고장 감지') - 5, 8, 1, '배달 중이던 r2 고장 (모의)'),
        ('chase_r1', w('r1 안전모 실음', last=True) + 6, 16, 2, 'r1 이 하던 일을 이어받음'),
        ('close_b', w('r1 안전모 전달', last=True) - 3, 6, 1, '이어받은 로봇이 전달 완료'),
        ('hero', w('r1 안전모 전달', last=True) - 1, 5, 1, '모든 작업자 안전모 착용'),
    ]


if __name__ == '__main__':
    if sys.argv[1] == 'drive':
        drive()
        sys.exit()
    if sys.argv[1] == 'cut':
        cut(Path(sys.argv[2]), Path(sys.argv[3]))
        sys.exit()
    {'log': log, 'shoot': shoot_whole, 'scenes': shoot_scenes}[sys.argv[1]](
        Path(sys.argv[2]), *sys.argv[3:])
