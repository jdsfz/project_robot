#!/usr/bin/env python3
"""
배터리 상황 시연: CCTV 알림 → 배터리를 보고 로봇 고르기 → 선반 → 미착용자 → 집 (로봇 2대 + Nav2).

실행: python3 tools/battery_demo/battery_demo.py [상황 번호 ...] [--gui]
로봇 고르기·충전 규칙은 C 에 요청한 것을 보여 주는 시연용이고 C 의 robot_mission 을 대신하지 않는다.
모두 Gazebo 에서 돌고(6 만 로봇 1대) --mock 이면 1~5 를 모의 로봇과 RViz 로 돌린다.
상황 1~5 의 CCTV 알림은 모의(작업자 좌표를 그대로 씀). 상황 6·9·10 은 B 의 CCTV 인식
(/perception/cctv/observations)이 확정한 미착용자에게 간다.
상황 10 은 통합 시험: 3명 미착용 → 둘 다 출동 → 돌아오며 차례로 충전 → 전원 착용 뒤 순찰 → 벗은 사람에게 다시 전달
→ 그 로봇이 고장 → 남은 로봇이 이어받음.
로봇 고장(10~12)은 비상 정지로 흉내 내고, 고장인지는 /robot/status 의 정지 사유로 알아낸다.
적재·수령 확인은 2 초 기다리는 것으로 대신한다.
"""
import argparse
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import sys
import time

REPO = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO / 'simulation' / 'examples' / 'classroom'))
import make_classroom as room  # noqa: E402

JOB, BACK = 25.0, 12.0          # 이번 일 + 돌아갈 양 % (사용자 결정 12-24)
FULL = 80.0                     # 충전을 끝내는 % (제안값, C 와 미합의)
SPEED = 8.0                     # 배터리 배속: 이동 24 %/분 → 일 한 번이 위의 값과 비슷해짐
PAIR_SPEED = 6.0                # 상황 1~5 를 Gazebo 로 돌릴 때. 일 한 번이 JOB + BACK 과 비슷해짐
GAZEBO_SPEED = 3.0              # 상황 6·9. 배터리는 시뮬 시간으로 닳음
BODY = (0.105, 0.083)           # 차체 절반 크기 m (nav2.yaml footprint)
WAIT = 0.5 * SPEED              # 앞에 일이 하나 있을 때 기다리며(약 1 분) 쓰는 %
PER_M = 1 / 3                   # 1 m 가는 데 쓰는 % (배속 1). 상황 5 실측: 6 배속에 4.6 m 9.5 %
NEAR = 2.1                      # 집에서 선반까지 m. JOB 은 여기서 출발할 때의 값
DETOUR = 9.6                    # 고장난 로봇이 통로를 막으면 다른 통로로 왕복하며 더 가는 m
CLEAR = 1.0                     # 선반·충전 자리에서 다른 로봇이 이만큼(m) 떨어져야 들어감
APART = 0.6                     # 두 로봇의 갈 길이 이보다(m) 가까우면 나중 로봇은 출발을 미룸
AISLE_X = (-1.225, 1.225)       # 세로 통로 가운데 (make_classroom.py 랙 배치)
AISLE_Y = [room.FIRST_ROW_Y - room.ROW_GAP * (i + 0.5) for i in range(3)]   # 랙 줄 사이 가운데
# 순찰: 두 세로 통로를 한 방향으로 돎 (같은 방향이라 마주치지 않음). 오른쪽 뒤 → 오른쪽 앞 → 왼쪽 앞 → 왼쪽 뒤
PATROL = [(AISLE_X[1], -2.9, math.pi / 2), (AISLE_X[1], 2.3, math.pi),
          (AISLE_X[0], 2.3, -math.pi / 2), (AISLE_X[0], -2.9, 0.0)]
RECORD = Path(__file__).with_name('record.py')
VENV = Path(os.environ.get('PPE_VENV', Path.home() / 'venvs' / 'ppe-train'))
HOMES = {'r1': (0.0, -3.54, 1.571), 'r2': (0.7, -3.54, 1.571)}   # two_robots.launch.py STARTS 와 같음
PEOPLE = {w['name']: (w['x'], w['y']) for w in room.WORKERS if w['helmet'] is None}

# 이름, 규칙을 쓰나, 시작 배터리, 알림(작업자)
W2, W4 = 'worker2_no_helmet', 'worker4_no_helmet'
SCENES = {
    1: ('둘 다 충분', True, {'r1': 80, 'r2': 80}, [W2]),
    2: ('가까운 r2 가 부족, 규칙 없음', False, {'r1': 80, 'r2': 14}, [W2]),
    3: ('가까운 r2 가 부족, 규칙 있음', True, {'r1': 80, 'r2': 14}, [W2]),
    4: ('둘 다 부족, 충전 자리 1개', True, {'r1': 30, 'r2': 14}, [W2]),
    5: ('알림 2건, 한 대만 충분', True, {'r1': 60, 'r2': 14}, [W2, W4]),
    6: ('Gazebo 1대: CCTV 인식 → 충전 → 전달', True, {'r1': 30}, None),    # None = CCTV 인식으로 받음
    9: ('Gazebo 2대: CCTV 인식 → 로봇 고르기 → 전달, 다른 로봇은 충전', True,
        {'r1': 30, 'r2': 80}, None),        # 7·8 은 작업자 이동 시연용으로 비워 둠
    10: ('통합: 3명 미착용 → 전달 → 차례로 충전 → 순찰 → 다시 전달 중 고장 → 이어받기', True,
         {'r1': 50, 'r2': 45}, None),
    11: ('전달하러 가던 로봇 고장 → 다른 로봇이 이어받음', True, {'r1': 80, 'r2': 80}, [W4]),
    12: ('알림 2건, 한 대 고장, 남은 로봇은 충전 중 → 충전 뒤 둘 다 이어받음', True,
         {'r1': 30, 'r2': 80}, [W2, W4]),
}
BREAKS = {10: 4, 11: 1, 12: 1}  # 상황: 몇 번째 출동한 로봇이 고장나나
BREAK_AT = 2.0                  # 안전모를 싣고 선반에서 이만큼(m) 갔을 때 고장
WHOLE = 10                      # 통합 시험 번호
UNCOVER = 'worker3_helmet'      # 통합 시험에서 처음부터 안전모를 벗겨 둘 작업자 (월드에는 미착용이 2명뿐)


def required(ahead):
    """일을 받는 데 필요한 배터리 %. ahead = 먼저 선반으로 간 일의 수."""
    return JOB + BACK + WAIT * ahead


def farther(at, blocked, speed):
    """집이 아닌 곳에서 출발하거나 길이 막혀 더 가는 만큼의 배터리 %. 랙 때문에 가로·세로로 감."""
    walk = abs(at[0] - room.HELMET_POSE[0]) + abs(at[1] - room.HELMET_POSE[1])
    return PER_M * speed * (max(0.0, walk - NEAR) + (DETOUR if blocked else 0.0))


def pick(battery, idle, distance, ahead, use_rule=True, more=None):
    """쉬는 로봇 중 (배터리가 되는) 가장 가까운 로봇. 없으면 None. 배터리를 모르면(NaN) 안 보냄."""
    more = more or {}
    ok = [r for r in idle if not use_rule or battery[r] >= required(ahead) + more.get(r, 0.0)]
    return min(ok, key=lambda r: (distance[r], r), default=None)


def next_to_charge(battery, idle, more=None):
    """충전 자리가 비었을 때 보낼 로봇: 일을 못 받는 로봇 중 가장 적게 남은 것."""
    more = more or {}
    low = [r for r in idle if battery[r] < required(0) + more.get(r, 0.0)]
    return min(low, key=lambda r: battery[r], default=None)


def can_take(plan):
    """새 일을 받을 수 있는 로봇: 쉬는 중이거나 집으로 가는 일만 남음 (충전 뒤 집에 들르지 않고 바로 출동)."""
    return [r for r, steps in plan.items() if all(name in ('집', '순찰') for name, _ in steps)]


def next_corner(x, y):
    """지금 자리에서 순찰 방향으로 다음 모퉁이."""
    if y < -2.5:
        return PATROL[0] if x < 0.9 else PATROL[1]
    if x > 0 and y < 1.9:
        return PATROL[1]
    return PATROL[2] if x > -0.9 else PATROL[3]


def paths_meet(a, b):
    """두 (출발, 도착) 직선이 APART 안으로 가까워지나. 마주 보고 가면 둘 다 멈춰 못 움직임 (12-28)."""
    # shortcut: 실제 경로가 아닌 직선으로 봄. 랙을 돌아가는 길끼리 마주치면 Nav2 계획 경로로 바꿀 것
    def points(path):
        (x0, y0), (x1, y1) = path
        return [(x0 + (x1 - x0) * i / 20, y0 + (y1 - y0) * i / 20) for i in range(21)]
    return any(math.dist(p, q) < APART for p in points(a) for q in points(b))


def sim_speed(marks):
    """[(시뮬 시각, 벽시계), …] 의 처음과 끝으로 잰 시뮬 배속. 1 이면 실제 시간과 같음."""
    if len(marks) < 2 or marks[-1][1] <= marks[0][1]:
        return None
    return round((marks[-1][0] - marks[0][0]) / (marks[-1][1] - marks[0][1]), 2)


def body_gap(a, b):
    """두 로봇 (x, y, yaw) 의 차체 사이 간격 m. 0 이면 닿음."""
    def one_way(p, q):          # p 의 네 모서리에서 q 의 차체까지
        gaps = []
        for sx, sy in ((1, 1), (1, -1), (-1, -1), (-1, 1)):
            c, s = math.cos(p[2]), math.sin(p[2])
            dx = p[0] + sx * BODY[0] * c - sy * BODY[1] * s - q[0]
            dy = p[1] + sx * BODY[0] * s + sy * BODY[1] * c - q[1]
            c, s = math.cos(q[2]), math.sin(q[2])
            gaps.append(math.hypot(max(0.0, abs(dx * c + dy * s) - BODY[0]),
                                   max(0.0, abs(dy * c - dx * s) - BODY[1])))
        return min(gaps)
    return min(one_way(a, b), one_way(b, a))


def robot_ahead(me, target, other):
    """나보다 앞(목적지 쪽)에 다른 로봇이 있나. 서 있는 로봇의 자리로 순찰 가면 서로 기다리다 막힘 (12-29)."""
    return math.dist(other, target) < math.dist(me, target) \
        and paths_meet((me, target), (other, other))


def stop_pose(x, y, broken=()):
    """사람 옆 통로에서 사람을 보고 서는 자리. 고장난 로봇(자리 목록)이 거기 있으면 통로를 따라 비켜 섬."""
    ax = min(AISLE_X, key=lambda a: abs(a - x))
    ay = min(AISLE_Y, key=lambda a: abs(a - y))     # 인식 위치가 조금 틀려도 랙에 안 붙게
    if any(math.dist((ax, ay), b) < APART for b in broken):
        ay = max((ay - APART, ay + APART), key=lambda y: min(math.dist((ax, y), b) for b in broken))
        return ax, ay, math.atan2(y - ay, x - ax)
    return ax, ay, 0.0 if x > ax else math.pi


def dashboard(robots):
    """D 의 대시보드(http://127.0.0.1:8080)와, 그 CCTV 칸에 보일 라벨 영상을 띄울 명령."""
    many = len(robots) > 1
    values = {'cctv_topic': '/cctv/labeled',
              'cctv_observations_topic': '/perception/cctv/observations',
              'robots': list(robots), 'robot_names': [r.upper() for r in robots],
              'robot_prefixes': [f'/{r}' if many else '' for r in robots]}
    # ros2 run 은 SIGINT 를 노드에 전하지 않아 상황마다 20 초씩 늦게 꺼지므로 실행 파일을 바로 띄움
    console = REPO / 'install' / 'robot_console' / 'lib' / 'robot_console' / 'console_node'
    return [(['python3', str(Path(__file__).with_name('label_view.py'))], {}),
            ([str(console), '--ros-args', '--params-file',
              str(REPO / 'src' / 'robot_console' / 'config' / 'console.yaml'),
              *(a for k, v in values.items() for a in ('-p', f'{k}:={v}'))], {})]


def commands(number, gui, start, out, record=False, mock=False, board=False):
    """이 상황에 띄울 (명령, 추가 환경 변수) 목록."""
    if mock:
        return [(['ros2', 'launch', 'raspbot_bringup', 'two_robots.launch.py',
                  f'rviz:={str(gui).lower()}', f'battery_speed:={SPEED}',
                  *(f'{r}_battery:={float(b)}' for r, b in start.items())], {})]
    site = VENV / 'lib' / 'python3.12' / 'site-packages'
    cctv = (['ros2', 'launch', 'robot_perception', 'cctv_perception.launch.py'],
            {'PYTHONPATH': f"{os.environ.get('PYTHONPATH', '')}:{site}"})
    extra = dashboard(start) if board else []
    if len(start) > 1:
        return [(['ros2', 'launch', 'raspbot_bringup', 'two_robots_gazebo.launch.py',
                  f'gui:={str(gui).lower()}', 'rviz:=false',
                  f'battery_speed:={GAZEBO_SPEED if number == 9 else PAIR_SPEED}',
                  *(f'{r}_battery:={float(b)}' for r, b in start.items())], {}),
                # 모의 알림 상황도 라벨을 보려면 인식이 필요함
                *([cctv] if board or SCENES[number][3] is None else []), *extra]
    from record import make_world       # 장면 카메라와 씌워 줄 안전모를 넣은 월드 사본
    extra += [(['ros2', 'run', 'ros_gz_image', 'image_bridge', '/rec/main'], {}),
              (['python3', str(RECORD), '--live', str(out)], {})] if record else []
    return [(['ros2', 'launch', 'raspbot_bringup', 'sim.launch.py',
              f"world:={make_world(out / 'world.sdf')}",
              f"gz_flags:={'-r' if gui else '-r -s'}", f"battery:={float(start['r1'])}",
              f'battery_speed:={GAZEBO_SPEED / 2 if record else GAZEBO_SPEED}'], {}),
            (['ros2', 'launch', 'raspbot_bringup', 'nav.launch.py'], {}),
            cctv, *extra]


def run_scene(number, args):
    """Launch 를 띄우고 상황 하나를 끝까지 돌려 결과 dict 를 돌려준다."""
    from action_msgs.msg import GoalStatus
    from nav2_msgs.action import NavigateToPose
    from nav_msgs.msg import Odometry
    from project_robot_interfaces.msg import PpeState, RobotStatus, TargetObservationArray
    import rclpy
    from rclpy.action import ActionClient
    from rclpy.qos import qos_profile_sensor_data
    from std_msgs.msg import Bool
    from std_srvs.srv import Trigger
    from visualization_msgs.msg import Marker, MarkerArray

    title, use_rule, start, alerts = SCENES[number]
    gazebo, whole = not args.mock, number == WHOLE
    speed = SPEED if args.mock else GAZEBO_SPEED if number in (6, 9) else PAIR_SPEED
    limit = args.limit or (2400.0 if whole else 1200.0)
    if gazebo and len(start) > 1:               # 이 노드와 CCTV 인식도 launch 와 같은 통신 설정으로
        os.environ['FASTRTPS_DEFAULT_PROFILES_FILE'] = str(
            REPO / 'src' / 'raspbot_bringup' / 'config' / 'fastdds_udp.xml')
    log = open(args.out / f'scene{number}_launch.log', 'w')
    launches = [subprocess.Popen(
        command, env={**os.environ, **env}, stdout=log, stderr=subprocess.STDOUT,
        start_new_session=True,
        preexec_fn=lambda: signal.signal(signal.SIGINT, signal.default_int_handler))
        for command, env in commands(number, args.gui, start, args.out, args.record, args.mock,
                                     args.dashboard)]
    rclpy.init()
    node = rclpy.create_node('battery_demo')
    result = {'scene': number, 'title': title, 'rule': use_rule, 'start': start, 'events': []}
    t0 = time.monotonic()
    status, clients, stops, nav_active = {}, {}, {}, {}
    # 1대 월드(상황 6)는 대기 구역이 원래 자리 그대로
    homes = {r: HOMES[r] if len(start) > 1 else room.STANDBY_POSE for r in start}
    for r in homes:
        ns = f'/{r}' if len(homes) > 1 else ''      # 1대면 접두어 없음 (D-A2)
        node.create_subscription(RobotStatus, f'{ns}/robot/status',
                                 lambda m, r=r: status.__setitem__(r, m), 10)
        clients[r] = ActionClient(node, NavigateToPose, f'{ns}/navigate_to_pose')
        nav_active[r] = node.create_client(Trigger,
                                           f'{ns}/lifecycle_manager_navigation/is_active')
        stops[r] = node.create_publisher(Bool, f'{ns}/safety/estop', 10)
    sim_time = []                       # [(시뮬 시각, 벽시계)] 처음과 마지막. 시뮬이 느려졌는지 결과에 남김

    def on_odom(m):
        sim_time[1:] = [(m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, time.monotonic())]
    node.create_subscription(Odometry, '/r1/odom' if len(homes) > 1 else '/odom', on_odom,
                             qos_profile_sensor_data)
    markers = node.create_publisher(MarkerArray, '/fleet/markers', 10)

    def spin(seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.05)
        for p in launches:
            if p.poll() is not None:
                raise RuntimeError(f"launch 가 먼저 끝남: {' '.join(p.args[:4])} (코드 {p.returncode})")

    def move_helmet(*what):
        # Gazebo 안전모를 받침판에 싣거나 사람에게 씌움. 끝날 때까지 로봇은 그 자리에 서 있음
        p = subprocess.Popen(['python3', str(RECORD), '--helmet', *what],
                             stdout=log, stderr=subprocess.STDOUT)
        while p.poll() is None:
            spin(0.1)
        if p.returncode:
            raise RuntimeError(f'안전모 {what[0]} 실패 (scene{number}_launch.log 확인)')

    def model(r):
        return r if len(homes) > 1 else 'raspbot'       # Gazebo 모델 이름

    def battery():
        return {r: m.battery_percent for r, m in status.items()}

    def say(text):
        line = {'t': round(time.monotonic() - t0, 1), 'wall': time.monotonic(), 'text': text,
                'battery': {r: round(b, 1) for r, b in sorted(battery().items())}}
        result['events'].append(line)
        print(f"  {line['t']:6.1f} s  {text}   {line['battery']}", flush=True)

    def position(r):
        p = status[r].pose.position
        return p.x, p.y

    def body(r):
        q = status[r].pose.orientation
        return (*position(r), 2 * math.atan2(q.z, q.w))

    done, people, waiting = [], dict(PEOPLE) if alerts else {}, []
    headcount = len(alerts) if alerts else 3 if whole else 1
    wanted = headcount + whole          # 통합 시험은 순찰 중 벗은 사람에게 한 번 더

    def draw():
        out = []

        def add(ns, kind, x, y, z, scale, color, text=''):
            m = Marker(ns=ns, type=kind, text=text)
            m.header.frame_id, m.lifetime.sec = 'map', 2
            m.pose.position.x, m.pose.position.y, m.pose.position.z = float(x), float(y), z
            m.pose.orientation.w = 1.0
            m.scale.x, m.scale.y, m.scale.z = scale
            m.color.r, m.color.g, m.color.b, m.color.a = (*color, 1.0)
            out.append(m)
        cam = room.CCTV
        for name, pose, color in (('CCTV', (cam['x'], cam['y']), (0.6, 0.1, 0.8)),
                                  ('DOCK', room.CHARGE_POSE, (0.1, 0.35, 0.9)),
                                  ('HELMETS', room.HELMET_POSE, (0.9, 0.7, 0.0))):
            add(f'place/{name}', Marker.CUBE, pose[0], pose[1], 0.02, (0.25, 0.25, 0.04), color)
            add(f'place/{name}/label', Marker.TEXT_VIEW_FACING, pose[0], pose[1] - 0.3, 0.3,
                (0.0, 0.0, 0.16), color, name)
        for who in people if t0 else ():
            ok = who in done and not needs(who)
            color = (0.1, 0.8, 0.1) if ok else (1.0, 0.1, 0.1)
            add(f'person/{who}', Marker.CYLINDER, *people[who], 0.4, (0.3, 0.3, 0.8), color)
            add(f'person/{who}/label', Marker.TEXT_VIEW_FACING, people[who][0],
                people[who][1] + 0.3, 1.0, (0.0, 0.0, 0.18), color,
                'HELMET OK' if ok else 'NO HELMET')
        markers.publish(MarkerArray(markers=out))

    worker = {}                         # 인식한 사람 → 월드의 작업자 이름 (안전모 씌울 때만 씀)
    worn, taken_off = [], []            # CCTV 가 착용을 확인한 사람 / 순찰 중 벗은 사람

    def needs(who):
        return who in waiting or who in job.values()

    def on_cctv(m):
        # 확정된 미착용자를 정한 수만큼 받음 (시연용). 가까운 실제 작업자를 같이 적어 맞았는지 보이게 함
        for o in m.observations:
            if not o.position_valid:
                continue
            x, y = round(o.position.x, 2), round(o.position.y, 2)
            # 추적 번호는 바뀔 수 있어 자리로 같은 사람인지 봄
            who = next((w for w in people if math.dist(people[w], (x, y)) < 0.6), None)
            state = o.helmet.confirmed_state
            if state == PpeState.WORN and who in done and who not in worn and not needs(who):
                worn.append(who)
                say(f'CCTV 확인: {who} 안전모 착용')
            if o.track_state != o.TRACK_TRACKED or state != PpeState.NOT_WORN:
                continue
            if who in worn and who in taken_off:
                taken_off.remove(who)
                worn.remove(who)
                waiting.append(who)
                say(f'CCTV 재인식: {who} 안전모 벗음')
            # shortcut: 1대(6)·9 는 오른쪽 통로 사람만. 1대 Nav2 는 랙 사이를 막고 선 worker2 를 못 피함(12-28)
            elif who is None and len(people) < headcount and (whole or x > 0):
                truth = min(room.WORKERS, key=lambda w: math.dist((w['x'], w['y']), (x, y)))
                who = f'track{o.track_id}'
                people[who], worker[who] = (x, y), truth['name']
                waiting.append(who)
                error = math.dist((truth['x'], truth['y']), (x, y))
                say(f'CCTV 인식: 안전모 미착용 {who} ({x}, {y}), '
                    f"실제 {truth['name']}, 위치 오차 {error:.2f} m")

    # 로봇마다 할 일 목록. 한 단계 = (이름, 자리)
    plan = {r: [] for r in homes}
    job = dict.fromkeys(homes)
    goal = dict.fromkeys(homes)         # 보낸 목표의 [handle future, result future, 자리]
    last = dict.fromkeys(homes)         # 마지막으로 보낸 목표. 새 일을 받고 출발을 기다리는 동안에도 앞 목표로 움직임
    charged, patrolled = set(), dict.fromkeys(homes, 0)
    patrolling, handed_out = set(), False
    ready_at = dict.fromkeys(homes, 0.0)
    retries = dict.fromkeys(homes, 0)
    dead, shelf, dock = set(), [], []   # shelf·dock 은 그 자리를 잡은 로봇 (한 대만)
    trips, breaking, halted = 0, None, set()    # 출동 횟수, 고장날 로봇, 비상 정지로 세운 로봇
    closest = gap = math.inf
    lowest = dict(start)

    def send(r, pose):
        g = NavigateToPose.Goal()
        g.pose.header.frame_id = 'map'
        g.pose.pose.position.x, g.pose.pose.position.y = float(pose[0]), float(pose[1])
        g.pose.pose.orientation.z = math.sin(pose[2] / 2)
        g.pose.pose.orientation.w = math.cos(pose[2] / 2)
        goal[r] = last[r] = [clients[r].send_goal_async(g), None, pose[:2]]

    def arrived(sending):
        """Return True 도착, False 실패, None 가는 중."""
        sent, res, _ = sending
        if res is None:
            if not sent.done():
                return None
            if not sent.result().accepted:
                return False
            sending[1] = sent.result().get_result_async()
            return None
        return res.result().status == GoalStatus.STATUS_SUCCEEDED if res.done() else None

    def moving(r):
        return last[r] is not None and arrived(last[r]) is None

    try:
        active, asked = set(), {}       # Nav2 가 다 켜지기 전의 목표는 거절되므로(12-28) 켜졌는지 물어봄
        while active != set(homes) or not all(c.server_is_ready() for c in clients.values()) \
                or len(status) < len(homes) \
                or not all(m.pose_valid and m.battery_percent == m.battery_percent
                           for m in status.values()):
            for r in set(homes) - active:
                if r in asked and asked[r].done() and asked[r].result().success:
                    active.add(r)
                elif nav_active[r].service_is_ready():
                    asked[r] = nav_active[r].call_async(Trigger.Request())
            spin(1.0)
            if time.monotonic() - t0 > 150:
                raise RuntimeError('150 초 안에 준비되지 않음, 다시 실행하세요. '
                                   f'Nav2 안 켜진 로봇: {sorted(set(homes) - active) or "없음"}')
        if whole:
            move_helmet('off', '-', UNCOVER)
        t0 = time.monotonic()
        say('준비됨. 뒤쪽 원래 자리에서 시작')
        if alerts is None:
            cctv = node.create_subscription(TargetObservationArray,  # noqa: F841
                                            '/perception/cctv/observations', on_cctv, 10)
        for who in alerts or ():
            waiting.append(who)
            say(f'CCTV(모의): 안전모 미착용 {who} {people[who]}')
        held = False
        while time.monotonic() - t0 < limit:
            spin(0.1)
            draw()
            if len(homes) > 1:
                closest = min(closest, math.dist(position('r1'), position('r2')))
                gap = min(gap, body_gap(body('r1'), body('r2')))
            level = battery()
            lowest = {r: min(lowest[r], round(level[r], 1)) for r in homes}
            for r in homes:             # 배터리 0 = 로봇이 꺼짐. 모의 로봇은 안 멈추므로 비상 정지로 세움
                if level[r] <= 0 and r not in dead:
                    dead.add(r)
                    say(f'{r} 배터리 0%, 그 자리에서 꺼짐 '
                        f'({position(r)[0]:.2f}, {position(r)[1]:.2f})')
                elif status[r].stop_reason == RobotStatus.STOP_ESTOP and r not in dead:
                    dead.add(r)
                    say(f'{r} 고장 감지, 그 자리에 멈춤 '
                        f'({position(r)[0]:.2f}, {position(r)[1]:.2f})')
                if r in dead and use_rule and plan[r]:      # 하던 일을 내놓음 (규칙 없는 상황 2 는 그대로)
                    # shortcut: 선반·충전 자리에서 고장나면 그 자리가 막힌 채임. 사람이 치워야 함
                    plan[r], goal[r] = [], None
                    for spot in (shelf, dock):
                        if r in spot:
                            spot.remove(r)
                    if job[r]:
                        waiting.insert(0, job[r])
                        say(f'{r} 가 하던 일({job[r]})을 다른 로봇에게 넘김')
                        job[r], held = None, False
                if r in dead | halted:
                    stops[r].publish(Bool(data=True))
            if len(dead) == len(homes):
                say('움직일 수 있는 로봇이 없음')
                break
            free = [r for r in can_take(plan) if r not in dead]
            more = {r: farther(position(r), dead, speed) for r in homes} if waiting else {}
            if waiting:
                distance = {r: math.dist(position(r), room.HELMET_POSE[:2]) for r in homes}
                r = pick(level, free, distance, len(shelf), use_rule, more)
                if r:
                    who, held = waiting.pop(0), False
                    job[r] = who
                    spot = stop_pose(*people[who], [position(d) for d in dead])
                    plan[r] = [('선반', room.HELMET_POSE), ('미착용자', spot), ('집', homes[r])]
                    trips += 1
                    if trips == BREAKS.get(number):
                        breaking = r
                    goal[r] = None      # 집으로 가던 중이면 새 목표가 앞 목표를 대신함
                    free.remove(r)
                    say(f'{r} 출동 → {who} (필요 {required(len(shelf)) + more[r]:.0f}%)' if use_rule
                        else f'{r} 출동 → {who} (배터리 안 봄)')
                elif not held and use_rule:
                    held = True
                    say(f'지금 보낼 로봇 없음 (필요 {required(len(shelf)):.0f}%), 알림 보관')
            if use_rule and not dock:
                r = next_to_charge(level, free, more if waiting else None)     # 집으로 가던 로봇도 바로 충전하러 감
                if r:
                    dock.append(r)
                    goal[r] = None
                    free.remove(r)
                    plan[r] = [('충전', room.CHARGE_POSE), ('집', homes[r])]
                    say(f'{r} 배터리 부족, 충전하러 감')
            finished = len(done) >= wanted and len(worn) >= headcount and not waiting
            if whole and len(done) >= headcount:
                patrolling &= set(free)
                for r in free:
                    if not finished and level[r] >= required(0):
                        if r not in patrolling:
                            patrolling.add(r)
                            goal[r], plan[r] = None, []
                            say(f'{r} 순찰 시작')
                        if not plan[r]:
                            plan[r] = [('순찰', next_corner(*position(r)))]
                    elif r in patrolling:       # 다 끝났거나, 부족한데 충전 자리가 차 있음
                        patrolling.remove(r)
                        goal[r], plan[r] = None, [('집', homes[r])]
                        say(f'{r} 순찰 마침, 집으로')
                if not handed_out and len(worn) == headcount and charged == set(homes) \
                        and all(patrolled.values()):
                    handed_out = True
                    who = next(w for w in people if worker[w] == W4)
                    move_helmet('off', '-', W4)
                    taken_off.append(who)
                    say(f'순찰 중 {who} 가 안전모를 벗음 (시뮬에서 벗김)')
            now = time.monotonic()
            for r in homes:
                if r in dead or not plan[r]:
                    continue
                name, pose = plan[r][0]
                if r == breaking and name == '미착용자' \
                        and math.dist(position(r), room.HELMET_POSE[:2]) > BREAK_AT:
                    if r not in halted:
                        halted.add(r)
                        say(f'{r} 를 고장냄 (비상 정지로 흉내)')
                    continue
                if goal[r] is None:
                    if now < ready_at[r]:
                        continue
                    if name == '선반' and r not in shelf:
                        if shelf:
                            continue    # 앞 로봇이 선반을 비울 때까지 집에서 기다림
                        shelf.append(r)
                    if gazebo and name in ('선반', '충전') and any(
                            math.dist(position(o), pose[:2]) < CLEAR
                            for o in homes if o != r and o not in dead):
                        continue        # 앞 로봇이 자리에서 충분히 비킬 때까지 기다림
                    if name == '순찰' and any(robot_ahead(position(r), pose[:2], position(o))
                                            for o in homes if o != r and o not in dead):
                        continue        # 순찰은 급하지 않으므로 앞 로봇이 비킬 때까지 기다림
                    if gazebo and any(
                            paths_meet((position(r), pose[:2]),
                                       (position(o), last[o][2]))
                            for o in homes if o != r and o not in dead and moving(o)):
                        continue        # 움직이는 로봇이 지나갈 때까지 서 있음 (상대가 피해 감)
                    send(r, pose)
                    continue
                if name == '충전' and goal[r] == 'charging':
                    if level[r] < FULL:
                        continue
                    say(f'{r} 충전 끝, 자리 비움')
                    charged.add(r)
                    dock.remove(r)
                else:
                    ok = arrived(goal[r])
                    if ok is None:
                        continue
                    if not ok:
                        goal[r], ready_at[r] = None, now + 2.0
                        retries[r] += 1
                        say(f'{r} {name} 이동 실패, 다시 보냄 ({retries[r]}번째)')
                        if retries[r] > 3:
                            raise RuntimeError(f'{r} 이동 실패가 3번 넘음')
                        continue
                    if name == '충전':
                        goal[r] = 'charging'
                        say(f'{r} 충전 자리 도착, 충전 시작')
                        continue
                    if name == '순찰':
                        patrolled[r] += 1
                    else:
                        say(f'{r} {name} 도착')
                    if name == '선반':
                        if gazebo:
                            move_helmet('load', model(r))
                            say(f'{r} 안전모 실음')
                        shelf.remove(r)
                    if name == '미착용자':
                        if gazebo:       # 모의 알림(1~5)은 알림 이름이 곧 작업자 이름
                            move_helmet('give', model(r), worker.get(job[r], job[r]))
                        done.append(job[r])
                        say(f'{r} 안전모 전달 ({job[r]})')
                        job[r] = None
                ready_at[r] = time.monotonic() + 2.0    # 적재·수령 확인 자리
                goal[r] = None
                plan[r].pop(0)
            alive = [r for r in homes if r not in dead]
            if len(done) + (0 if use_rule else len(dead)) >= wanted and not waiting and not dock \
                    and (finished or not whole) \
                    and not any(plan[r] for r in alive) \
                    and not (use_rule and next_to_charge(level, alive)):
                break
        else:
            say('시한 초과')
            result['timeout'] = True
        spin(1.0)
        draw()
        result.update(delivered=len(done), wanted=wanted, dead=sorted(dead),
                      retries=sum(retries.values()), cctv_worn=len(worn), patrol_legs=patrolled,
                      closest_m=round(closest, 2) if len(homes) > 1 else None,
                      gap_m=round(gap, 3) if len(homes) > 1 else None, lowest=lowest,
                      seconds=round(time.monotonic() - t0, 1),
                      sim_speed=sim_speed(sim_time),
                      end={r: round(b, 1) for r, b in battery().items()})
        say(f"끝: 전달 {len(done)}/{wanted}, 꺼진 로봇 {sorted(dead) or '없음'}")
    finally:
        node.destroy_node()
        rclpy.try_shutdown()             # Ctrl+C 면 이미 꺼져 있음
        for p in reversed(launches):
            p.send_signal(signal.SIGINT)
        end = time.monotonic() + 20
        for p in launches:
            try:
                p.wait(max(0.1, end - time.monotonic()))
            except subprocess.TimeoutExpired:
                pass
            # 남은 노드가 다음 상황에 섞이지 않게. Gazebo 창은 묶음(pgid)을 따로 만들어 이 launch 의 세션으로 찾음
            subprocess.run(['pkill', '-KILL', '-s', str(p.pid)])
        log.close()
    return result


def main():
    parser = argparse.ArgumentParser(description='배터리 상황 시연')
    parser.add_argument('scenes', nargs='*', type=int, default=[1, 2, 3, 4, 5])
    parser.add_argument('--gui', action='store_true', help='화면 (Gazebo, --mock 이면 RViz)')
    parser.add_argument('--dashboard', action='store_true',
                        help='대시보드를 같이 띄움 (CCTV 에 미착용 라벨, http://127.0.0.1:8080)')
    parser.add_argument('--mock', action='store_true',
                        help='상황 1~5 를 Gazebo 없이 모의 로봇으로 (빠름, 서로 통과함)')
    parser.add_argument('--record', action='store_true',
                        help='상황 6 을 장면 카메라로 녹화 (부탁받았을 때만)')
    parser.add_argument('--limit', type=float, help='상황 하나의 시한 (초, 기본 1200, 통합 시험 2400)')
    parser.add_argument('--out', type=Path,
                        default=Path.home() / 'ppe_runs' / 'battery_demo'
                        / time.strftime('%m%d_%H%M%S'))
    args = parser.parse_args()
    if set(args.scenes) - set(SCENES):
        parser.error(f'상황 번호는 {list(SCENES)} 중에서')
    if args.mock and any(SCENES[n][3] is None for n in args.scenes):
        parser.error('--mock 은 상황 1~5 만')
    if args.mock and args.dashboard:
        parser.error('--mock 에는 CCTV 가 없어 --dashboard 를 쓸 수 없음')
    if args.record and args.scenes != [6]:
        parser.error('--record 는 상황 6 하나만')
    signal.signal(signal.SIGINT, signal.default_int_handler)    # 백그라운드 실행도 끌 수 있게
    args.out.mkdir(parents=True, exist_ok=True)
    ok = True
    for number in args.scenes:
        title, use_rule = SCENES[number][:2]
        print(f'[{number}] {title}', flush=True)
        r = run_scene(number, args)
        solved = r['delivered'] == r['wanted'] and len(r['dead']) == (number in BREAKS) \
            and 'timeout' not in r
        r['as_expected'] = solved == use_rule       # 규칙 없는 상황은 문제가 나야 예상대로
        ok &= r['as_expected']
        (args.out / f'scene{number}.json').write_text(json.dumps(r, ensure_ascii=False, indent=1))
        if args.record:
            from record import compose
            compose(args.out)
    print(f"{'모두 예상대로' if ok else '예상과 다른 상황 있음'}. 기록: {args.out}")
    return 0 if ok else 1


if __name__ == '__main__':
    sys.exit(main())
