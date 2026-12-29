#!/usr/bin/env python3
"""
P1-5 가상 장비 장애 주입: 장비 응답·토픽 관측·담당 노드 처리를 따로 적은 JSON 을 stdout 에 낸다.

C 임의, 다른 파트 미합의. 실물 장비 상태가 아니다. **ROS·Gazebo·네트워크를 쓰지 않는다**: p0_devices 의
응답기(SimAgent)·조회기(SimMonitor = 기존 Registry)를 이 프로세스 안에서 가짜 시계·가짜 토픽으로 돌린다.
노드도 토픽도 만들지 않으므로 P0 Gazebo 스택(p0_devices 포함)이 도는 중에 함께 돌려도 서로 닿지 않는다.

    python3 tools/c_link_eval/p1_devices.py --gazebo                  # 모든 주입, JSON 한 덩어리
    python3 tools/c_link_eval/p1_devices.py --gazebo --fault pi4_swap --fault restart

주입 (FAULTS): baseline 정상 / pi4_swap sub-pi·cctv-pi 보드 바꿔치기 / duplicate sub-pi 응답기 둘 /
rx_zero /odom 수신 0건 / responder_stop cctv-pi 응답기 종료 / restart robot-pi 응답기 재기동.

역할마다 세 가지를 따로 적는다.
  response     장비 응답: Registry 상태(state)와 조회마다의 변화(timeline), 답이 있었는지, 부팅 변경 수
  observation  토픽 관측: 직전 조회 뒤 받은 건수(rx, null = 관측 시작)와 0건인 토픽
  handling     담당 노드의 처리: device_monitor 는 표시만 하고 mission_node 는 장비 상태를 읽지 않는다
               (/mission/devices/status 를 구독하는 임무 코드가 없다). 0건 토픽의 담당은 OWNERS 표이며
               코드에서 옮긴 정적 값이지 이 도구가 관측한 처리가 아니다.
한계는 LIMITS 에 적어 JSON 에 함께 낸다 (같은 ROS 도메인에서는 모든 가상 장비가 같은 토픽을 본다 등).
"""
import argparse
import json
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parent))

import p0_devices as p0  # noqa: E402,I100

FAULTS = ('baseline', 'pi4_swap', 'duplicate', 'rx_zero', 'responder_stop', 'restart')
INJECTED = {
    'baseline': '주입 없음',
    'pi4_swap': 'sub-pi 와 cctv-pi 의 보드 ID 를 서로 바꿔 보고 (Pi 4 두 역할 바꿔치기)',
    'duplicate': 'sub-pi 로 답하는 응답기가 둘',
    'rx_zero': '/odom 이 오지 않음 (응답기는 정상)',
    'responder_stop': 'cctv-pi 응답기 종료 (토픽은 그대로)',
    'restart': 'robot-pi 응답기를 끄고 바로 새로 띄움 (새 instance·boot_id)',
}
NOT_CONSUMED = '읽지 않음: mission_node 는 /mission/devices/status 를 구독하지 않는다 (출동·복귀 판단과 무관)'
# 0건 토픽을 내는 쪽 (코드 기준 정적 표, C 임의 정리. 이 도구가 처리 결과를 본 것이 아니다)
OWNERS = {
    '/cmd_vel': 'A (Nav2 → safety_monitor 입력)', '/cmd_vel_teleop': 'A (수동 조작)',
    '/cmd_vel_safe': 'A (safety_monitor 출력)', '/safety/estop': 'A·D (비상 정지 요청)',
    '/safety/stop_reason': 'A (safety_monitor)', '/ultrasonic': 'A (초음파)',
    '/battery_state': 'A (배터리)', '/odom': 'A (주행 기록)', '/tf': 'A·Nav2',
    '/tf_static': 'A', '/navigate_to_pose/_action/status': 'A (Nav2 bt_navigator)',
    '/cmd_vel_nav': 'A (Nav2 controller)', '/mission/heartbeat': 'C (mission_node 발행)',
    p0.RAW_CCTV: 'A (Gazebo CCTV 영상) → B 인식 입력',
}
LIMITS = (
    '같은 ROS 도메인에서는 모든 가상 장비가 같은 토픽을 관측한다: 실물처럼 장비마다 수신이 갈리지 않는다',
    '이 출력은 프로세스 안 모의다 (가짜 시계·가짜 토픽). ROS 그래프·Gazebo·실물에서 잰 값이 아니다',
    'handling 은 코드에서 옮긴 정적 설명이다. 담당 노드가 실제로 그렇게 처리했는지 관측하지 않았다',
    '응답기가 끊겨도 Registry 는 TIMEOUT 동안 마지막 보고로 ONLINE 을 유지한다 (timeline 참고)',
    '재기동 직후에는 옛 instance 가 만료될 때까지 DUPLICATE 로 보인다 (timeline 참고)',
)
MESSAGES = 2        # 조회 구간마다 토픽 하나에 흘리는 가짜 메시지 수


class Bench:
    """가짜 시계와 가짜 토픽으로 p0_devices 의 응답기와 조회기를 잇는다."""

    def __init__(self):
        self.t, self.subs, self.swap = 0.0, [], False
        self.monitor = p0.SimMonitor(lambda: self.t)
        self.agents = [self.agent(name) for name in p0.ROLES]

    def agent(self, name):
        return p0.SimAgent(name, p0.Counts(p0.ROLES[name]['watch'], self._open, self.subs.remove))

    def _open(self, topic, callback):
        self.subs.append((topic, callback))
        return self.subs[-1]

    def traffic(self, skip=()):
        for topic, callback in list(self.subs):
            if topic not in skip:
                for _ in range(MESSAGES):
                    callback(b'')

    def cycle(self, skip=()):
        """조회 한 번과 그 뒤 PERIOD 동안의 토픽 흐름. 조회 직후의 상태 줄을 돌려준다."""
        request = self.monitor.poll()
        reports = [r for r in (a.respond(request, self.t, True) for a in self.agents) if r]
        if self.swap:
            boards = {r['device_id']: r['board_id'] for r in reports}
            for r in reports:
                other = {'sub-pi': 'cctv-pi', 'cctv-pi': 'sub-pi'}.get(r['device_id'])
                if other in boards:
                    r['board_id'] = boards[other]
        for report in reports:
            self.monitor.accept(json.dumps(report))
        rows = self.monitor.snapshot()
        self.traffic(skip)
        self.t += p0.PERIOD
        return rows


def topic_state(count):
    """A zero count during one poll never implies a failed device or failed processing."""
    if type(count) is not int or count < 0:
        return 'unmeasured'
    return 'received' if count else 'zero_in_window'


def handling(state, zero):
    return {'board_processing': 'unverified', 'owner_source': 'static_config',
            'device_monitor': f'표시만: {state}', 'mission_node': NOT_CONSUMED,
            'zero_topic_owner': {topic: OWNERS.get(topic, '?') for topic in zero}}


def run(fault):
    """주입 하나를 돌린 결과 dict. 모르는 이름이면 ValueError."""
    if fault not in FAULTS:
        raise ValueError(f'fault must be one of {FAULTS}, got {fault!r}')
    bench, timeline = Bench(), {name: [] for name in p0.ROLES}

    def step(count, skip=()):
        rows = None
        for _ in range(count):
            rows = bench.cycle(skip)
            for name, row in rows.items():
                timeline[name].append(row['state'])
        return rows

    step(2)                                 # 주입 전 정상 두 번 (둘째부터 건수가 나온다)
    before = {name: len(states) for name, states in timeline.items()}
    if fault == 'pi4_swap':
        bench.swap = True
        rows = step(2)
    elif fault == 'duplicate':
        bench.agents.append(bench.agent('sub-pi'))
        rows = step(2)
    elif fault == 'rx_zero':
        rows = step(2, skip=('/odom',))
    elif fault == 'responder_stop':
        bench.agents = [a for a in bench.agents if a.name != 'cctv-pi']
        rows = step(int(p0.TIMEOUT / p0.PERIOD) + 1)
    elif fault == 'restart':
        bench.agents = [a for a in bench.agents if a.name != 'robot-pi']
        bench.agents.append(bench.agent('robot-pi'))
        rows = step(int(p0.TIMEOUT / p0.PERIOD) + 2)
    else:
        rows = step(1)
    roles = {}
    for name, row in rows.items():
        rx = row['report']['rx'] if row['report'] else None
        zero = sorted(topic for topic, n in (rx or {}).items() if n == 0)
        roles[name] = {
            'role': row['role'],
            'response': {'state': row['state'], 'answered': row['report'] is not None,
                         'timeline': timeline[name][before[name]:],
                         'age_sec': row['age_sec'], 'boot_changes': row['boot_changes']},
            'observation': {'rx': rx, 'zero': zero},
            'handling': handling(row['state'], zero)}
    return {'fault': fault, 'injected': INJECTED[fault], 'period_sec': p0.PERIOD, 'roles': roles}


def report(faults=FAULTS):
    return {'simulated': True, 'source': 'in-process (no ROS, no Gazebo, C 임의)',
            'faults': [run(fault) for fault in faults], 'limits': list(LIMITS)}


def main(argv=None):
    ap = argparse.ArgumentParser(description='P1-5 가상 장비 장애 주입 JSON (모의, 실물 금지, C 임의)')
    ap.add_argument('--gazebo', action='store_true', help='가상 시험임을 확인 (필수)')
    ap.add_argument('--fault', action='append', choices=FAULTS, help='기본: 전부')
    args = ap.parse_args(argv)
    if not args.gazebo:
        print('시작 거부: --gazebo 가 필요하다 (가상 장비 전용, 실물 금지)', file=sys.stderr)
        return 2
    json.dump(report(args.fault or FAULTS), sys.stdout, ensure_ascii=False, indent=2,
              allow_nan=False)
    sys.stdout.write('\n')
    return 0


if __name__ == '__main__':
    sys.exit(main())
