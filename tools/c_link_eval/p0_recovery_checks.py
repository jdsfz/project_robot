#!/usr/bin/env python3
"""
P0 남은 검증: C 임무 노드 재시작과 C서버(판단 기록 서버)만 끊긴 경우. ROS·네트워크 없이 돈다.

실제 C 클래스(MissionBridge, OnboardControl, p0_runtime.Simulation, DecisionFeed)를 임시 파일
SQLite 와 가짜 시계로 돌린다. A 의 응답과 인식 프레임, 기록 서버 전송(post)만 가짜다.
Gazebo·실물 시험을 대신하지 않는다. 판정 기준은 C 임의, 다른 파트 미합의.

    python3 tools/c_link_eval/p0_recovery_checks.py [--out 결과.json]
종료 코드: 모든 점검 통과 0, 하나라도 실패 1. 표준 출력은 JSON (checks: 이름·통과·근거).
"""
import argparse
import json
from pathlib import Path
import sqlite3
import sys
import tempfile
from types import SimpleNamespace as NS

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'src' / 'robot_mission'))

from robot_mission import decision_feed  # noqa: E402,I100
from robot_mission import onboard_control as oc  # noqa: E402
from robot_mission.fixed_mission import CLOSED  # noqa: E402
from robot_mission.mission_bridge import MissionBridge  # noqa: E402
from robot_mission.p0_runtime import Simulation  # noqa: E402

SEC, MS = 1_000_000_000, 1_000_000
BASE = (0.0, 0.0)


def stamp(ns):
    return NS(sec=ns // SEC, nanosec=ns % SEC)


class Rig:
    """MissionBridge 하나와 가짜 A·인식·시계. onboard 를 주면 임무 노드처럼 판단을 먼저 돌린다."""

    def __init__(self, path, *, control=None):
        self.path, self.control = path, control
        self.now, self.seq, self.frames = 10 * SEC, 0, True
        self.sent, self.logs, self.xy = [], [], (1.0, 1.0)
        self.bridge = self.make()

    def make(self):
        extra = {}
        if self.control:
            extra = {'robot_inputs': lambda mono: {'battery': 0.9, 'sensors_ok': True,
                                                   'robot_xy': self.xy},
                     'onboard': self.control.block}
        return MissionBridge(self.path, publish=self.sent.append,
                             log=lambda level, text: self.logs.append(text),
                             command_ready=lambda: True, **extra)

    def restart(self):
        """프로세스 종료와 같은 순서: 닫고, 같은 DB 파일로 새 객체를 만든다."""
        self.bridge.close()
        self.bridge = self.make()

    @property
    def state(self):
        return self.bridge.controller.state

    def status(self, event, goal=''):
        data = {'event': event, 'session': 'a1', 'goal': goal, 'stamp_ns': self.now}
        self.bridge.on_status(json.dumps(data), self.now, self.now)

    def frame(self):
        self.seq += 1

        def ppe(value, confirmed):
            return NS(state=value, confirmed_state=confirmed,
                      confidence=0.9 if value else 0.0, reason='')

        ob = NS(observation_id=f'ob-1-{self.seq}', track_id=1, track_state=1,
                last_seen=stamp(self.now), valid_until=stamp(self.now + SEC),
                position_valid=True, position=NS(x=2.5, y=-2.5, z=0.0),
                helmet=ppe(2, 2), vest=ppe(0, 0), gloves=ppe(0, 0))
        self.bridge.on_frame(
            NS(header=NS(stamp=stamp(self.now), frame_id='map'), camera_id='fake_cctv_0',
               session_id='s0', source_status=1, observations=[ob]), self.now, self.now)

    def step(self, cctv=True):
        """0.1 초: (판단) → A heartbeat → 인식 프레임 → tick. 임무 노드의 한 주기와 같은 순서."""
        self.now += 100 * MS
        if self.control:
            if cctv:
                self.control.on_image(self.now, b'f%d' % self.seq, self.now)
            m = self.state
            active = m is not None and m.phase not in CLOSED
            self.control.update(self.now, mission_id=m.mid if active else '',
                                phase=m.phase if active else '', robot_xy=self.xy)
        self.status('heartbeat')
        if self.frames:
            self.frame()
        if self.control:
            self.bridge.on_estop(False, self.now, self.now)
        self.bridge.tick(self.now, self.now)

    def run(self, sec, **kwargs):
        for _ in range(int(sec * 10)):
            self.step(**kwargs)

    def reply(self, event):
        self.now += 20 * MS
        self.status(event, self.state.goal)

    def moving(self):
        self.step()
        ok, message = self.bridge.approve(self.now, self.now)
        if not ok:
            raise RuntimeError('approve refused: ' + message)
        self.reply('accepted')
        return self

    def kinds(self):
        return [c['kind'] for c in self.sent]

    def moves(self):
        return [c.get('goal') for c in self.sent if c['kind'] == 'move']

    def view(self):
        m = self.state
        return None if m is None else {
            'mid': m.mid, 'phase': m.phase, 'goal': m.goal, 'recovering': m.recovering,
            'reason': m.reason, 'result': m.result}


def rows(path):
    """DB 파일을 따로 열어 표마다 행 수를 센다 (C 객체를 거치지 않은 근거)."""
    with sqlite3.connect(f'file:{path}?mode=ro', uri=True) as db:
        names = [r[0] for r in db.execute(
            "SELECT name FROM sqlite_master WHERE type='table' ORDER BY name")]
        return {n: db.execute(f'SELECT COUNT(*) FROM "{n}"').fetchone()[0] for n in names}


class Checks:
    def __init__(self):
        self.items = []

    def add(self, name, passed, **evidence):
        self.items.append({'name': name, 'passed': bool(passed), 'evidence': evidence})


def restart_open(checks, folder):
    """접근 중(목표를 A 가 받은 뒤, 도착 전)에 C 가 죽고 다시 뜬다."""
    path = str(Path(folder) / 'restart_open.db')
    r = Rig(path).moving()
    before, sent, moves = r.view(), len(r.sent), r.moves()
    r.restart()
    after = r.view()
    checks.add('restart.open_mission_restored',
               after and after['mid'] == before['mid'] and after['phase'] not in CLOSED,
               before=before, after=after, tables=rows(path))
    checks.add('restart.locked_for_operator',
               after and after['recovering'] and after['reason'] == 'restart', after=after)
    r.run(5.0)
    later = r.kinds()[sent:]
    checks.add('restart.unconfirmed_goal_not_republished',
               r.moves() == moves and set(later) <= {'cancel'},
               moves_before=moves, moves_after=r.moves(), sent_after_restart=later,
               state=r.view())
    refused = {name: list(getattr(r.bridge, name)(r.now, r.now))
               for name in ('approve', 'resume')}
    checks.add('restart.dispatch_requests_refused',
               not any(ok for ok, _ in refused.values()) and r.moves() == moves,
               replies=refused)
    r.restart()
    again = r.view()
    checks.add('restart.second_restart_same_mission',
               again and again['mid'] == before['mid'] and again['recovering']
               and r.moves() == moves, after=again)
    r.bridge.close()


def restart_cancel(checks, folder):
    """취소를 요청하고 A 의 답을 받기 전에, 그리고 취소가 끝난 뒤에 C 가 다시 뜬다."""
    path = str(Path(folder) / 'restart_cancel.db')
    r = Rig(path).moving()
    moves = r.moves()
    ok, message = r.bridge.cancel(r.now, r.now)
    pending = r.view()
    r.restart()
    after = r.view()
    r.run(3.0)
    checks.add('restart.cancel_request_survives',
               ok and after and after['mid'] == pending['mid'] and after['phase'] != 'moving'
               and r.moves() == moves,
               cancel_reply=[ok, message], before=pending, after=after, later=r.view(),
               sent=r.kinds())

    path = str(Path(folder) / 'restart_cancelled.db')
    r = Rig(path).moving()
    moves = r.moves()
    r.bridge.cancel(r.now, r.now)
    r.reply('canceled')
    r.reply('stopped')
    r.run(1.0)
    closed = r.view()
    r.restart()
    r.run(5.0)
    after = r.view()
    checks.add('restart.closed_cancel_stays_closed',
               closed['phase'] in CLOSED and r.moves() == moves
               and not (after and after['mid'] == closed['mid'] and after['phase'] not in CLOSED),
               before=closed, after=after, moves=r.moves(), tables=rows(path))
    r.bridge.close()


class Server:
    """가짜 C서버: up 이 False 면 연결 실패(예외), True 면 204. 실제 소켓은 없다."""

    def __init__(self):
        self.up, self.tried, self.got = True, 0, []

    def post(self, host, port, path, body, token):
        self.tried += 1
        if not self.up:
            raise ConnectionRefusedError('simulated C server down')
        self.got.append((path, json.loads(body)))
        return 204


def outage_rig(folder, name):
    clock = NS(t=0.0)
    server = Server()
    feed = decision_feed.DecisionFeed(url='http://127.0.0.1:18770', post=server.post,
                                      start=False, clock=lambda: clock.t, wall=lambda: clock.t)
    sim = Simulation()      # 기본값: 네트워크 작업 없음, 규칙 대역
    control = oc.OnboardControl(sim, feed, base_xy=BASE, start_mono=10 * SEC)
    r = Rig(str(Path(folder) / name), control=control)

    def pump(sec):
        """feed 의 전송 스레드 대신: 가짜 시계를 흘리며 step() 을 돈다. 예외가 나면 그대로 실패."""
        end = clock.t + sec
        while clock.t < end:
            wait = feed.step()
            clock.t += max(wait, 0.05)
    return r, sim, feed, server, pump


def server_outage(checks, folder):
    """C서버만 끊긴다: 임무는 그대로 가고, 기록은 쌓였다가 복구 뒤 순서대로 전달된다."""
    r, sim, feed, server, pump = outage_rig(folder, 'server_outage.db')
    r.run(1.0)
    pump(1.0)
    delivered = len([p for p, _ in server.got if p == '/api/events'])
    server.up = False
    r.moving()
    for xy in ((1.5, 1.0), (0.2, 0.0), (2.0, 1.0)):     # 로봇 위치가 바뀌어 판단 기록이 달라진다
        r.xy = xy
        r.run(2.5)
        pump(2.5)
    mid = r.view()
    block = list(r.control.block(r.now))
    checks.add('server_outage.mission_continues',
               mid['phase'] == 'moving' and 'cancel' not in r.kinds() and block[2] == ''
               and r.control.lost == '',
               state=mid, block=block, sent=r.kinds(), lost=r.control.lost)
    checks.add('server_outage.feed_fails_without_blocking',
               1 < feed.pending <= decision_feed.QUEUE_MAX and server.tried > delivered
               and feed.enabled and feed.dropped == 0,
               pending=feed.pending, queue_max=decision_feed.QUEUE_MAX, dropped=feed.dropped,
               post_attempts=server.tried, delivered_before_outage=delivered)
    server.up = True
    pump(decision_feed.BACKOFF_MAX_SEC + 5)
    events = [e for p, e in server.got if p == '/api/events']
    seqs = [e['seq'] for e in events]
    checks.add('server_outage.backlog_delivered_in_order_after_recovery',
               feed.pending == 0 and seqs == sorted(set(seqs)) and seqs[-1] == feed.seq
               and len(events) > delivered,
               pending=feed.pending, delivered=len(events), last_seq=seqs[-1:],
               feed_seq=feed.seq, rejected=feed.rejected)
    checks.add('server_outage.mission_unchanged_after_recovery',
               r.view()['phase'] == 'moving' and 'cancel' not in r.kinds(), state=r.view())
    r.bridge.close()
    r.control.close()


def observation_loss(checks, folder):
    """대조: C서버는 살아 있고 CCTV 관측·인터넷이 끊긴다. 이때는 목표를 취소해야 한다."""
    for name, want in (('cctv', oc.CCTV_LOST), ('internet', oc.INTERNET_LOST)):
        r, sim, feed, server, pump = outage_rig(folder, f'loss_{name}.db')
        r.run(1.0)
        r.moving()
        sim.internet = name != 'internet'
        for _ in range(50):                 # 최대 5 초 안에 취소가 나가야 한다
            r.step(cctv=name != 'cctv')
            if 'cancel' in r.kinds():
                break
        cancel_after = round((r.now - 10 * SEC) / SEC - 1.1, 2)
        block = list(r.control.block(r.now))
        if 'cancel' in r.kinds():           # A 가 취소와 정지를 알린다
            r.reply('canceled')
            r.reply('stopped')
        pump(2.0)
        state = r.view()
        checks.add(f'contrast.{name}_loss_cancels_the_goal',
                   r.kinds() == ['move', 'cancel'] and block[2] == want
                   and (state['phase'], state['reason']) == ('operator_wait', want),
                   block=block, sent=r.kinds(), state=state, cancel_after_sec=cancel_after,
                   server_events=len(server.got), feed_pending=feed.pending)
        r.bridge.close()
        r.control.close()


def run():
    checks = Checks()
    with tempfile.TemporaryDirectory(prefix='p0_recovery_') as folder:
        for scenario in (restart_open, restart_cancel, server_outage, observation_loss):
            try:
                scenario(checks, folder)
            except Exception as error:   # noqa: BLE001 - 한 시나리오의 오류도 실패로 남긴다
                checks.add(scenario.__name__ + '.ran', False,
                           error=f'{type(error).__name__}: {error}')
    return {'passed': bool(checks.items) and all(c['passed'] for c in checks.items),
            'network': 'none', 'ros': 'none',
            'note': 'C 임의 기준, 다른 파트 미합의. Gazebo·실물 시험을 대신하지 않음',
            'checks': checks.items}


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[1])
    parser.add_argument('--out', help='결과 JSON 을 쓸 새 파일 (이미 있으면 실패)')
    args = parser.parse_args(argv)
    report = run()
    text = json.dumps(report, ensure_ascii=False, indent=2, default=str)
    if args.out:
        with open(args.out, 'x', encoding='utf-8') as out:
            out.write(text + '\n')
    print(text)
    return 0 if report['passed'] else 1


if __name__ == '__main__':
    sys.exit(main())
