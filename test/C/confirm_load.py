#!/usr/bin/env python3
"""
보관함 적재 확인과 인계점 대상 재확인 도구 (C 시험용, 다른 파트 미합의). mock·Gazebo에서 sim_locker_enabled를 켰을 때만 쓴다.

  python3 test/C/confirm_load.py status                 # 지금 임무와 단계 보기
  python3 test/C/confirm_load.py confirm --mission-id demo-... --operator 이름
  python3 test/C/confirm_load.py targets                 # 지금 B 관측의 사람과 추적 ID 보기
  python3 test/C/confirm_load.py reconfirm --mission-id demo-... --track-id 7 --operator 이름
  python3 test/C/confirm_load.py --via tcp confirm ...   # D 화면이 연결돼 있지 않을 때

reconfirm은 인계점에 도착했는데 B가 그 작업자에게 새 추적 ID를 줬을 때 쓴다. 누구인지는 사람이 눈으로
확인하고 ID를 직접 적는다. 도구는 ID를 고르거나 추천하지 않는다. 재확인은 수령이 아니다: 수령은 그 뒤
따로 요청한다. 토픽 경로에서만 된다.

사람이 안전모를 실은 것을 본 뒤 한 번 부르는 도구다. 기다렸다가 저절로 확인하는 기능은 일부러 없다:
그 임무가 지금 적재 대기(phase=loading)가 아니면 보내지 않고 끝난다. confirm은 'loaded'를 직접
입력해야 보낸다. reconfirm은 새 추적 ID를 한 번 더 입력한다. 입력 창이 없는 곳에서는 --loaded,
--same-worker로 같은 뜻을 밝힌다.

기본 경로 ros는 /mission_demo/confirm_load 토픽을 쓴다. D 화면이 C TCP의 하나뿐인 연결을 쓰는 동안에도
된다(같은 ROS_DOMAIN_ID 필요). 판정과 중복 방지는 두 경로 모두 C 임무 노드가 한다.
종료 코드: 0 수락(status는 상태 받음), 1 응답·상태 없음, 2 보내지 않음, 3 C가 거부.
1이면 확인됐는지 모른다. 먼저 status를 본다: loaded가 true이거나(confirm) target이 새 ID면(reconfirm) 이미
된 것이니 다시 보내지 않는다. 아직 대기 중일 때만 출력된 --request-id를 그대로 붙여 다시 보낸다.
"""

import argparse
import json
import sys
import time
import uuid

from d_tcp_client import TcpMissionLink

REQUEST_TOPIC = '/mission_demo/confirm_load'
REPLY_TOPIC = '/mission_demo/confirm_load_reply'
STATE_TOPIC = '/mission_demo/mission_state'
SHOWN = ('mission_id', 'phase', 'point', 'loaded', 'target', 'reason', 'recovering')


def build(mission_id, operator, request_id, track_id=None):
    """요청 전문 (TCP와 토픽이 같은 모양). track_id가 있으면 대상 재확인."""
    again = track_id is not None
    return {'v': 1, 'type': 'request', 'sent_ms': int(time.time() * 1000),
            'request_id': request_id, 'kind': 'reconfirm_target' if again else 'confirm_load',
            'mission_id': mission_id, 'operator': operator,
            'args': {'track_id': track_id} if again else {}}


def why_not(state, mission_id, again=False):
    """지금 보내면 안 되는 이유, 보내도 되면 ''."""
    if not state.get('locker_enabled'):
        return '보관함 기능이 꺼져 있음 (sim_locker_enabled)'
    if state.get('mission_id') != mission_id:
        return f'열린 임무가 다름: {state.get("mission_id") or "없음"}'
    if again:       # 도착·정지·대상 조건은 C 임무 노드가 판정한다
        ok = state.get('loaded') is True and state.get('point') == 'handover'
        return '' if ok else f'적재 뒤 인계점 단계가 아님: point={state.get("point")}'
    if state.get('phase') != 'loading':
        return f'적재 대기가 아님: phase={state.get("phase")}'
    return ''


def people(frame):
    """B 관측 한 프레임을 사람별 한 줄로. 고르지 않고 있는 그대로 보인다."""
    helmet, track = ('UNKNOWN', 'WORN', 'NOT_WORN'), ('', 'TRACKED', 'LOST', 'EXPIRED')
    return [{'track_id': o.track_id, 'track': track[o.track_state],
             'helmet_confirmed': helmet[o.helmet.confirmed_state],
             'position': [round(o.position.x, 2), round(o.position.y, 2)]
             if o.position_valid else None} for o in frame.observations]


class RosWay:
    """토픽 한 쌍으로 묻고 답을 받는다."""

    def __init__(self):
        import rclpy
        from std_msgs.msg import String
        self.rclpy, self.String = rclpy, String
        self.last, self.replies = None, []
        rclpy.init()
        self.node = rclpy.create_node('confirm_load_' + uuid.uuid4().hex[:8])
        self.pub = self.node.create_publisher(String, REQUEST_TOPIC, 10)
        self.node.create_subscription(String, STATE_TOPIC, self._on_state, 10)
        self.node.create_subscription(
            String, REPLY_TOPIC, lambda m: self.replies.append(json.loads(m.data)), 10)

    def _on_state(self, msg):
        self.last = json.loads(msg.data)

    def _until(self, done, sec):
        end = time.monotonic() + sec
        while not done() and time.monotonic() < end:
            self.rclpy.spin_once(self.node, timeout_sec=0.1)
        return done()

    def state(self, sec):
        self.last = None        # 입력을 기다리는 동안 쌓인 옛 상태로 판단하지 않게 새로 받는다
        for _ in range(20):     # 쌓인 것을 먼저 비운다
            self.rclpy.spin_once(self.node, timeout_sec=0.0)
        self.last = None
        self._until(lambda: self.last is not None, sec)
        return self.last

    def frame(self, sec):
        """B 관측 한 프레임 (읽기만), 없으면 None."""
        from project_robot_interfaces.msg import TargetObservationArray
        got = []
        sub = self.node.create_subscription(
            TargetObservationArray, '/perception/observations', got.append, 10)
        self._until(lambda: got, sec)
        self.node.destroy_subscription(sub)
        return got[-1] if got else None

    def ask(self, msg, sec):
        # 답을 놓치지 않게 양쪽 연결을 확인한 뒤 보낸다
        if not self._until(lambda: self.pub.get_subscription_count()
                           and self.node.count_publishers(REPLY_TOPIC), sec):
            return None
        self.pub.publish(self.String(data=json.dumps(msg, ensure_ascii=False)))
        mine = [None]

        def got():
            mine[0] = next((r for r in self.replies
                            if r.get('request_id') == msg['request_id']), None)
            return mine[0] is not None
        self._until(got, sec)
        return mine[0]

    def close(self):
        self.node.destroy_node()
        self.rclpy.try_shutdown()


class TcpWay:
    """C TCP 서버에 직접 붙는다. 연결은 하나뿐이라 D 화면이 있으면 거절된다."""

    def __init__(self, host, port):
        self.got = []
        self.link = TcpMissionLink(host, port, on_message=self.got.append)

    def state(self, sec):
        self.got.clear()
        end = time.monotonic() + sec
        while time.monotonic() < end:
            state = next((m for m in reversed(self.got) if m.get('type') == 'state'), None)
            if state:
                return state
            if self.link.refused_busy():
                print('busy: 다른 연결(D 화면)이 있음. --via ros를 쓰세요', file=sys.stderr)
                return None
            time.sleep(0.05)
        return None

    def ask(self, msg, sec):
        if not self.link._send(msg):
            return None
        end = time.monotonic() + sec
        while time.monotonic() < end:
            reply = next((m for m in list(self.got) if m.get('type') in ('c_reply', 'error')
                          and m.get('request_id') == msg['request_id']), None)
            if reply:
                return reply
            time.sleep(0.05)
        return None

    def close(self):
        self.link.close()


def run(way, a, ask_human=input, interactive=None):
    """한 번 실행하고 종료 코드를 돌려준다. way는 state()와 ask()를 가진 경로."""
    if a.cmd == 'targets':
        frame = way.frame(a.wait)
        if frame is None:
            print('B 관측이 오지 않음', file=sys.stderr)
            return 1
        print(json.dumps({'camera_id': frame.camera_id, 'session_id': frame.session_id,
                          'people': people(frame)}, ensure_ascii=False), flush=True)
        return 0
    again = a.cmd == 'reconfirm'
    state = way.state(a.wait)
    if state is None:
        print('C 임무 상태가 오지 않음 (ROS_DOMAIN_ID·포트 확인)', file=sys.stderr)
        return 1
    print(json.dumps({k: state.get(k) for k in SHOWN}, ensure_ascii=False), flush=True)
    if a.cmd == 'status':
        return 0
    why = why_not(state, a.mission_id, again)
    if why or not a.operator.strip():
        print(f'보내지 않음: {why or "--operator가 비어 있음"}', file=sys.stderr)
        return 2
    word = str(a.track_id) if again else 'loaded'
    if again:
        print(f'이전 대상 {state.get("target")} -> 새 추적 ID {a.track_id}', flush=True)
    if not (a.same_worker if again else a.loaded):
        interactive = sys.stdin.isatty() if interactive is None else interactive
        if not interactive:
            print('보내지 않음: 입력 창이 없음. 눈으로 확인했으면 '
                  + ('--same-worker' if again else '--loaded'), file=sys.stderr)
            return 2
        text = (f'같은 작업자가 맞으면 새 추적 ID {word} 입력: ' if again
                else '안전모를 실었으면 loaded 입력: ')
        try:
            typed = ask_human(f'{a.mission_id}: {text}').strip()
        except EOFError:
            typed = ''
        if typed != word:
            print('보내지 않음: 확인하지 않음', file=sys.stderr)
            return 2
    rid = a.request_id or ('C-TARGET-' if again else 'C-LOAD-') + uuid.uuid4().hex
    print(f'request_id={rid}', flush=True)
    reply = way.ask(build(a.mission_id, a.operator, rid, a.track_id if again else None), a.wait)
    if reply is None:
        done, waiting = ((f'target이 추적 ID {a.track_id}', 'target이 이전 ID이고 아직 인계점') if again
                         else ('loaded가 true', 'loaded가 false이고 phase=loading'))
        print(f'응답 없음: 처리됐는지 모름. 먼저 status를 보세요.\n'
              f'  {done}이면 이미 처리됨: 다시 보내지 않음\n'
              f'  {waiting}이면 같은 ID로 다시 보냄: --request-id {rid}\n'
              '  그 밖이면 보내지 않고 임무 상태부터 확인', file=sys.stderr)
        return 1
    print(json.dumps(reply, ensure_ascii=False), flush=True)
    return 0 if reply.get('accepted') is True else 3


def parser():
    ap = argparse.ArgumentParser(description='보관함 적재 확인 (C 시험용, 다른 파트 미합의)')
    ap.add_argument('--via', choices=('ros', 'tcp'), default='ros')
    ap.add_argument('--host', default='127.0.0.1')
    ap.add_argument('--port', type=int, default=8765)
    ap.add_argument('--wait', type=float, default=5.0, help='상태와 응답을 기다리는 초')
    sub = ap.add_subparsers(dest='cmd', required=True)
    sub.add_parser('status')
    c = sub.add_parser('confirm')
    c.add_argument('--mission-id', required=True)
    c.add_argument('--operator', required=True)
    c.add_argument('--request-id', default='', help='응답이 없고 status가 아직 대기 중일 때만')
    c.add_argument('--loaded', action='store_true', help='안전모를 실은 것을 확인했음 (입력 생략)')
    sub.add_parser('targets')
    c = sub.add_parser('reconfirm')
    c.add_argument('--mission-id', required=True)
    c.add_argument('--track-id', type=int, required=True, help='눈으로 확인한 작업자의 새 추적 ID')
    c.add_argument('--operator', required=True)
    c.add_argument('--request-id', default='', help='응답이 없고 status가 아직 대기 중일 때만')
    c.add_argument('--same-worker', action='store_true',
                   help='같은 작업자인 것을 눈으로 확인했음 (입력 생략)')
    return ap


def main(argv=None):
    ap = parser()
    a = ap.parse_args(argv)
    if a.via == 'tcp' and a.cmd in ('targets', 'reconfirm'):
        ap.error(f'{a.cmd}은 --via ros에서만 됨')
    way = RosWay() if a.via == 'ros' else TcpWay(a.host, a.port)
    try:
        return run(way, a)
    finally:
        way.close()


if __name__ == '__main__':
    sys.exit(main())
