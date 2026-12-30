"""Pi 에서 쓰는 읽기 전용 D 연결. robot_mission.d_link 의 Server·Protocol 을 그대로 쓴다.

    link = ViewLink()                   # 127.0.0.1:18765 에서 바로 듣는다
    link.update(event, stamp_ns)        # 초당 서너 번. event 는 OnboardControl.update 가 돌려준 dict
    link.close()

D 화면에 판단 상태만 보여 주는 용도다. 임무를 만들지도 실행하지도 않는다.

- 상태는 늘 임무 없음(phase idle, mission_id '')이고 env 는 gazebo 다. 모의(mock)로 알리지 않는다.
- D 가 보낸 요청(approve, cancel, auto_off 포함)은 하나도 실행하지 않고 전부 거절한다.
  거절 사유 코드는 이미 D 로 나가고 있는 onboard_control 의 remote_blocked 를 다시 쓴다.
  읽기 전용 연결에 이 코드를 쓰는 것은 C 가 시험을 위해 임의로 정한 것이며 D 와 합의하지 않았다.
- 주소는 loopback 으로 고정이다. 인증·암호화가 없으므로(d_link) 다른 주소로 열지 않는다.
- update 가 멎으면 state 도 멎는다. state 는 D 에게 C 의 생존 신호이므로 멎은 판단을 새것처럼
  다시 보내지 않는다.
- event 의 reason(자유 문장)은 보내지 않는다. 임무 노드(_state_data)와 같은 일곱 항목만 보낸다.

ROS 를 쓰지 않는다. update 와 close 는 한 스레드에서 부른다.
"""
import json
import logging
import time
import uuid

from robot_mission import d_link
from robot_mission.onboard_control import REFUSED

HOST = '127.0.0.1'      # 고정. 인증이 없어 loopback 밖으로 열지 않는다
PORT = 18765
ENV = 'gazebo'
# 임무 노드 _state_data 가 D 로 넘기는 항목과 같다. reason(자유 문장)은 넣지 않는다.
DECISION_KEYS = ('action', 'api', 'local', 'internet_ok', 'cctv_ok', 'mission_id', 'phase')
# C 임의, D 미합의: 읽기 전용 연결의 거절 사유로 기존 코드 remote_blocked 를 다시 쓴다.
REASONS = d_link.reasons_of(REFUSED)
DETAIL = 'read-only view link: no request is executed'

log = logging.getLogger('pi_view_link')


class ViewLink:
    def __init__(self, port=PORT):
        """바로 듣기 시작한다. 포트를 못 열면 OSError."""
        self.protocol = d_link.Protocol(env=ENV, run_id=uuid.uuid4().hex)
        self.server = d_link.Server(HOST, port, encode=self.protocol.encode,
                                    error=self.protocol.error)
        self.address = self.server.address
        self.cid = None
        self.refused = 0            # 거절한 요청 수 (다시 보낸 것은 세지 않는다)
        self._sent_key = self._sent_at = None
        self._closed = False

    def update(self, event, stamp_ns):
        """D 가 보낸 줄에 답하고, 바뀌었거나 1초가 지났으면 state 를 보낸다."""
        if self._closed:
            return
        if not self.server.alive:
            self.server.start()     # 서버 스레드가 죽었으면 같은 소켓으로 다시 띄운다
        snapshot = self._snapshot(event, stamp_ns)
        inbox = self.server.inbox
        for _ in range(len(inbox)):     # 지금 와 있는 것만. 처리 중에 온 것은 다음 호출에
            self._on_event(inbox.popleft(), snapshot)
        self._publish(snapshot)

    def close(self):
        if not self._closed:
            self._closed = True
            self.server.close()

    # ------------------------------------------------------------ 내부
    @staticmethod
    def _snapshot(event, stamp_ns):
        decision = ({k: event.get(k) for k in DECISION_KEYS}
                    if isinstance(event, dict) else None)
        return {'stamp_ns': int(stamp_ns), 'mission_id': '', 'phase': 'idle', 'env': ENV,
                'auto_on': False, 'a_ready': False, 'onboard_decision': decision}

    def _send(self, msg):
        if self.cid is not None and msg is not None:
            self.server.send(self.cid, msg)

    def _on_event(self, event, snapshot):
        kind, cid = event[0], event[1]
        if kind == 'log':
            getattr(log, {'warn': 'warning'}.get(event[2], event[2]), log.info)(event[3])
        elif kind == 'connected':
            self.cid = cid
            self._send(self.protocol.hello())
            self._publish(snapshot, force=True)
        elif kind == 'closed':
            if cid == self.cid:
                self.cid = None
        elif cid != self.cid or not self.server.live(cid):
            return
        elif kind == 'oversize':
            self._send(self.protocol.error(d_link.BAD_FRAME,
                                           f'line longer than {d_link.MAX_LINE} bytes'))
        elif kind == 'line':
            for msg in self._on_line(event[2]):
                self._send(msg)

    def _on_line(self, line):
        msg, error = self.protocol.parse(line)
        if error is not None:
            return [error]
        if msg['type'] == 'ping':
            return []
        again = self.protocol.seen(msg)     # 같은 request_id 를 다시 보내면 첫 답을 다시 준다
        if again is not None:
            return again
        self.refused += 1
        return [self.protocol.reply(msg, False, REASONS, '', DETAIL)]

    def _publish(self, snapshot, force=False):
        if self.cid is None:
            return
        now = time.monotonic()
        # 시각은 변화로 치지 않는다 (d_link.change_key 와 같은 규칙)
        key = json.dumps({k: v for k, v in snapshot.items() if k != 'stamp_ns'}, sort_keys=True)
        if (force or key != self._sent_key or self._sent_at is None
                or now - self._sent_at >= d_link.STATE_PERIOD_SEC):
            self._sent_key, self._sent_at = key, now
            self._send(self.protocol.state(d_link.d_state(snapshot)))
            self._send(self.protocol.holds())   # 읽기 전용이라 승인 대기 항목은 늘 없다
