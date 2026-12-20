"""
D ↔ C 연결부의 모의(MockMissionLink).

실제 연결부는 mission_tcp.TcpMissionLink다
(console_node의 mission_link 파라미터: mock | tcp). 화면 쪽 코드는 아래 메서드만 쓴다.

    submit(request, now)   요청 전달 (Request: console_state.Request). 보냈으면 True
    poll(now)              도착한 응답 목록
                           ('c', request_id, accepted, reason[, extra])
                           ('a', request_id, ok, detail[, extra])
                           tcp는 'hello'·'state'·'lost'·'log' 사건도 준다 (mission_tcp 참고)
    snapshot()             현재 임무 상태 사전 (화면 표시용). 배정 로봇
                           assigned_robot과 배정 후보 candidates는 C가 준 값만
                           담고, 없으면 None이다 (D는 배정을 추정하지 않는다, UI 설계 M7)
    holds()                C가 운영자 승인을 기다리는 항목 목록 (확인 필요 목록용)

모의 연결부는 C 판단 규칙을 흉내 내지 않는다. 화면이 세 단계와 무응답을
제대로 보여 주는지 확인하기 위한 대역이며, 화면에 '모의'로 표시한다.
다만 흐름은 C 12-19 구현과 같게 둔다 (작업 09 R8·R10): approve는 hold_id로 대기 항목을
가리키고 다르면 hold_mismatch로 거부하며, A 단계 없는 종류(NO_A_KINDS)는 C 수락에서
상태를 바꾸고 A 결과를 보내지 않는다.
D-10 복구 요청 4종도 받는다 (작업 10 R9): return_unreceived·resume은 C 수락 뒤 A 확인,
recover·close_on_site는 C 수락으로 끝. close_on_site는 args.on_site_confirmed가 true가 아니면
stop_evidence로 거부한다(C fixed_mission.close_on_site와 같은 사유 코드).
"""
from robot_console.console_state import NO_A_KINDS

MOCK_NORMAL = 'normal'      # C 수락 → A 확인
MOCK_C_REJECT = 'c_reject'  # C가 항상 거부
MOCK_C_SILENT = 'c_silent'  # C 무응답
MOCK_A_SILENT = 'a_silent'  # C 수락 후 A 무응답
MOCK_A_FAIL = 'a_fail'      # C 수락 후 A 실패 보고
MOCK_MODES = (MOCK_NORMAL, MOCK_C_REJECT, MOCK_C_SILENT, MOCK_A_SILENT, MOCK_A_FAIL)


class MockMissionLink:
    """C·A 대역. c_delay, a_delay초 뒤 응답한다."""

    source = 'mock'

    def __init__(self, mode=MOCK_NORMAL, c_delay=0.5, a_delay=1.5, hold_since=None):
        """hold_since가 주어지면 그 벽시계 시각부터 승인 대기 항목 하나를 모의로 둔다."""
        if mode not in MOCK_MODES:
            raise ValueError(f'모의 모드는 {MOCK_MODES} 중 하나: {mode}')
        self.mode = mode
        self.c_delay = float(c_delay)
        self.a_delay = float(a_delay)
        self._pending = []   # (응답 시각, 응답, 적용할 상태 변화)
        self._mission = {
            'mission_id': 'M-MOCK-001',
            'state': 'PENDING',
            'auto_mode': False,
            'target_key': 'cam0/s1/7',
            'ppe': 'helmet',
            'delivery_mode': 'fixed',
            'hold_reason': '',
            # 배정은 C가 정한다. 모의는 C 배정 규칙을 흉내 내지 않으므로 늘 None이다.
            'assigned_robot': None,
            'candidates': None,
            # C state의 복구 잠금 (작업 10 R6). 모의는 잠그지 않는다.
            'recovering': False,
            'reason': '',
        }
        self._hold = None
        if hold_since is not None:
            self._hold = {
                'hold_id': 'H-MOCK-1',
                'mission_id': self._mission['mission_id'],
                'target_key': self._mission['target_key'],
                'ppe': self._mission['ppe'],
                'reason': 'auto_off',          # 보류 사유 ID (C 계약 전 모의 값)
                'reason_text': '자동 출동 꺼짐 (모의)',
                'candidates': None,            # 배정 후보: C 미제공
                'robot_id': None,
                'since': float(hold_since),
                'source': self.source,
            }

    def submit(self, request, now):
        """모의는 같은 프로세스 안이라 늘 보낸 것으로 본다 (True)."""
        rid = request.request_id
        c_at = now + self.c_delay
        if self.mode == MOCK_C_SILENT:
            return True
        if self.mode == MOCK_C_REJECT:
            self._pending.append((c_at, ('c', rid, False, '모의 거부'), None))
            return True
        hold_id = getattr(request, 'hold_id', None)
        if (request.kind == 'approve' and hold_id is not None
                and (self._hold is None or self._hold['hold_id'] != hold_id)):
            self._pending.append((c_at, ('c', rid, False, 'hold_mismatch',
                                         {'reasons': ['hold_mismatch']}), None))
            return True
        args = getattr(request, 'args', None) or {}
        if request.kind == 'close_on_site' and args.get('on_site_confirmed') is not True:
            self._pending.append((c_at, ('c', rid, False, 'stop_evidence',
                                         {'reasons': ['stop_evidence']}), None))
            return True
        if request.kind in NO_A_KINDS:
            # A 단계 없는 종류: C 수락에서 상태를 바꾸고 끝난다 (C 14절 1)
            self._pending.append((c_at, ('c', rid, True, ''), request.kind))
            return True
        self._pending.append((c_at, ('c', rid, True, ''), None))
        if self.mode == MOCK_A_SILENT:
            return True
        a_at = c_at + self.a_delay
        if self.mode == MOCK_A_FAIL:
            self._pending.append((a_at, ('a', rid, False, '모의 실패'), None))
            return True
        self._pending.append((a_at, ('a', rid, True, '모의 확인'), request.kind))
        return True

    def poll(self, now):
        due = [p for p in self._pending if p[0] <= now]
        self._pending = [p for p in self._pending if p[0] > now]
        out = []
        for _, event, kind in sorted(due, key=lambda p: p[0]):
            if kind:
                self._apply(kind)
            out.append(event)
        return out

    def _apply(self, kind):
        m = self._mission
        if kind == 'approve':
            m['state'] = 'NAVIGATING'
            self._hold = None   # 승인이 A까지 확인되면 모의 보류를 푼다
        elif kind == 'cancel':
            m['state'] = 'CANCELED'
        elif kind == 'pickup':
            m['state'] = 'RETURNING'
        elif kind == 'auto_on':
            m['auto_mode'] = True
        elif kind == 'auto_off':
            m['auto_mode'] = False
        elif kind == 'return_unreceived':
            m['state'] = 'RETURNING'
        elif kind == 'resume':
            m['state'] = 'NAVIGATING'
        elif kind == 'recover':
            m['recovering'] = False
        elif kind == 'close_on_site':
            m['state'] = 'CLOSED'
            m['recovering'] = False

    def snapshot(self):
        return dict(self._mission, source=self.source, mode=self.mode)

    def holds(self):
        return [dict(self._hold)] if self._hold else []

    def view(self):
        """연결 상태 (화면 표시용). 모의는 늘 같은 프로세스 안이다."""
        return {'kind': 'mock', 'status': 'connected', 'status_label': '모의 (연결 없음)',
                'mode': self.mode, 'holds_provided': True}

    def close(self, timeout=0.0):
        """모의는 정리할 것이 없다."""
        return True
