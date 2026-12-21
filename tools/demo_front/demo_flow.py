"""
auto.py의 판정 규칙 (ROS 없이 시험할 수 있게 분리).

승인 → 도착(receipt) → 수령 → 복귀 완료(completed)를 **승인으로 열린 같은 mission_id**로만
인정한다. C mission_state(/mission_demo/mission_state, JSON, mission_bridge.mission_state)의
필드 이름과 뜻은 C 잠정(C-D1, D 미합의)이다. 여기서 쓰는 필드:
  mission_id, phase, point('handover'|'base'), a_result('success' …), stop_ns(정지 확인 시각),
  recovering, reason, received, unreceived, closed_on_site
서비스 응답 문구 형식도 C 잠정이다:
  approve 성공  → message = mission_id (mission_bridge._approve: 'demo-' + uuid hex)
  receive 성공  → 'received: mission <mission_id>, return to base next'

실패 쪽으로 닫는다(fail closed): 판단할 수 없으면 성공으로 보지 않는다.
이전 임무 ID는 approve를 부르기 **전에** freeze_before()로 고정한다. approve 응답을 기다리는 동안
이미 새 임무 상태가 먼저 올 수 있으므로, 그 사이 메시지는 이전 임무로 보지 않는다.
"""

import re

# C mission_bridge 형식 (C 잠정). 공백·쉼표가 없고 비어 있지 않아야 한다.
_MISSION_ID = re.compile(r'^[A-Za-z0-9][A-Za-z0-9_.:-]{0,127}$')
STUCK_PHASES = ('operator_wait', 'failed')
CLOSED_OTHER = ('unreceived', 'cancelled', 'rejected')


def approved_mission_id(success, message):
    """approve 응답 → 열린 mission_id, 아니면 None."""
    if success is not True or not isinstance(message, str):
        return None
    text = message.strip()
    return text if _MISSION_ID.match(text) else None


def receive_matches(success, message, mission_id):
    """receive 응답이 같은 임무의 수령 성공인지."""
    return bool(success is True and mission_id and isinstance(message, str)
                and message.startswith(f'received: mission {mission_id},'))


def _stopped(s):
    """A 결과 성공 + C 정지 확인 시각이 있는지 (상태에서 볼 수 있는 정지 증거)."""
    stop = s.get('stop_ns')
    return (s.get('a_result') == 'success' and isinstance(stop, int)
            and not isinstance(stop, bool) and stop > 0)


class Flow:
    """mission_state를 받아 같은 임무인지, 단계가 어디인지 판정한다."""

    def __init__(self):
        self.state = {}
        self.mission_id = None      # 승인으로 연 임무
        self.before = None          # approve 부르기 전 고정한 mission_id ('' = 없음)
        self.frozen = False
        self.foreign = None         # 승인 뒤 다른 mission_id를 본 경우 그 값

    def on_state(self, data):
        """새 mission_state 하나. 바뀐 핵심 필드가 있으면 True."""
        if not isinstance(data, dict):
            return False
        key = ('mission_id', 'phase', 'point', 'reason', 'recovering')
        changed = any(data.get(k) != self.state.get(k) for k in key)
        self.state = dict(data)
        mid = data.get('mission_id')
        if (self.mission_id is not None and mid and mid != self.mission_id
                and mid != self.before and self.foreign is None):
            # 승인 뒤 승인 전 ID(늦게 온 옛 메시지)는 '아직 아님'일 뿐이고, 제3의 ID는 불일치
            self.foreign = mid
        return changed

    def freeze_before(self):
        """approve 부르기 직전에 호출: 지금 보이는 임무 ID를 '이전 임무'로 고정."""
        self.before = self.state.get('mission_id') or ''
        self.frozen = True

    def approved(self, mission_id):
        if not self.frozen:
            raise RuntimeError('freeze_before()를 approve 전에 불러야 함')
        if self.before and mission_id == self.before:
            self.foreign = mission_id   # 이전 임무 ID가 승인 응답으로 옴: 새 임무 아님
        self.mission_id = mission_id

    def ours(self):
        """지금 상태가 승인한 그 임무인지."""
        return (self.mission_id is not None and self.foreign is None
                and self.state.get('mission_id') == self.mission_id)

    def stuck(self):
        s = self.state
        if self.foreign:
            return True
        if not self.ours():
            return False      # 아직 옛 메시지: 기다림 (시간 제한은 호출 쪽)
        return bool(s.get('recovering') or s.get('phase') in STUCK_PHASES
                    or s.get('phase') in CLOSED_OTHER or s.get('closed_on_site') is True)

    def at_receipt(self):
        s = self.state
        return (self.ours() and s.get('phase') == 'receipt' and s.get('point') == 'handover'
                and not s.get('recovering') and _stopped(s))

    def completed(self):
        s = self.state
        return (self.ours() and s.get('phase') == 'completed' and s.get('point') == 'base'
                and s.get('received') is True and s.get('unreceived') is False
                and not s.get('recovering') and s.get('closed_on_site') is False
                and _stopped(s))

    def why(self):
        s = self.state
        if self.foreign:
            return f'mission_id_mismatch approved={self.mission_id} seen={self.foreign}'
        return ' '.join(f'{k}={s.get(k)}' for k in (
            'mission_id', 'phase', 'point', 'a_result', 'stop_ns', 'reason', 'recovering',
            'received', 'unreceived', 'closed_on_site'))
