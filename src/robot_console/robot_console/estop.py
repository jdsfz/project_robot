"""
대시보드 비상 정지 (ROS 불필요, 작업 12).

D 규칙 「D는 A에 직접 명령하지 않는다」의 예외 하나다 (사용자 결정 12-21, A 요청). C를 거치지 않고
A 안전 감시의 `{접두어}/safety/estop`(std_msgs/Bool)에 바로 낸다. 이 모듈은 켬·반복·해제 상태만
정하고, 실제로 내는 일은 노드가 한다.

A 쪽 규칙 (safety_monitor.py, estop_key.py):
  - A는 받은 값을 기억만 한다. 재시작하면 False로 돌아간다. 그래서 켠 동안 1 s마다 True를 다시 낸다.
  - 해제는 False를 한 번만 낸다. 시작·종료 때는 아무것도 내지 않는다.
"""

# 켬을 되풀이해 내는 간격(s). A estop_key와 같다.
REPEAT_SEC = 1.0
# 기록에 남기는 최대 건수 (요청 기록 RequestTracker와 별개)
LOG_KEEP = 50

KIND_ON = 'on'
KIND_OFF = 'off'
KIND_LABELS = {KIND_ON: '비상 정지 켬 (로봇에 직접)', KIND_OFF: '비상 정지 해제 (로봇에 직접)'}

# A 확인 판정
CONF_NONE = 'none'               # D가 켠 것도, A가 비상 정지인 것도 아님
CONF_WAITING = 'waiting'         # D가 켬을 보냈고 아직 기한 안
CONF_CONFIRMED = 'confirmed'     # D가 켬을 보냈고 모든 로봇의 A 정지 사유가 비상 정지
CONF_UNCONFIRMED = 'unconfirmed'   # D가 켬을 보낸 지 기한이 지났는데 A 확인이 없음
CONF_OTHER = 'other'             # D가 켠 것이 아닌데 A가 비상 정지 (다른 곳에서 켬)


class EstopController:
    """켬·반복·해제 상태. 시간은 호출하는 쪽이 monotonic(now)과 벽시계(wall)로 준다."""

    def __init__(self, repeat_sec=REPEAT_SEC):
        self.repeat_sec = float(repeat_sec)
        self.on = False
        self.on_since_wall = None     # 이번 켬을 처음 보낸 벽시계 시각 (화면 표시용)
        self.on_since = None          # 같은 순간의 monotonic 시각 (A 확인 기한 계산용, 작업 28 R3)
        self.last_on_wall = None      # 마지막으로 True를 낸 시각
        self.last_off_wall = None     # 해제(False)를 낸 시각
        self.last_latency_ms = None   # 마지막 켬·해제의 HTTP 수신 → publish 지연
        self.next_due = None
        self.log = []                 # 요청 기록: {'kind', 'label', 'operator', 'wall', 'latency_ms'}

    def turn_on(self, now, wall, operator, latency_ms=None):
        """켬 한 번을 눌렀다. 지금 내야 할 값 목록(True 하나)을 돌려준다."""
        if not self.on:
            self.on_since_wall = wall
            self.on_since = now
        self.on = True
        self.last_on_wall = wall
        self.next_due = now + self.repeat_sec
        self._record(KIND_ON, operator, wall, latency_ms)
        return [True]

    def turn_off(self, now, wall, operator, latency_ms=None):
        """해제를 눌렀다. False를 한 번만 내고 반복을 멈춘다 (이미 꺼져 있어도 한 번 낸다)."""
        self.on = False
        self.on_since_wall = None
        self.on_since = None
        self.next_due = None
        self.last_off_wall = wall
        self._record(KIND_OFF, operator, wall, latency_ms)
        return [False]

    def due(self, now, wall):
        """켠 동안 반복 시각이 되었으면 [True], 아니면 []. 꺼져 있으면 아무것도 내지 않는다."""
        if not self.on or self.next_due is None or now < self.next_due:
            return []
        self.next_due = now + self.repeat_sec
        self.last_on_wall = wall
        return [True]

    def _record(self, kind, operator, wall, latency_ms):
        self.last_latency_ms = latency_ms
        self.log.append({'kind': kind, 'label': KIND_LABELS[kind], 'operator': operator,
                         'wall': wall, 'latency_ms': latency_ms})
        del self.log[:-LOG_KEEP]

    def view(self, stop_inputs, wall, now=None):
        """
        /api/state의 estop 값.

        stop_inputs는 {robot_id: 그 로봇의 stop_reason 입력 view}. D가 보낸 것(sending·시각)과
        A 확인(confirmation)을 나눠 준다. 보냈다는 것만으로 정지라고 하지 않는다.

        now(monotonic)를 주면 A 확인 기한을 켠 뒤 지난 monotonic 시간으로 잰다 (노드는 늘 준다.
        벽시계가 뒤로 가도 기한이 늘어나지 않게, 작업 28 R3). 안 주면 벽시계 차이로 잰다.
        """
        since, at = (self.on_since_wall, wall) if now is None else (self.on_since, now)
        return {
            'sending': self.on,
            'on_since': self.on_since_wall,
            'last_on': self.last_on_wall,
            'last_off': self.last_off_wall,
            'repeat_sec': self.repeat_sec,
            'last_latency_ms': self.last_latency_ms,
            'log': list(reversed(self.log)),
            'confirmation': confirmation(self.on, since, stop_inputs, at),
        }


def is_estop(inp, code_estop):
    """한 로봇의 stop_reason 입력이 지금 값(단절 아님)으로 비상 정지인가."""
    value = inp.get('value') if isinstance(inp, dict) else None
    return (isinstance(inp, dict) and inp.get('status') == 'ok' and isinstance(value, dict)
            and value.get('code') == code_estop)


def confirmation(d_sending, on_since, stop_inputs, now, code_estop=2):
    """
    D 켬 상태와 A 정지 사유로 A 확인 단계를 정한다.

    on_since(켠 시각)와 now(지금)는 같은 시계의 값이어야 한다 (노드는 monotonic).
    기한은 stop_reason 입력의 timeout_s(가장 긴 것). code_estop은 A safety_monitor.REASON_ESTOP.
    """
    inputs = list(stop_inputs.values())
    all_estop = bool(inputs) and all(is_estop(i, code_estop) for i in inputs)
    any_estop = any(is_estop(i, code_estop) for i in inputs)
    if d_sending:
        if all_estop:
            return CONF_CONFIRMED
        limit = max([i.get('timeout_s') or 0 for i in inputs] or [0])
        if on_since is not None and now - on_since <= limit:
            return CONF_WAITING
        return CONF_UNCONFIRMED
    return CONF_OTHER if any_estop else CONF_NONE
