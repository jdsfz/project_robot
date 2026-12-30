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
# 작업 33 R9: 중계 2판(CTM2)에서는 같은 TCP 연결로 중계에 보내고 중계가 로봇에 낸다 (로봇에 직접이 아님)
KIND_LABELS_RELAY = {KIND_ON: '비상 정지 켬 (중계 경유)', KIND_OFF: '비상 정지 해제 (중계 경유)'}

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

    def turn_on(self, now, wall, operator, latency_ms=None, sent=True):
        """
        켬 한 번을 눌렀다. 지금 내야 할 값 목록(True 하나)을 돌려준다.

        sent=False는 「켬을 눌렀지만 지금은 내보내지 못했다」(작업 33 R7, 중계 끊김)이다. 켬 상태는 기억하되
        마지막으로 낸 시각은 바꾸지 않고, 보낼 수 있게 되면 바로 내도록 반복 시각을 지금으로 둔다.
        """
        if not self.on:
            self.on_since_wall = wall
            self.on_since = now
        self.on = True
        if sent:
            self.last_on_wall = wall
        self.next_due = now + self.repeat_sec if sent else now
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

    def is_due(self, now):
        """켠 상태이고 반복 시각이 되었는지 (상태를 바꾸지 않고 보기만 한다)."""
        return self.on and self.next_due is not None and now >= self.next_due

    def due(self, now, wall):
        """켠 동안 반복 시각이 되었으면 [True], 아니면 []. 꺼져 있으면 아무것도 내지 않는다."""
        if not self.is_due(now):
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

        now(monotonic)를 주면 A 확인 기한을 켠 뒤 지난 monotonic 시간으로 잰다 (벽시계가 뒤로 가도
        기한이 늘어나지 않게, 작업 28 R3). 안 주면 벽시계 차이로 잰다. 노드는 이 메서드를 쓰지 않고
        EstopFleet.view(단조 시각만)를 쓴다. 벽시계 경로는 기존 시험(test_estop.py)이 now 없이
        부르고 있어 남겼다 (작업 36 R3).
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


# 여러 로봇의 판정을 하나로 줄일 때의 순서 (앞이 이긴다). 경고(확인 안 됨·다른 곳에서 켬)가
# 다른 로봇의 「확인」에 가려지지 않게 경고 쪽을 앞에 둔다 (작업 31 R5).
CONF_ORDER = (CONF_UNCONFIRMED, CONF_OTHER, CONF_WAITING, CONF_CONFIRMED, CONF_NONE)


def overall_confirmation(per_robot):
    """로봇별 판정들에서 전체 판정 하나를 고른다 (CONF_ORDER에서 가장 앞선 것, 없으면 none)."""
    found = set(per_robot)
    for conf in CONF_ORDER:
        if conf in found:
            return conf
    return CONF_NONE


def _latest(walls):
    """None이 아닌 시각 가운데 가장 늦은 것을 돌려준다. 없으면 None."""
    known = [w for w in walls if w is not None]
    return max(known) if known else None


class EstopFleet:
    """
    로봇별 비상 정지 켬 상태 (작업 31).

    로봇마다 EstopController 하나를 두고, 대상이 None이면 전부, 로봇 ID면 그 로봇만 켜고 끈다.
    turn_on·turn_off·due는 낼 값을 [(로봇 ID, bool)] 목록으로 돌려준다. 실제 발행은 노드가 한다.
    기록(log)은 요청 한 건에 한 줄이고 대상(robot: None이면 전부)을 함께 남긴다.

    잠금은 부르는 쪽(노드의 lock)이 잡는다. 이 클래스 안에서는 시계를 읽지 않는다.
    """

    def __init__(self, robot_ids, repeat_sec=REPEAT_SEC, labels=None):
        self.repeat_sec = float(repeat_sec)
        self.labels = dict(KIND_LABELS if labels is None else labels)   # 기록에 남길 문구 (경로별)
        self.units = {rid: EstopController(self.repeat_sec) for rid in robot_ids}
        self.last_latency_ms = None
        self.log = []

    def check_target(self, robot):
        """대상이 None(전부)이거나 설정된 로봇 ID인지 본다. 아니면 ValueError (아무것도 바꾸지 않음)."""
        if robot is None:
            return
        if not isinstance(robot, str):
            raise ValueError(f'robot은 로봇 ID 문자열이거나 없어야 합니다: {robot!r}')
        if robot not in self.units:
            raise ValueError(f'모르는 로봇입니다: {robot!r} (설정된 로봇: {list(self.units)})')

    def _targets(self, robot):
        self.check_target(robot)
        return list(self.units) if robot is None else [robot]

    def turn_on(self, now, wall, operator, robot=None, latency_ms=None, failed=None):
        """
        대상을 켠다. 대상마다 True를 바로 한 번 낸다.

        이미 켜진 로봇은 켠 시각을 바꾸지 않고 반복 주기만 지금부터 다시 센다 (EstopController와 같음).
        failed(사유 문구)를 주면 「켬을 눌렀지만 내보내지 못했다」로 기록한다: 켬 상태는 기억하고 기록에
        사유를 남긴다 (작업 33 R7).
        """
        targets = self._targets(robot)
        out = [(rid, v) for rid in targets
               for v in self.units[rid].turn_on(now, wall, operator, latency_ms,
                                                sent=failed is None)]
        self._record(KIND_ON, operator, wall, latency_ms, robot, targets, failed)
        return out

    def off_failed(self, wall, operator, robot, failed):
        """
        해제를 눌렀지만 내보내지 못했다 (작업 33 R7). 기록만 남기고 어떤 로봇의 상태도 바꾸지 않는다.

        해제는 나중에 다시 보내지 않으며, 켜 둔 로봇은 켠 상태 그대로다 (다시 연결되면 켬이 이어진다).
        """
        self._record(KIND_OFF, operator, wall, None, robot, self._targets(robot), failed)

    def due_robots(self, now):
        """반복 주기가 된 로봇 ID (상태를 바꾸지 않는다). 보낼 수 있는지 먼저 볼 때 쓴다."""
        return [rid for rid, unit in self.units.items() if unit.is_due(now)]

    def turn_off(self, now, wall, operator, robot=None, latency_ms=None):
        """대상을 끈다. 꺼져 있던 로봇에도 False를 한 번 낸다 (다른 곳에서 켠 것도 풀 수 있게)."""
        targets = self._targets(robot)
        out = [(rid, v) for rid in targets
               for v in self.units[rid].turn_off(now, wall, operator, latency_ms)]
        self._record(KIND_OFF, operator, wall, latency_ms, robot, targets)
        return out

    def due(self, now, wall):
        """켜 둔 로봇 가운데 반복 주기가 된 것만 [(로봇 ID, True)]로 돌려준다."""
        return [(rid, v) for rid, unit in self.units.items() for v in unit.due(now, wall)]

    def sending_robots(self):
        """지금 켬을 보내는 로봇 ID (설정 순서)."""
        return [rid for rid, unit in self.units.items() if unit.on]

    def _record(self, kind, operator, wall, latency_ms, robot, targets, failed=None):
        self.last_latency_ms = latency_ms
        self.log.append({'kind': kind, 'label': self.labels[kind], 'operator': operator,
                         'wall': wall, 'latency_ms': latency_ms,
                         # 대상: robot이 None이면 전부. robots는 그때 값을 낸 로봇들
                         'robot': robot, 'robots': list(targets)})
        if failed is not None:
            self.log[-1]['failed'] = failed   # 내보내지 못한 요청 (사유). 보낸 요청에는 이 키가 없다
        del self.log[:-LOG_KEEP]

    def view(self, stop_inputs, wall, now):
        """
        화면에 줄 상태를 만든다. 기존 키(로봇 전체 기준)는 그대로 두고 로봇별 값을 더한다.

        now(monotonic)는 꼭 준다: 확인 기한은 켠 뒤 지난 monotonic 시간으로만 잰다 (작업 36 R3에서
        벽시계로 재는 경로를 지웠다). wall은 판정에 쓰이지 않는다 (호출 형태를 바꾸지 않으려고 남긴 자리).

        기존 키의 뜻 (로봇이 1대면 EstopController.view와 같은 값):
          sending       한 대에라도 켬을 보내는 중
          on_since      켬을 보내는 로봇들 가운데 가장 먼저 켠 시각
          last_on·last_off  어느 로봇에든 마지막으로 True(반복 포함)·False를 낸 시각
          confirmation  로봇별 판정을 CONF_ORDER로 줄인 것 (한 대라도 unconfirmed·other면 그 값)
        더한 키: per_robot(로봇별 sending·on_since·last_on·last_off·confirmation),
        sending_robots(켬을 보내는 로봇 ID).
        """
        per_robot = {}
        for rid, unit in self.units.items():
            # 그 로봇의 입력이 없으면 수신 전으로 본다 (빈 입력을 「확인」으로 치지 않게)
            inp = stop_inputs.get(rid, {'status': 'never', 'timeout_s': 0, 'value': None})
            per_robot[rid] = {
                'sending': unit.on,
                'on_since': unit.on_since_wall,
                'last_on': unit.last_on_wall,
                'last_off': unit.last_off_wall,
                'confirmation': confirmation(unit.on, unit.on_since, {rid: inp}, now),
            }
        on_walls = [u.on_since_wall for u in self.units.values()
                    if u.on and u.on_since_wall is not None]
        return {
            'sending': any(u.on for u in self.units.values()),
            'on_since': min(on_walls) if on_walls else None,
            'last_on': _latest(u.last_on_wall for u in self.units.values()),
            'last_off': _latest(u.last_off_wall for u in self.units.values()),
            'repeat_sec': self.repeat_sec,
            'last_latency_ms': self.last_latency_ms,
            'log': list(reversed(self.log)),
            'confirmation': overall_confirmation(p['confirmation'] for p in per_robot.values()),
            'per_robot': per_robot,
            'sending_robots': self.sending_robots(),
        }
