"""
관제 화면 상태 (ROS·웹 의존 없음).

InputMonitor   입력별 마지막 수신 시각과 단절 판정 (변경사항.md 4장)
RequestTracker 운영자 요청의 3단계: 요청 → C 처리 → A 확인 (변경사항.md 3장,
               C 상세설계서 7장). A 확인 없이 완료로 표시하지 않는다.
parse_robots   로봇 목록 파라미터 판정 (UI 설계 §8 M8)
build_attention 확인 필요 목록 (UI 설계 §9). 상태 ID만으로 만들고 화면 문구로 분기하지 않는다.
build_state    /api/state 응답 형태 {"shared", "robots", "requests", "attention", ...}

시각 인자는 두 가지다.
  now   단조 시계 초(time.monotonic). 경과·만료 계산에만 쓴다.
  wall  벽시계 초(time.time). 화면에 "언제"를 보여 줄 때만 쓴다.
단절 기한과 응답 기한은 팀 합의 전 잠정값이며 config/console.yaml에서 바꾼다.
"""
from dataclasses import asdict, dataclass, field
import itertools
import math
import re
from typing import Any, Optional

LINK_NEVER = 'never'    # 아직 한 번도 받지 못함
LINK_OK = 'ok'
LINK_STALE = 'stale'    # 마지막 수신 후 기한 초과 = 단절

LINK_LABELS = {LINK_NEVER: '수신 전', LINK_OK: '정상', LINK_STALE: '단절'}


@dataclass
class _Input:
    label: str
    timeout: float
    last_now: Optional[float] = None
    last_wall: Optional[float] = None
    value: Any = None


class InputMonitor:
    """입력마다 마지막 수신 시각을 기억하고 단절을 판정한다."""

    def __init__(self, inputs):
        """입력 목록 inputs = {이름: (화면 표시 이름, 단절 기한 초)}."""
        self._inputs = {name: _Input(label, float(timeout))
                        for name, (label, timeout) in inputs.items()}

    def received(self, name, now, wall, value=None):
        item = self._inputs[name]
        item.last_now, item.last_wall, item.value = now, wall, value

    def status(self, name, now):
        item = self._inputs[name]
        if item.last_now is None:
            return LINK_NEVER
        return LINK_OK if now - item.last_now <= item.timeout else LINK_STALE

    def view(self, now):
        """화면용 사전. 단절이어도 마지막 값은 남기되 status로 구분한다."""
        out = {}
        for name, item in self._inputs.items():
            status = self.status(name, now)
            out[name] = {
                'label': item.label,
                'status': status,
                'status_label': LINK_LABELS[status],
                'last_received': item.last_wall,
                'age_s': None if item.last_now is None else round(now - item.last_now, 2),
                'timeout_s': item.timeout,
                'value': item.value,
            }
        return out


# 요청 단계. 종료 단계는 C 거부, A 확인, A 실패 세 가지다.
STAGE_REQUESTED = 'requested'      # D가 C에 보냄, C 응답 대기
STAGE_C_ACCEPTED = 'c_accepted'    # C 수락, A 결과 대기
STAGE_C_REJECTED = 'c_rejected'    # C 거부 (종료)
STAGE_A_CONFIRMED = 'a_confirmed'  # A가 실행 결과를 보고 (종료)
STAGE_A_FAILED = 'a_failed'        # A가 실패를 보고 (종료)
STAGE_NO_C_REPLY = 'no_c_reply'    # C 응답 기한 초과 = 확인 안 됨
STAGE_NO_A_REPLY = 'no_a_reply'    # A 응답 기한 초과 = 확인 안 됨

FINAL_STAGES = {STAGE_C_REJECTED, STAGE_A_CONFIRMED, STAGE_A_FAILED}

# 요청 종류. 이름은 C 창구가 정해지면 그쪽에 맞춘다.
KIND_LABELS = {
    'approve': '출동 승인',
    'cancel': '취소',
    'auto_on': '자동 모드 켜기',
    'auto_off': '자동 모드 끄기',
    'pickup': '수령 확인',
}


def stage_label(kind, stage, reason=''):
    """화면 문구. 프로그램 분기에는 stage 값만 쓰고 이 문구는 쓰지 않는다."""
    name = KIND_LABELS.get(kind, kind)
    return {
        STAGE_REQUESTED: f'{name} 요청함',
        STAGE_C_ACCEPTED: f'{name} 처리 중',
        STAGE_C_REJECTED: f'거부: {reason}' if reason else '거부',
        STAGE_A_CONFIRMED: f'{name} 완료 (A 확인)',
        STAGE_A_FAILED: f'{name} 실패: {reason}' if reason else f'{name} 실패',
        STAGE_NO_C_REPLY: '확인 안 됨 (C 무응답)',
        STAGE_NO_A_REPLY: '확인 안 됨 (A 무응답)',
    }[stage]


@dataclass
class Request:
    request_id: str
    kind: str
    mission_id: str
    operator: str
    robot_id: Optional[str] = None   # 대상 로봇. 전체 요청(자동 켜기·끄기)은 None
    stage: str = STAGE_REQUESTED
    sent_now: float = 0.0
    sent_wall: float = 0.0
    c_wall: Optional[float] = None
    c_accepted: Optional[bool] = None
    c_reason: str = ''
    a_wall: Optional[float] = None
    a_ok: Optional[bool] = None
    a_detail: str = ''
    late: list = field(default_factory=list)   # 기한 뒤 늦게 온 응답 기록

    def view(self):
        out = asdict(self)
        out.pop('sent_now')
        out['kind_label'] = KIND_LABELS.get(self.kind, self.kind)
        reason = self.c_reason if self.stage == STAGE_C_REJECTED else self.a_detail
        out['stage_label'] = stage_label(self.kind, self.stage, reason)
        out['final'] = self.stage in FINAL_STAGES
        return out


class RequestTracker:
    """요청을 만들고 C·A 응답으로 단계를 옮긴다. 응답 기한 초과는 '확인 안 됨'."""

    def __init__(self, c_reply_timeout, a_reply_timeout, keep=50, id_prefix='D'):
        self.c_reply_timeout = float(c_reply_timeout)
        self.a_reply_timeout = float(a_reply_timeout)
        self.keep = keep
        self._prefix = id_prefix
        self._seq = itertools.count(1)
        self._requests = {}   # request_id → Request (삽입 순서 유지)
        self._c_now = {}      # C 수락 시각(단조), A 기한 계산용

    def new(self, kind, mission_id, operator, now, wall, robot_id=None):
        if kind not in KIND_LABELS:
            raise ValueError(f'알 수 없는 요청 종류: {kind}')
        rid = f'{self._prefix}-{int(wall)}-{next(self._seq)}'
        req = Request(rid, kind, mission_id or '', operator or '', robot_id,
                      sent_now=now, sent_wall=wall)
        self._requests[rid] = req
        while len(self._requests) > self.keep:
            old = next(iter(self._requests))
            self._requests.pop(old)
            self._c_now.pop(old, None)
        return req

    def get(self, request_id):
        return self._requests.get(request_id)

    def on_c_result(self, request_id, accepted, reason, now, wall):
        """C 처리 결과. 이미 C 결과가 있는 요청의 중복 응답은 무시한다."""
        req = self._requests.get(request_id)
        if req is None or req.c_accepted is not None:
            return False
        if req.stage == STAGE_NO_C_REPLY:
            req.late.append('c')
        req.c_wall, req.c_accepted, req.c_reason = wall, bool(accepted), reason or ''
        if accepted:
            req.stage = STAGE_C_ACCEPTED
            self._c_now[request_id] = now
        else:
            req.stage = STAGE_C_REJECTED
        return True

    def on_a_result(self, request_id, ok, detail, now, wall):
        """실행 결과(A)를 반영한다. C가 수락한 요청에만 반영한다."""
        req = self._requests.get(request_id)
        if req is None or req.c_accepted is not True or req.a_ok is not None:
            return False
        if req.stage == STAGE_NO_A_REPLY:
            req.late.append('a')
        req.a_wall, req.a_ok, req.a_detail = wall, bool(ok), detail or ''
        req.stage = STAGE_A_CONFIRMED if ok else STAGE_A_FAILED
        return True

    def tick(self, now):
        """응답 기한을 넘긴 요청을 '확인 안 됨'으로 바꾼다."""
        for rid, req in self._requests.items():
            if req.stage == STAGE_REQUESTED and now - req.sent_now > self.c_reply_timeout:
                req.stage = STAGE_NO_C_REPLY
            elif (req.stage == STAGE_C_ACCEPTED
                  and now - self._c_now[rid] > self.a_reply_timeout):
                req.stage = STAGE_NO_A_REPLY

    def view(self):
        """최신 요청이 앞에 오는 화면용 목록."""
        return [req.view() for req in reversed(self._requests.values())]


# ---------------------------------------------------------------------------
# 로봇 목록과 입력 구분 (UI 설계 §8 M1·M2·M8)

# 자동 출동 켜기·끄기는 전체 대상이다 (U8 미정, brief 04 충돌·모호점). robot_id를 받지 않는다.
FLEET_KINDS = frozenset({'auto_on', 'auto_off'})

# 로봇마다 따로 판정하는 입력: 이름 → 화면 표시 이름
ROBOT_INPUTS = {
    'odom': '위치',
    'robot_status': '상태',
    'camera': '카메라',
    'battery': '배터리',
    'stop_reason': '정지 사유',
}
# 로봇 카드의 입력 점 4개 (F10). 정지 사유는 카드 본문에 글자로 보인다.
CARD_INPUTS = ('odom', 'robot_status', 'camera', 'battery')

# 모든 로봇이 함께 쓰는 입력
SHARED_INPUTS = {
    'mission': 'C 임무',
    'observations': 'B 관측',
    'map': '지도',
    'cctv': 'CCTV',
    'errors': '오류',
}

_ROBOT_ID = re.compile(r'[a-z][a-z0-9_]*')
_PREFIX = re.compile(r'(/[A-Za-z][A-Za-z0-9_]*)+')


@dataclass(frozen=True)
class Robot:
    """설정으로 받은 로봇 하나."""

    robot_id: str
    name: str
    prefix: str   # 토픽 접두어. 빈 값이면 접두어 없는 지금 토픽을 쓴다

    def topic(self, name):
        """접두어를 붙인 토픽 이름을 돌려준다 (name은 '/odom'처럼 /로 시작)."""
        return self.prefix + name


def parse_robots(ids, names, prefixes):
    """
    로봇 목록 파라미터 세 개를 Robot 목록으로 바꾼다. 잘못되면 ValueError.

    TODO(미확정: UI 설계 §8.6 U7 로봇 namespace) 접두어 규칙은 팀 결정 전이다.
    지금은 빈 값(접두어 없음) 또는 '/r2'처럼 /로 시작하는 이름만 받는다.
    """
    ids, names, prefixes = list(ids), list(names), list(prefixes)
    if not ids:
        raise ValueError('robots가 비어 있습니다')
    if not (len(ids) == len(names) == len(prefixes)):
        raise ValueError(f'robots({len(ids)}), robot_names({len(names)}), '
                         f'robot_prefixes({len(prefixes)}) 길이가 다릅니다')
    if len(set(ids)) != len(ids):
        raise ValueError(f'robots에 같은 ID가 있습니다: {ids}')
    if prefixes.count('') > 1:
        raise ValueError('접두어가 빈 로봇은 하나만 둘 수 있습니다 (같은 토픽을 함께 쓰게 됨)')
    if len(set(prefixes)) != len(prefixes):
        raise ValueError(f'robot_prefixes에 같은 값이 있습니다: {prefixes}')
    out = []
    for rid, name, prefix in zip(ids, names, prefixes):
        if not isinstance(rid, str) or not _ROBOT_ID.fullmatch(rid):
            raise ValueError(f'로봇 ID는 영소문자로 시작하는 [a-z0-9_]이어야 합니다: {rid!r}')
        if not isinstance(name, str) or not name.strip():
            raise ValueError(f'로봇 {rid}의 표시 이름이 비어 있습니다')
        if prefix != '' and not (isinstance(prefix, str) and _PREFIX.fullmatch(prefix)):
            raise ValueError(f'로봇 {rid}의 접두어는 빈 값이거나 /이름 형식이어야 합니다: {prefix!r}')
        out.append(Robot(rid, name.strip(), prefix))
    return out


def check_request_target(kind, robot_id, robot_ids):
    """
    요청 대상 로봇을 판정해 저장할 robot_id를 돌려준다. 잘못되면 ValueError (F4).

    전체 요청(FLEET_KINDS)은 robot_id가 없어야 한다. 그 밖의 요청은 robots 목록 안의 ID가 있어야 한다.
    """
    if kind in FLEET_KINDS:
        if robot_id not in (None, ''):
            raise ValueError(f'{kind}는 전체 대상 요청이라 robot_id를 받지 않습니다: {robot_id!r}')
        return None
    if robot_id in (None, ''):
        raise ValueError(f'{kind} 요청에는 robot_id가 필요합니다')
    if not isinstance(robot_id, str) or robot_id not in robot_ids:
        raise ValueError(f'알 수 없는 robot_id: {robot_id!r} (목록: {list(robot_ids)})')
    return robot_id


def odom_value(position, orientation, linear, angular, frame_id, stamp):
    """위치 입력(odom) 한 건을 화면 값으로 바꾼다. 속도는 twist 값을 그대로 쓴다 (F6)."""
    q = orientation
    yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
    return {
        'x': round(position.x, 3), 'y': round(position.y, 3), 'yaw': round(yaw, 3),
        'v': round(linear.x, 3), 'w': round(angular.z, 3),
        'frame_id': frame_id, 'stamp': stamp,
    }


# ---------------------------------------------------------------------------
# 확인 필요 목록 (UI 설계 §9, F7)

ATT_HOLD = 'mission_hold'                 # C가 운영자 승인을 기다림 (mission_link 제공)
ATT_UNCONFIRMED = 'request_unconfirmed'   # C 또는 A 무응답
ATT_WAITING_A = 'request_waiting_a'       # C 수락, A 확인 대기
ATT_INPUT_STALE = 'input_stale'           # 단절된 입력 (로봇별 또는 공통)

# 급한 순서. 같은 종류 안에서는 오래된 것이 먼저다.
ATT_ORDER = (ATT_HOLD, ATT_UNCONFIRMED, ATT_WAITING_A, ATT_INPUT_STALE)


def _stale_item(robot_id, inputs_view):
    stale = [name for name, v in inputs_view.items() if v['status'] == LINK_STALE]
    if not stale:
        return None
    times = [inputs_view[n]['last_received'] for n in stale]
    return {
        'kind': ATT_INPUT_STALE, 'robot_id': robot_id, 'since': min(times),
        'request_id': None, 'inputs': stale,
    }


def build_attention(requests, shared_inputs, robot_inputs, holds):
    """
    확인 필요 항목 목록을 만든다. 원인이 풀리면 다음 호출에서 빠진다.

    requests       RequestTracker.view() 결과
    shared_inputs  공통 InputMonitor.view(now)
    robot_inputs   {robot_id: 그 로봇 InputMonitor.view(now)}
    holds          mission_link.holds() 결과 (승인 대기 항목, C 제공 값 그대로)
    항목: kind, robot_id(없으면 None), since(근거 벽시계 시각), request_id(없으면 None)와 근거 값
    """
    items = []
    for h in holds:
        items.append(dict(h, kind=ATT_HOLD, robot_id=h.get('robot_id'),
                          since=h.get('since'), request_id=h.get('request_id')))
    for r in requests:
        if r['stage'] in (STAGE_NO_C_REPLY, STAGE_NO_A_REPLY):
            since = r['sent_wall'] if r['stage'] == STAGE_NO_C_REPLY else r['c_wall']
            items.append({'kind': ATT_UNCONFIRMED, 'robot_id': r['robot_id'], 'since': since,
                          'request_id': r['request_id'], 'stage': r['stage']})
        elif r['stage'] == STAGE_C_ACCEPTED:
            items.append({'kind': ATT_WAITING_A, 'robot_id': r['robot_id'], 'since': r['c_wall'],
                          'request_id': r['request_id'], 'stage': r['stage']})
    for rid, view in robot_inputs.items():
        item = _stale_item(rid, view)
        if item:
            items.append(item)
    item = _stale_item(None, shared_inputs)
    if item:
        items.append(item)
    rank = {k: i for i, k in enumerate(ATT_ORDER)}
    items.sort(key=lambda it: (rank[it['kind']], it['since'] is None, it['since'] or 0.0))
    return items


def build_state(robots, shared_monitor, robot_monitors, tracker, holds, now, wall, **extra):
    """
    /api/state 응답을 만든다. 로봇이 1대여도 같은 형태다 (F3).

    robots          Robot 목록 (설정 순서 유지)
    shared_monitor  공통 입력 InputMonitor
    robot_monitors  {robot_id: InputMonitor}
    extra           그대로 덧붙일 값 (request_kinds, operator_default 등)
    """
    tracker.tick(now)
    shared = shared_monitor.view(now)
    per_robot = {r.robot_id: robot_monitors[r.robot_id].view(now) for r in robots}
    requests = tracker.view()
    state = {
        'server_time': wall,
        'shared': shared,
        'robots': {r.robot_id: {'robot_id': r.robot_id, 'name': r.name, 'prefix': r.prefix,
                                'inputs': per_robot[r.robot_id]} for r in robots},
        'robot_order': [r.robot_id for r in robots],
        'requests': requests,
        'attention': build_attention(requests, shared, per_robot, holds),
        'reply_timeouts': {'c': tracker.c_reply_timeout, 'a': tracker.a_reply_timeout},
    }
    state.update(extra)
    return state
