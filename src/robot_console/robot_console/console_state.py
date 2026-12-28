"""
관제 화면 상태 (ROS·웹 의존 없음).

InputMonitor   입력별 마지막 수신 시각과 단절 판정 (변경사항.md 4장)
RequestTracker 운영자 요청의 3단계: 요청 → C 처리 → A 확인 (변경사항.md 3장,
               C 상세설계서 7장). A 확인 없이 완료로 표시하지 않는다.
parse_robots   로봇 목록 파라미터 판정 (UI 설계 §8 M8), check_string_list는 그 앞의 형 검사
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
    lost: bool = False   # 연결이 끊겨 기한과 관계없이 단절 (다음 수신까지)


class InputMonitor:
    """입력마다 마지막 수신 시각을 기억하고 단절을 판정한다."""

    def __init__(self, inputs):
        """입력 목록 inputs = {이름: (화면 표시 이름, 단절 기한 초)}."""
        self._inputs = {name: _Input(label, float(timeout))
                        for name, (label, timeout) in inputs.items()}

    def received(self, name, now, wall, value=None):
        item = self._inputs[name]
        item.last_now, item.last_wall, item.value = now, wall, value
        item.lost = False

    def lost(self, name):
        """
        입력의 연결이 끊겼음을 기록한다. 다음 수신 전까지 기한과 관계없이 단절이다.

        한 번도 받지 못한 입력은 「수신 전」 그대로 둔다 (값을 지어내지 않음, 작업 09 R6).
        """
        self._inputs[name].lost = True

    def status(self, name, now):
        item = self._inputs[name]
        if item.last_now is None:
            return LINK_NEVER
        if item.lost:
            return LINK_STALE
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


# 요청 단계.
STAGE_REQUESTED = 'requested'      # D가 C에 보냄, C 응답 대기
STAGE_C_ACCEPTED = 'c_accepted'    # C 수락, A 결과 대기
STAGE_C_REJECTED = 'c_rejected'    # C 거부 (종료)
STAGE_C_DONE = 'c_done'            # C 수락으로 끝남, A 단계 없는 요청 (종료, 작업 09 R10)
STAGE_A_CONFIRMED = 'a_confirmed'  # A가 실행 결과를 보고 (종료)
STAGE_A_FAILED = 'a_failed'        # A가 실패를 보고 (종료)
STAGE_A_ENDED_EARLY = 'a_ended_early'  # 취소: A 수락 전에 목표가 끝남, 실패 아님 (종료, C 14절 10)
STAGE_NO_C_REPLY = 'no_c_reply'    # C 응답 기한 초과 = 확인 안 됨
STAGE_NO_A_REPLY = 'no_a_reply'    # A 응답 기한 초과 또는 C가 no_a_result를 알림 = 확인 안 됨
STAGE_NOT_SENT = 'not_sent'        # C 연결이 없어 보내지 않음 (종료, R11 ③)
STAGE_C_RESTARTED = 'c_restarted'  # 보낸 뒤 C가 재시작해 결과 모름 (종료, R11 ②)

FINAL_STAGES = {STAGE_C_REJECTED, STAGE_C_DONE, STAGE_A_CONFIRMED, STAGE_A_FAILED,
                STAGE_A_ENDED_EARLY, STAGE_NOT_SENT, STAGE_C_RESTARTED}
# 다시 접속한 뒤 같은 request_id로 한 번 다시 보낼 수 있는 단계 (R11 ①)
RESEND_STAGES = (STAGE_REQUESTED, STAGE_C_ACCEPTED)

# 요청 종류. 이름은 C 창구가 정해지면 그쪽에 맞춘다.
KIND_LABELS = {
    'approve': '출동 승인',
    'cancel': '취소',
    'auto_on': '자동 모드 켜기',
    'auto_off': '자동 모드 끄기',
    'pickup': '수령 확인',
    # D-10 복구 요청 (C d_link.py KINDS, 작업 10 R1). 로봇별 요청이고 mission_id를 싣는다.
    'return_unreceived': '미수령 복귀',
    'resume': '재개',
    'recover': '복구 잠금 해제',
    'close_on_site': '현장 종료',
}

# 버튼 옆 안내: C가 받는 조건 (작업 10 R5). D는 이 조건으로 버튼을 막지 않고 C 거부로 판단을 받는다.
KIND_HINTS = {
    'return_unreceived': '운영자 대기(OPERATOR_WAIT)에서만',
    'resume': '운영자 대기(OPERATOR_WAIT)에서만',
    'recover': '복구 잠금(recovering) 중, 정지 근거 필요',
    'close_on_site': '현장에서 로봇 정지를 눈으로 확인한 뒤',
}


# C 수락으로 끝나고 a_result가 오지 않는 종류 (C 14절 1, 13절 #25). 표는 여기 한 곳에만 둔다.
# c_reply에 a_expected 같은 필드가 오면 그것을 따른다 (D 답 3절 1, 작업 09 R10).
# recover·close_on_site는 C 안에서 잠금을 풀거나 임무를 닫고 끝난다 (C d_link.py A_GOAL_KINDS 밖, 작업 10 R2).
# C가 비상 정지(estop=active) 중에 거부하는 요청 종류 (C mission_bridge.py, 협업요청 35번). 버튼은 막지 않고
# 안내만 붙인다: 판정은 C가 한다 (작업 14 R4).
ESTOP_REFUSED_KINDS = ('approve', 'auto_on', 'return_unreceived', 'resume')

NO_A_KINDS = frozenset({'pickup', 'auto_on', 'auto_off', 'recover', 'close_on_site'})

# C 사유 코드의 한국어 문구. 12-21에는 이 7개만 붙이고 나머지는 코드 그대로 보인다 (D 답 2절 7번).
# TODO(미확정: C-D1.6 8절 사유 코드는 C 임의, 고정 계약 아님) mission_mismatch·not_implemented·
# already_on 문구는 D 답에 문장이 없어 builder가 쓴 것이다.
REASON_LABELS = {
    'old_observation': '정지 뒤 새 관측 대기 — 잠시 뒤 다시 누르세요',
    'robot_moving': '로봇이 움직이는 중 — 멈춘 뒤 다시 요청',
    'hold_mismatch': '승인 대기 항목이 바뀜 — 목록을 다시 보고 새로 요청',
    'mission_mismatch': '임무 ID가 임무 서버의 지금 임무와 다름',
    'not_implemented': '임무 서버에 아직 없는 요청',
    'shutting_down': '임무 서버 종료 중',
    'already_on': '자동 모드가 이미 켜져 있음',
    # 작업 10 R7: D-10 복구 요청 거부 사유 (C mission_bridge.py·fixed_mission.py 코드). builder 문구.
    'clock_unset': '임무 서버 시계가 아직 맞춰지지 않음',
    'no_open_mission': '열린 임무 없음',
    'not_locked': '복구 잠금 상태가 아님',
    'result_pending': '로봇 결과를 아직 기다리는 중',
    'stop_evidence': '정지 근거 없음 — 현장 확인 또는 임무 서버 정지 기록 필요',
    'robot_not_ready': '로봇 준비 안 됨',
    'refused_by_controller': '임무 서버 임무 규칙이 거부',
    'storage_failure': '임무 서버 임무 기록 저장 실패',
    # C 모의 통합에서 확인한 fixed_mission.py 거부 코드(재개·미수령 복귀·현장 종료). builder 문구.
    'not_waiting': '운영자 대기(OPERATOR_WAIT) 상태가 아님',
    'operator_required': '운영자 이름 필요',
    'duplicate_request': '이미 처리한 요청 ID',
    'clock_reversed': '임무 서버 시계가 거꾸로 감',
    'cancel_required': '먼저 취소 요청이 필요함',
    'response_timeout_unset': '임무 서버 응답 기한 미설정 — 현장 종료 근거 부족',
    'evidence_required': '현장 확인 근거(운영자·확인 내용) 필요',
    # 작업 14 R1: C PR #68(협업요청 35·36번)의 비상 정지 사유. builder 문구.
    # TODO(미확정: C 코드 주석 「[C proposal], not agreed with A or D」) 이름·뜻은 C 임의, A·D 미합의다.
    'estop': '비상 정지로 멈춤·취소',
    'estop_return': '비상 정지로 복귀가 멈춤 — 해제 뒤 재개 요청',
    'estop_active': '비상 정지가 켜져 있음 — 해제 뒤 다시 요청',
    'estop_unknown': '임무 서버가 로봇의 비상 정지 상태를 모름 — 로봇 상태 확인',
    # 작업 11 R4: C가 요청을 처리하던 중 멈춰 실행 여부를 모름 (C 13절 #28). builder 문구.
    'outcome_unknown': '처리 중 임무 서버가 멈춰 실행 여부를 모름 — 임무 상태를 보고 새로 요청',
    # 작업 21 V7: 임무 서버 요청(협업회신 3.5 부탁 1, C 제안 문구). 관제 연결이 10 s 넘게 끊겨 자동 모드가 꺼진 사유이고,
    # 그 뒤 자동 모드 켜기 요청의 거부 사유로도 나온다.
    'd_disconnected': '관제 연결이 10초 넘게 끊겨 자동 모드가 꺼짐',
}


# 작업 22: 인터페이스 문서 8.7절 사유 코드와 임무 서버 코드(dispatch.py·fixed_mission.py·follow.py·
# mission_bridge.py·d_link.py)가 실제로 내는 사유 중 위 표에 없던 것. 위 표의 문구는 바꾸지 않고(기존 시험이 고정)
# 이 표를 더한다. 문구 뜻은 임무 서버 코드의 조건에서 가져왔다. 모르는 코드는 화면에 그대로 보인다.
# TODO(미확정: 사유 코드 이름·뜻은 임무 서버 임의, 고정 계약 아님) 뜻이 분명하지 않은 것은 주석에 적었다.
EXTRA_REASON_LABELS = {
    # 대상·관측
    'target': '출동 대상이 정해지지 않음 (대상 관측이 없거나 한 명으로 정해지지 않음)',
    'confirmed_state': '안전모 미착용이 아직 확정되지 않음',
    'no_frame': '인식 결과 프레임이 없음',
    'no_valid_candidate': '쓸 수 있는 대상 관측이 없음',
    'ambiguous_target': '미착용으로 확정된 대상이 둘 이상 — 한 명으로 정해지지 않음',
    'old_frame': '인식 결과 프레임이 오래됨',
    'conflicting_frame': '같은 촬영 시각에 내용이 다른 프레임이 옴 — 인식 결과 확인',
    'duplicate_observation': '같은 관측으로 이미 임무를 열었음',
    'confirmation': '자동 출동에 필요한 대상 확정(연속 관측)이 없음',
    # 인식 입력
    'source': '인식 입력원이 정상이 아니거나 대상 카메라와 다름',
    'source_lost': '인식 입력이 끊김',
    'source_changed': '인식 입력원이 자동 모드를 켠 때와 달라짐',
    # 로봇 상태
    'no_heartbeat': '로봇 상태(생존 신호)를 받지 못함',
    'robot_ready': '로봇이 자동 임무를 받을 준비가 안 됨',
    'robot_session': '로봇 세션이 임무의 세션과 다름',
    'robot_state_stale': '로봇 상태가 오래됨',
    'robot_state_lost': '로봇 상태가 끊김',
    # TODO(미확정: 임무 서버 코드 주석에 뜻 설명 없음) 세션이 바뀐 원인(로봇 재시작 등)은 모른다.
    'robot_session_changed': '로봇 세션이 바뀜 (로봇이 다시 시작됐을 수 있음)',
    # 적재·센서·배터리
    # TODO(미확정: 적재 확인 방법은 임무 서버 입력 loaded 값뿐) 무엇을 적재로 보는지는 모른다.
    'load': '적재가 확인되지 않음',
    'sensors': '로봇 센서가 정상이 아님',
    'battery_unknown': '배터리 값을 모름',
    'battery_low': '배터리가 하한보다 낮음',
    'battery_floor_unset': '배터리 하한이 설정되지 않음',
    # 전달점·지도·설정
    'handover_point': '전달점이 정해지지 않음',
    'handover_point_changed': '출동 뒤 전달점이 바뀜',
    'map_version': '지도 버전을 모름',
    'map_version_changed': '출동 뒤 지도 버전이 바뀜',
    'map_changed': '자동 모드를 켠 뒤 지도 버전이 바뀜',
    'config_version': '설정 버전을 모름',
    'config_changed': '자동 모드를 켠 뒤 설정 버전이 바뀜',
    'delivery_mode': '전달 방식이 맞지 않음',
    'stop_timeout_unset': '정지 확인 기한이 설정되지 않음',
    'frame_timeout_unset': '프레임 무수신 기한이 설정되지 않음',
    # 추종·위험구역
    'follow_unset': '추종 설정이 없음',
    'robot_position': '로봇 위치를 모름',
    'no_direction': '로봇과 대상이 겹쳐 접근 방향을 정할 수 없음',
    'in_hazard_zone': '추종 목표가 위험구역 안',
    'outside_drivable': '추종 목표가 주행 가능 영역 밖',
    'invalid_area': '위험구역·주행 영역 설정이 올바르지 않음',
    # 자동 모드·재출동
    'auto_off': '자동 모드가 꺼져 있음',
    'default_off': '자동 모드를 켠 적 없음 (기본 꺼짐)',
    'operator_off': '운영자가 자동 모드를 끔',
    'restart': '임무 서버가 다시 시작됨 (열린 임무는 복구 잠금, 자동 모드는 꺼짐)',
    'redispatch_limit_unset': '재출동 제한 시간이 설정되지 않음',
    'redispatch_time_unknown': '재출동 경과 시간을 알 수 없음 (시계가 되돌아감)',
    'redispatch_wait': '같은 대상의 재출동 대기 중',
    'redispatch_old_observation': '임무가 끝난 뒤의 새 관측이 아직 없음',
    'cooldown_wait': '직전 임무 뒤 자동 출동 대기 중 (모든 대상 공통)',
    'cooldown_unset': '자동 출동 대기 시간이 설정되지 않음',
    'recovery_lock': '복구 잠금 중 — 현장 확인 뒤 복구 요청',
    # 이동 중단
    'target_changed': '대상이 바뀌어 이동 중단',
    'target_lost': '대상을 놓쳐 이동 중단',
    'target_expired': '대상 관측이 오래되어 이동 중단',
    'input_lost': '인식 입력이 끊겨 이동 중단',
    'input_invalid': '인식 입력이 올바르지 않아 이동 중단',
    'position_invalid': '대상 위치가 올바르지 않음 (좌표 프레임 불일치)',
    'goal_rejected': '로봇이 이동 목표를 거부함',
    # TODO(미확정: goal_<결과> 이름) aborted는 로봇이 이동을 도중에 포기한 결과, canceled는 취소로 끝난 결과.
    'goal_aborted': '로봇이 이동을 도중에 포기함',
    'goal_canceled': '이동 목표가 취소로 끝남',
    'return_failed': '복귀 이동 실패 — 복구 잠금',
    'receipt_timeout': '수령 대기 시간 초과',
    'operator_cancel': '운영자 취소',
    # 잠금·기록·수령
    'active_mission': '이미 진행 중인 임무가 있음',
    'not_receipt': '수령 대기 단계가 아님',
    # 임무 서버 코드에만 있는 사유
    'abort_retry_used': '이동이 중단된 뒤 재개는 한 번만 허용 — 이미 사용함',
    # TODO(미확정: 임무 서버가 임무 ID를 못 만드는 경우의 뜻) 자동 출동에서 임무 ID가 비어 있을 때만 나온다.
    'mission_id': '임무 ID가 없음',
    # TODO(미확정: 입력 상태가 없는 경우) 출동 조건을 확인할 입력을 받지 못했을 때 나온다.
    'inputs': '출동 조건을 확인할 입력을 받지 못함',
}


def all_reason_labels():
    """화면에 줄 사유 문구표 전체 (기존 표 + 작업 22 보강 표)."""
    return {**EXTRA_REASON_LABELS, **REASON_LABELS}


def reason_label(code):
    """
    사유 코드 하나를 화면 문구로. 모르는 코드는 그대로 둔다.

    C는 'not_locked phase=OPERATOR_WAIT'처럼 뒤에 값을 붙일 수 있다. 통째로 표에 없으면 앞 단어로
    찾고, 붙은 값을 버리지 않게 원문을 괄호로 함께 보인다 (작업 10 R7).
    """
    labels = all_reason_labels()
    if code in labels:
        return labels[code]
    head, _, _ = code.partition(' ')
    if head != code and head in labels:
        return f'{labels[head]} ({code})'
    return code


def reasons_text(reasons, fallback=''):
    """사유 코드 목록을 화면 문구로. 모르는 코드는 그대로 둔다."""
    if not reasons:
        return fallback
    return ', '.join(reason_label(r) for r in reasons)


def stage_label(kind, stage, reason='', a_cause=''):
    """화면 문구. 프로그램 분기에는 stage 값만 쓰고 이 문구는 쓰지 않는다."""
    name = KIND_LABELS.get(kind, kind)
    if stage == STAGE_A_CONFIRMED and kind == 'cancel':
        # 목표가 취소로 끝났다는 뜻이고 정지 확인이 아니다 (사용자 결정 12-20, R12).
        return '취소 — 로봇 취소 완료 (정지 확인 아님)'
    if stage == STAGE_NO_A_REPLY and a_cause:
        return f'확인 안 됨 (로봇 결과 없음 · 임무 서버 알림 {a_cause})'
    return {
        STAGE_REQUESTED: f'{name} 요청함',
        STAGE_C_ACCEPTED: f'{name} 처리 중',
        STAGE_C_REJECTED: f'거부: {reason}' if reason else '거부',
        STAGE_C_DONE: f'{name} — 임무 서버 처리 완료 · 로봇 단계 없음',
        STAGE_A_CONFIRMED: f'{name} 완료 (로봇 확인)',
        STAGE_A_FAILED: f'{name} 실패: {reason}' if reason else f'{name} 실패',
        STAGE_A_ENDED_EARLY: f'{name} — 로봇 수락 전에 끝남 (실패 아님)',
        STAGE_NO_C_REPLY: '확인 안 됨 (임무 서버 무응답)',
        STAGE_NO_A_REPLY: '확인 안 됨 (로봇 무응답)',
        STAGE_NOT_SENT: '임무 서버 연결 없음 — 보내지 않음',
        STAGE_C_RESTARTED: '임무 서버 재시작으로 결과 모름 — 화면의 임무 상태를 확인하고 필요하면 새로 요청',
    }[stage]


@dataclass
class Request:
    request_id: str
    kind: str
    mission_id: str
    operator: str
    robot_id: Optional[str] = None   # 대상 로봇. 전체 요청(자동 켜기·끄기)은 None
    hold_id: Optional[str] = None    # approve가 가리키는 승인 대기 항목 (C 14절 5)
    args: dict = field(default_factory=dict)   # C에 함께 보낸 args (재전송도 같은 값, 작업 10 R3)
    stage: str = STAGE_REQUESTED
    sent_now: float = 0.0
    sent_wall: float = 0.0
    c_wall: Optional[float] = None
    c_accepted: Optional[bool] = None
    c_reason: str = ''
    c_reasons: list = field(default_factory=list)   # C 사유 코드 목록 (c_reply.reasons)
    c_detail: str = ''                              # C 응답 문구 원문 (c_reply.detail)
    a_wall: Optional[float] = None
    a_ok: Optional[bool] = None
    a_detail: str = ''
    a_cause: str = ''          # no_a_result일 때 C가 준 cause (mission_closed·timeout)
    resent: bool = False       # 다시 접속한 뒤 한 번 다시 보냈음 (R11 ①)
    late: list = field(default_factory=list)   # 기한 뒤 늦게 온 응답 기록

    def view(self):
        out = asdict(self)
        out.pop('sent_now')
        out['kind_label'] = KIND_LABELS.get(self.kind, self.kind)
        if self.stage == STAGE_C_REJECTED:
            reason = reasons_text(self.c_reasons, self.c_reason)
        else:
            reason = self.a_detail
        out['stage_label'] = stage_label(self.kind, self.stage, reason, self.a_cause)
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

    def new(self, kind, mission_id, operator, now, wall, robot_id=None, hold_id=None,
            args=None):
        if kind not in KIND_LABELS:
            raise ValueError(f'알 수 없는 요청 종류: {kind}')
        rid = f'{self._prefix}-{int(wall)}-{next(self._seq)}'
        req = Request(rid, kind, mission_id or '', operator or '', robot_id, hold_id,
                      args=dict(args or {}), sent_now=now, sent_wall=wall)
        self._requests[rid] = req
        while len(self._requests) > self.keep:
            old = next(iter(self._requests))
            self._requests.pop(old)
            self._c_now.pop(old, None)
        return req

    def get(self, request_id):
        return self._requests.get(request_id)

    def on_c_result(self, request_id, accepted, reason, now, wall,
                    reasons=None, detail='', a_expected=None):
        """
        C 처리 결과. 이미 C 결과가 있는 요청의 중복 응답은 무시한다.

        보내지 않은 요청·C 재시작으로 끝낸 요청에는 반영하지 않는다.
        수락이면 a_expected(C가 준 값, 없으면 None)로, 없으면 NO_A_KINDS 표로
        A 단계가 있는지 정한다. A 단계가 없으면 C 수락에서 끝난다 (R10).
        """
        req = self._requests.get(request_id)
        if (req is None or req.c_accepted is not None
                or req.stage not in (STAGE_REQUESTED, STAGE_NO_C_REPLY)):
            return False
        if req.stage == STAGE_NO_C_REPLY:
            req.late.append('c')
        req.c_wall, req.c_accepted, req.c_reason = wall, bool(accepted), reason or ''
        req.c_reasons = list(reasons) if reasons else (
            [r for r in (reason or '').split(',') if r] if not accepted else [])
        req.c_detail = detail or ''
        if not accepted:
            req.stage = STAGE_C_REJECTED
            return True
        a_step = a_expected if isinstance(a_expected, bool) else req.kind not in NO_A_KINDS
        if a_step:
            req.stage = STAGE_C_ACCEPTED
            self._c_now[request_id] = now
        else:
            req.stage = STAGE_C_DONE
        return True

    def on_a_result(self, request_id, ok, detail, now, wall, cause=''):
        """
        실행 결과(A)를 반영한다. C가 수락하고 A 단계가 있는 요청에만 반영한다.

        detail이 no_a_result면 A 결과가 끝내 오지 않았다는 C의 알림이다. 성공·실패로
        바꾸지 않고 「확인 안 됨」으로 두며 cause를 남긴다 (C 13절 #3).
        cancel의 ok=false·goal_ended_rejected는 A 수락 전에 끝난 것으로 실패가 아니다 (14절 10).
        """
        req = self._requests.get(request_id)
        if (req is None or req.c_accepted is not True or req.a_ok is not None
                or req.stage not in (STAGE_C_ACCEPTED, STAGE_NO_A_REPLY)
                or req.a_cause):
            return False
        if req.stage == STAGE_NO_A_REPLY:
            req.late.append('a')
        req.a_wall, req.a_detail = wall, detail or ''
        if not ok and detail == 'no_a_result':
            req.stage = STAGE_NO_A_REPLY
            req.a_cause = cause or '원인 없음'
            return True
        req.a_ok = bool(ok)
        if ok:
            req.stage = STAGE_A_CONFIRMED
        elif req.kind == 'cancel' and detail == 'goal_ended_rejected':
            req.stage = STAGE_A_ENDED_EARLY
        else:
            req.stage = STAGE_A_FAILED
        return True

    def not_sent(self, request_id):
        """C 연결이 없어 보내지 않은 요청을 끝낸다 (R11 ③)."""
        self._requests[request_id].stage = STAGE_NOT_SENT

    def resend_candidates(self):
        """다시 접속한 뒤 다시 보낼 수 있는 요청: C 답 대기·A 결과 대기이고 아직 다시 보내지 않음."""
        return [r for r in self._requests.values()
                if r.stage in RESEND_STAGES and not r.resent]

    def c_restarted(self, request_id):
        """C가 재시작해 결과를 알 수 없는 요청을 끝낸다 (R11 ②)."""
        self._requests[request_id].stage = STAGE_C_RESTARTED

    def auto_off_since(self, wall):
        """주어진 벽시계 시각 이후에 보냈고 C가 거부하지 않은 auto_off 요청이 있으면 참."""
        return any(r.kind == 'auto_off' and r.sent_wall >= wall
                   and r.stage not in (STAGE_NOT_SENT, STAGE_C_REJECTED)
                   for r in self._requests.values())

    def auto_off_since_now(self, now):
        """auto_off_since와 같되 monotonic 시각으로 견준다 (벽시계가 뒤로 가도 앞뒤가 바뀌지 않는다)."""
        return any(r.kind == 'auto_off' and r.sent_now >= now
                   and r.stage not in (STAGE_NOT_SENT, STAGE_C_REJECTED)
                   for r in self._requests.values())

    def tick(self, now):
        """응답 기한을 넘긴 요청을 '확인 안 됨'으로 바꾼다."""
        for rid, req in self._requests.items():
            if req.stage == STAGE_REQUESTED and now - req.sent_now > self.c_reply_timeout:
                req.stage = STAGE_NO_C_REPLY
            elif (req.stage == STAGE_C_ACCEPTED
                  and now - self._c_now[rid] > self.a_reply_timeout):
                req.stage = STAGE_NO_A_REPLY

    def view(self, now=None):
        """
        최신 요청이 앞에 오는 화면용 목록을 만든다.

        now(단조 시각)를 주면 경과 두 값을 덧붙인다 (작업 32 R4). 화면의 「응답 대기 N초」는 이 값을 쓴다.
        벽시계(sent_wall·c_wall)끼리 뺀 값은 벽시계가 뒤로 가면 줄어들기 때문이다.
          sent_elapsed_s  요청을 보낸 뒤 지난 시간
          c_elapsed_s     임무 서버 수락을 받아 로봇 확인을 기다리기 시작한 뒤 지난 시간.
                          그 단계에 들어간 적 없으면(수락 전, 거부, 로봇 단계 없는 요청) None
        기한 판정(tick)과 같은 시각(sent_now·_c_now)에서 잰다. 판정 자체는 바꾸지 않는다 (R6).
        """
        out = []
        for rid, req in reversed(self._requests.items()):
            item = req.view()
            if now is not None:
                c_now = self._c_now.get(rid)
                item['sent_elapsed_s'] = round(now - req.sent_now, 2)
                item['c_elapsed_s'] = None if c_now is None else round(now - c_now, 2)
            out.append(item)
        return out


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
    'mission': '임무 서버',
    'observations': '인식 결과',
    'map': '지도',
    'cctv': 'CCTV',
    'errors': '오류',
}

# 작업 25: CCTV 인식 결과 입력 (설정 cctv_observations_topic이 있을 때만 받음, 꺼져도 입력 칸은 있다). SHARED_INPUTS는
# 그대로 두고(기존 시험이 키 집합을 고정) 노드가 쓰는 표를 따로 만든다. CCTV 영상 바로 뒤에 둔다.
CCTV_OBSERVATIONS = 'cctv_observations'
SHARED_INPUTS_ALL = {k: v for pair in (
    ((name, label), (CCTV_OBSERVATIONS, 'CCTV 인식 결과')) if name == 'cctv' else ((name, label),)
    for name, label in SHARED_INPUTS.items()) for k, v in pair}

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


# 로봇 목록 파라미터의 올바른 형식 예 (거부 사유에 함께 보인다)
ROBOT_LIST_EXAMPLES = {'robots': '[r1,r2]', 'robot_names': '[R1,R2]',
                       'robot_prefixes': '[/r1,/r2]'}


def check_string_list(name, value):
    """
    로봇 목록 파라미터 하나가 문자열 목록인지 본다. 아니면 어느 값이 틀렸는지와 형식 예를 담아 ValueError.

    목록이 아닌 값(r1)이나 문자열이 아닌 항목([1,2])을 목록·문자열로 바꿔 받아 주지 않는다.
    """
    if isinstance(value, (list, tuple)) and all(isinstance(v, str) for v in value):
        return list(value)
    shown = value if isinstance(value, (str, int, float, bool)) else list(value)
    example = ROBOT_LIST_EXAMPLES.get(name, '[a,b]')
    raise ValueError(f'{name}={shown!r}: 대괄호로 묶은 문자열 목록이어야 합니다 '
                     f'(예: {name}:={example}, 한 대여도 대괄호를 씁니다)')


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
    approve는 대상을 hold_id로 가리키고 C는 robot_id를 쓰지 않으므로 robot_id가 없어도 된다
    (C 14절 5, 작업 09 R8). 주면 목록 안의 ID여야 한다.
    """
    if kind in FLEET_KINDS:
        if robot_id not in (None, ''):
            raise ValueError(f'{kind}는 전체 대상 요청이라 robot_id를 받지 않습니다: {robot_id!r}')
        return None
    if robot_id in (None, '') and kind == 'approve':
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
ATT_RECOVERING = 'mission_recovering'     # C 임무가 복구 잠금 중 (C state.recovering, 작업 10 R6)

# 급한 순서. 같은 종류 안에서는 오래된 것이 먼저다.
ATT_ORDER = (ATT_HOLD, ATT_RECOVERING, ATT_UNCONFIRMED, ATT_WAITING_A, ATT_INPUT_STALE)


def _stale_item(robot_id, inputs_view):
    stale = [name for name, v in inputs_view.items() if v['status'] == LINK_STALE]
    if not stale:
        return None
    times = [inputs_view[n]['last_received'] for n in stale]
    # 경과는 단조 시계로 잰 age_s 가운데 가장 오래된 것 (작업 32 R4). since(벽시계)는 「몇 시」 표시용
    ages = [inputs_view[n].get('age_s') for n in stale]
    ages = [a for a in ages if a is not None]
    return {
        'kind': ATT_INPUT_STALE, 'robot_id': robot_id, 'since': min(times),
        'request_id': None, 'inputs': stale, 'elapsed_s': max(ages) if ages else None,
    }


def _recovering_item(mission):
    """
    C state가 복구 잠금(recovering 참)이면 확인 필요 항목 하나를 만든다. 아니면 None.

    recovering이 없거나 bool 참이 아니면 만들지 않는다(지어내지 않음, R6). 단절이면 마지막 값이라고
    stale로 표시한다. C에는 잠금 시작 시각이 없어 since는 None, 로봇은 assigned_robot(C 값 그대로).
    """
    if not mission or mission.get('status') == LINK_NEVER:
        return None
    value = mission.get('value')
    if not isinstance(value, dict) or value.get('recovering') is not True:
        return None
    robot = value.get('assigned_robot')
    return {'kind': ATT_RECOVERING, 'robot_id': robot if isinstance(robot, str) else None,
            'since': None, 'request_id': None, 'mission_id': value.get('mission_id'),
            'phase': value.get('phase'), 'reason': value.get('reason'),
            'stale': mission.get('status') != LINK_OK, 'elapsed_s': None}


def build_attention(requests, shared_inputs, robot_inputs, holds):
    """
    확인 필요 항목 목록을 만든다. 원인이 풀리면 다음 호출에서 빠진다.

    requests       RequestTracker.view() 결과
    shared_inputs  공통 InputMonitor.view(now)
    robot_inputs   {robot_id: 그 로봇 InputMonitor.view(now)}
    holds          mission_link.holds() 결과 (승인 대기 항목, C 제공 값 그대로). None이면 C 제공 안 됨
    항목: kind, robot_id(없으면 None), since(근거 벽시계 시각), request_id(없으면 None)와 근거 값
    elapsed_s(작업 32 R4): 관제가 직접 찍은 시각에서 단조 시계로 잰 경과. 요청 항목은 requests의
    sent_elapsed_s·c_elapsed_s, 단절 항목은 입력의 age_s에서 가져온다. 임무 서버가 준 시각(승인 대기의
    since)이나 시각이 없는 항목(복구 잠금)은 관제가 단조 값으로 바꿀 수 없어 None이다.
    """
    items = []
    item = _recovering_item(shared_inputs.get('mission'))
    if item:
        items.append(item)
    for h in holds or ():
        items.append(dict(h, kind=ATT_HOLD, robot_id=h.get('robot_id'),
                          since=h.get('since'), request_id=h.get('request_id'), elapsed_s=None))
    for r in requests:
        if r['stage'] in (STAGE_NO_C_REPLY, STAGE_NO_A_REPLY):
            no_c = r['stage'] == STAGE_NO_C_REPLY
            items.append({'kind': ATT_UNCONFIRMED, 'robot_id': r['robot_id'],
                          'since': r['sent_wall'] if no_c else r['c_wall'],
                          'request_id': r['request_id'], 'stage': r['stage'],
                          'elapsed_s': r.get('sent_elapsed_s' if no_c else 'c_elapsed_s')})
        elif r['stage'] == STAGE_C_ACCEPTED:
            items.append({'kind': ATT_WAITING_A, 'robot_id': r['robot_id'], 'since': r['c_wall'],
                          'request_id': r['request_id'], 'stage': r['stage'],
                          'elapsed_s': r.get('c_elapsed_s')})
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
    requests = tracker.view(now)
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


# ---------------------------------------------------------------------------
# 자동 모드가 요청 없이 꺼짐 (C 14절 15, 작업 09 R14)

class AutoOffWatch:
    """
    C state의 auto_mode가 참→거짓으로 바뀌었는데 D가 끄기를 요청하지 않았으면 알림을 남긴다.

    알림은 auto_mode가 다시 참이 될 때 지운다. auto_mode가 참·거짓이 아니면 판단하지 않는다.
    """

    def __init__(self):
        self.on_since = None   # 이번에 켜진 것을 처음 본 시각 (requested_since와 같은 시계)
        self.event = None      # {'wall', 'reasons'} 또는 None

    def observe(self, auto_mode, reasons, wall, requested_since, now=None):
        """
        C 상태 한 건을 반영한다.

        requested_since(시각)는 그 시각 이후 D가 보낸 auto_off 요청이 있으면 참인 함수다.
        now(monotonic)를 주면 앞뒤를 그 시각으로 견주고 requested_since도 monotonic 시각을 받는
        함수여야 한다 (노드는 늘 준다, 작업 28 R3). 안 주면 벽시계로 견준다. wall은 알림에 적는 시각이다.
        """
        if not isinstance(auto_mode, bool):
            return
        if auto_mode:
            if self.on_since is None:
                self.on_since = wall if now is None else now
            self.event = None
            return
        if self.on_since is not None and not requested_since(self.on_since):
            self.event = {'wall': wall,
                          'reasons': list(reasons) if isinstance(reasons, list) else []}
        self.on_since = None


# ---------------------------------------------------------------------------
# 연결부 사건 반영 (노드 tick에서 노드 잠금을 잡은 채로 부른다)

def apply_link_event(event, tracker, link, now, wall, on_state, shared):
    """
    연결부(mission_link) 사건 하나를 요청 기록·입력 상태에 반영하고 남길 로그 목록을 돌려준다.

    on_state(value, now, wall)는 C state 전문을 받았을 때 부른다.
    재전송 규칙 (D 답 1절, 작업 09 R11): 다시 접속해 hello를 받으면
    같은 C(run_id 같음)는 C 답 대기·A 결과 대기 요청을 같은 request_id로 한 번 보내고,
    C 재시작(run_id 다름)은 cancel만 다시 보내고 나머지를 「C 재시작으로 결과 모름」으로 끝낸다.
    """
    logs = []
    kind = event[0]
    if kind in ('c', 'a'):
        _, rid, ok, text = event[:4]
        extra = event[4] if len(event) > 4 else {}
        if kind == 'c':
            tracker.on_c_result(rid, ok, text, now, wall, extra.get('reasons'),
                                extra.get('detail', ''), extra.get('a_expected'))
        else:
            tracker.on_a_result(rid, ok, text, now, wall, extra.get('cause', ''))
    elif kind == 'state':
        on_state(event[1], now, wall)
    elif kind == 'lost':
        # 소켓이 끊기면 기한과 관계없이 바로 단절 (R6)
        shared.lost('mission')
    elif kind == 'hello':
        restarted = event[3]
        for req in tracker.resend_candidates():
            if restarted and req.kind != 'cancel':
                tracker.c_restarted(req.request_id)
                logs.append(('warning', f'요청 {req.request_id} {req.kind}: C 재시작으로 결과 모름'))
                continue
            if link.resend(req):
                req.resent = True
                logs.append(('info', f'요청 {req.request_id} {req.kind} 다시 보냄 (다시 접속)'))
    elif kind == 'log':
        level = event[1] if event[1] in ('info', 'warning', 'error') else 'info'
        logs.append((level, event[2]))
    return logs
