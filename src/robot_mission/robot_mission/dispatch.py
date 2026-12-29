"""출동 조건과 자동 모드 해제 사유를 계산하는 순수 로직 (ROS·DB 의존 없음).

모르는 값(None)은 항상 불충족이다. 배터리 하한과 재출동 제한은 팀 결정 전이라
기본값이 없다(OPEN-08).
"""

from dataclasses import dataclass
import math

from .follow import FollowConfig, plan_goal
from .observation_intake import (
    DEFAULT_MAX_FUTURE_NS, PPE_NOT_WORN, SOURCE_CAMERA_OK, time_to_ns)

FIXED = 'fixed_handoff'
FOLLOW = 'follow_target'


def _number(value):
    return (isinstance(value, (int, float)) and not isinstance(value, bool)
            and math.isfinite(value))


def helmet_confirmed(ob):
    """안전모 미착용을 이번 관측과 B의 연속 확정이 함께 말하는지. 필드가 없으면 False."""
    # Requiring both state and confirmed_state: C provisional, not agreed with B (C-B1 #4).
    helmet = getattr(ob, 'helmet', None)
    return all(type(value) is int and value == PPE_NOT_WORN
               for value in (getattr(helmet, 'state', None),
                             getattr(helmet, 'confirmed_state', None)))


@dataclass(frozen=True)
class Settings:
    min_battery: float | None = None    # Inputs.battery와 같은 단위
    redispatch_ns: int | None = None    # 임무 종료 뒤 같은 대상의 자동 재출동 제한
    # 임무 종료 뒤 모든 대상의 자동 출동 대기. C 임의, 다른 파트 미합의(OPEN-08).
    # 재출동 제한은 track 기준이라, 같은 사람이 새 track_id를 받으면 걸리지 않는다.
    cooldown_ns: int | None = None
    # 응답·정지·프레임 제한은 하나라도 미설정이면 inputs를 쓰는 출동을 보류한다.
    response_timeout_ns: int | None = None  # 이동 수락, 취소한 목표의 최종 결과
    stop_timeout_ns: int | None = None      # 최종 결과 뒤의 정지 근거
    frame_timeout_ns: int | None = None     # 대상 카메라의 새 프레임 무수신
    receipt_timeout_ns: int | None = None   # 수령 대기. 미설정이면 계속 기다린다
    # 수령 대기 중 대상이 TEMPORARILY_LOST일 때 기다리는 시간. 미설정·0이면 바로 운영자 대기.
    # 놓침 유예는 B 동의(12-20)·사용자 승인(12-24). 1 s는 측정 근거 없는 값이다.
    receipt_grace_ns: int | None = None
    follow: FollowConfig | None = None  # 미설정이면 추종 출동 불가
    hazard_zones: list | None = None        # None이면 추종 목표를 모두 거부한다
    drivable_areas: list | None = None      # None이면 주행 가능 검사를 A에 맡긴다

    # Opt-in only. A delayed camera and a missing track have independent policies.
    receipt_stale_grace_ns: int | None = None

    def __post_init__(self):
        delay = self.receipt_stale_grace_ns
        if delay is not None and (type(delay) is not int or not 0 <= delay <= 1_000_000_000):
            raise ValueError('receipt_stale_grace_ns must be 0..1000000000 ns or None')
        for value in (self.min_battery, self.redispatch_ns, self.cooldown_ns,
                      self.response_timeout_ns, self.stop_timeout_ns, self.frame_timeout_ns,
                      self.receipt_timeout_ns, self.receipt_grace_ns):
            if value is not None and (not _number(value) or value < 0):
                raise ValueError('settings must be non-negative numbers or None')


@dataclass(frozen=True)
class Inputs:
    """호출 시점의 외부 상태. 확인하지 못한 항목은 None으로 둔다."""

    confirmed: tuple | None = None       # B가 연속 관측으로 확정한 대상 키
    source: tuple | None = None          # 현재 B 입력원 (camera_id, session_id)
    source_ok: bool | None = None        # 입력원 연결과 B 출력 수신이 정상인지
    handover_point: str | None = None    # 대상에 대응하는 전달점 ID
    map_version: str | None = None
    config_version: str | None = None
    loaded: bool | None = None
    sensors_ok: bool | None = None
    battery: float | None = None
    robot_ready: bool | None = None      # A의 자동 임무 가능·경로 검증 결과
    robot_session: str | None = None
    robot_stamp_ns: int | None = None    # A 상태 생성 시각 (now와 같은 시계)
    robot_xy: tuple | None = None        # 로봇의 map 위치 (추종 목표의 기준)
    # 온보드 판단 (실물 전용, onboard_control). C 임의, 다른 파트 미합의. 빈 문자열이면 막지 않는다.
    onboard_hold: str = ''               # 자동 출동만 막는 사유 (모델이 proceed 가 아님)
    onboard_block: str = ''              # 운영자 승인까지 모든 출동을 막는 사유 (시작 직후 확인 중)
    onboard_return: str = ''             # 모든 출동을 막고 접근을 끝내는 사유 (인터넷·CCTV 상실)


# onboard_return 에 오는 사유 (C 임의, 다른 파트 미합의). 임무가 이 사유로 멈췄으면 연결이 돌아와도 복귀한다.
ONBOARD_LOST = ('internet_lost', 'cctv_lost', 'onboard_stale', 'battery_return_only')

# 자동 모드를 켠 시점과 같아야 하는 항목과, 바뀌었을 때의 해제 사유
BASELINE = {'source': 'source_changed', 'map_version': 'map_changed',
            'config_version': 'config_changed', 'robot_session': 'robot_session_changed'}


def _robot_fresh(inputs, now, freshness_ns):
    stamp = inputs.robot_stamp_ns
    return (type(stamp) is int and stamp >= 0
            and -DEFAULT_MAX_FUTURE_NS <= now - stamp <= freshness_ns)


def lost(inputs, frame, now, freshness_ns):
    """B·A 입력 두절 사유. 프레임이 없는 타이머 호출은 source_ok로 판단한다."""
    out = []
    if inputs.source_ok is not True or (
            frame is not None
            and getattr(frame, 'source_status', None) != SOURCE_CAMERA_OK):
        out.append('source_lost')
    if not _robot_fresh(inputs, now, freshness_ns):
        out.append('robot_state_lost')
    if inputs.onboard_return:   # 자동 모드도 끈다: 연결이 돌아와도 운영자가 다시 켜야 한다
        out.append(inputs.onboard_return)
    return out


def robot_fault(inputs, session, now, freshness_ns):
    """진행 중인 목표를 더 감독할 수 없는 A 쪽 사유. 없으면 ''."""
    if inputs.robot_session is not None and inputs.robot_session != session:
        return 'robot_session_changed'
    return '' if _robot_fresh(inputs, now, freshness_ns) else 'robot_state_lost'


def robot_unmet(inputs, session, now, freshness_ns):
    """복귀 목표에 필요한 A 준비 조건. 대상이나 B 입력은 보지 않는다."""
    checks = [('robot_ready', inputs.robot_ready is True),
              ('robot_session', inputs.robot_session == session),
              ('robot_state_stale', _robot_fresh(inputs, now, freshness_ns))]
    return [reason for reason, ok in checks if not ok]


def changed(inputs, frame, baseline):
    """자동 모드를 켠 뒤 달라진 기준. 모르는 값은 변경이 아니라 출동 보류로 다룬다."""
    out = [reason for name, reason in BASELINE.items()
           if getattr(inputs, name) is not None and getattr(inputs, name) != baseline[name]]
    if (frame is not None and 'source_changed' not in out
            and (getattr(frame, 'camera_id', None),
                 getattr(frame, 'session_id', None)) != baseline['source']):
        out.append('source_changed')
    return out


def plan_follow(ob, inputs, settings):
    """추종 목표 (GoalPose, '') 또는 (None, 사유)."""
    if settings.follow is None:
        return None, 'follow_unset'
    if inputs.robot_xy is None:
        return None, 'robot_position'
    if ob is None:
        return None, 'target'
    return plan_goal((ob.position.x, ob.position.y), inputs.robot_xy, settings.follow,
                     hazard_zones=settings.hazard_zones,
                     drivable_areas=settings.drivable_areas)


def unmet(ob, target, inputs, settings, *, now, freshness_ns, auto, delivery=FIXED):
    """불충족 조건 목록. ob는 candidate()의 결과다. 빈 목록이면 모두 충족."""
    floor, battery = settings.min_battery, inputs.battery
    checks = [
        ('target', ob is not None),
        ('confirmed_state', ob is None or helmet_confirmed(ob)),
        ('source', inputs.source_ok is True and inputs.source == target[:2]),
        ('delivery_mode', delivery in (FIXED, FOLLOW)),
        ('handover_point', delivery != FIXED or bool(inputs.handover_point)),
        ('map_version', bool(inputs.map_version)),
        ('load', inputs.loaded is True),
        ('sensors', inputs.sensors_ok is True),
        ('battery_unknown', _number(battery)),
        ('battery_low', not _number(battery) or floor is None or battery >= floor),
        ('robot_ready', inputs.robot_ready is True and bool(inputs.robot_session)),
        ('robot_state_stale', _robot_fresh(inputs, now, freshness_ns)),
    ]
    checks += [(name + '_unset', getattr(settings, name + '_ns') is not None)
               for name in ('response_timeout', 'stop_timeout', 'frame_timeout')]
    if auto:
        checks += [
            ('confirmation', inputs.confirmed is not None and inputs.confirmed == target),
            ('config_version', bool(inputs.config_version)),
            ('battery_floor_unset', floor is not None),
        ]
    reasons = [reason for reason, ok in checks if not ok]
    # 온보드 판단: 상실과 확인 중은 운영자 승인도 막고, 모델의 보류는 자동 출동만 막는다.
    reasons += [r for r in (inputs.onboard_return, inputs.onboard_block,
                            auto and inputs.onboard_hold) if r]
    if delivery == FOLLOW:
        rejected = plan_follow(ob, inputs, settings)[1]
        if rejected and rejected not in reasons:
            reasons.append(rejected)
    return reasons


def redispatch_unmet(ob, closed_ns, settings, now):
    """같은 대상의 이전 임무가 closed_ns에 끝났을 때 자동 재출동을 막는 사유."""
    if closed_ns is None:
        return []
    if settings.redispatch_ns is None:
        return ['redispatch_limit_unset']
    if now < closed_ns:  # 시계가 초기화되어 경과 시간을 알 수 없다.
        return ['redispatch_time_unknown']
    if now - closed_ns < settings.redispatch_ns:
        return ['redispatch_wait']
    if ob is not None and time_to_ns(ob.last_seen) <= closed_ns:
        return ['redispatch_old_observation']
    return []


def cooldown_unmet(closed_ns, settings, now):
    """직전 임무(대상 무관)가 closed_ns에 끝났을 때 자동 출동을 막는 사유."""
    # 사유 이름 cooldown_unset, cooldown_wait는 [C 제안], 다른 파트 미합의.
    if closed_ns is None:
        return []
    if settings.cooldown_ns is None:
        return ['cooldown_unset']
    if now < closed_ns:  # 시계가 초기화되어 경과 시간을 알 수 없다.
        return ['redispatch_time_unknown']
    return ['cooldown_wait'] if now - closed_ns < settings.cooldown_ns else []
