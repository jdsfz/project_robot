"""단일 AMR 배터리 판단. 잔량은 RobotStatus.battery_percent / 100.
"""

from fractions import Fraction
import math

READY, CHARGE, UNKNOWN, INFEASIBLE = 'ready', 'charge', 'unknown', 'infeasible'


def _exact(value):
    """유한한 수이면 적힌 십진수 그대로의 분수, 아니면 None. bool 은 수로 보지 않는다."""
    if isinstance(value, bool):
        return None
    if isinstance(value, int):
        return Fraction(value)      # float 로 바꾸지 않는다: 10**400 같은 큰 정수도 그대로 비교한다
    if not isinstance(value, float) or not math.isfinite(value):
        return None
    return Fraction(str(value))     # 0.1 + 0.2 가 0.3 과 같게: 경계를 2진 오차 없이 비교한다


def battery_verdict(battery, *, job, reserve, idle_per_sec, wait_sec, margin=0):
    """
    지금 잔량으로 임무 하나를 시작해도 되는지: 'ready' | 'charge' | 'unknown' | 'infeasible'.

    요구량 = job(임무 한 번의 소모, 복귀는 빼고) + reserve(복귀에 드는 양)
             + idle_per_sec * wait_sec(출발 전 대기 중 소모) + margin(복귀 후 예비량).
    기존 정책과의 호환을 위해 margin 기본값은 0이다.
    판정 순서:
      unknown     정책 값이 없거나(None) 수가 아니거나 음수이다. 판단할 수 없다.
      infeasible  요구량이 1 을 넘는다. 가득 충전해도 못 하므로 충전으로 풀리지 않는다.
      unknown     잔량을 모른다(None, NaN, 0..1 밖). C 가 배터리를 모른다고 보는 경우와 같다.
      ready       잔량 >= 요구량. 같으면 ready 이다.
      charge      잔량 < 요구량. 충전하면 할 수 있다.
    ready 는 배터리 조건만 채웠다는 뜻이고 출동 허가가 아니다(대상·센서·A 준비 등은 보지 않는다).
    ready 가 아닌 값은 모두 "지금 시작하지 않는다"로 다뤄야 한다.
    """
    parts = [_exact(v) for v in (job, reserve, idle_per_sec, wait_sec, margin)]
    if any(v is None or v < 0 for v in parts):
        return UNKNOWN
    need = parts[0] + parts[1] + parts[2] * parts[3] + parts[4]
    if need > 1:
        return INFEASIBLE
    level = _exact(battery)
    if level is None or not 0 <= level <= 1:
        return UNKNOWN
    return READY if level >= need else CHARGE


def operating_mode(level, charging, *, job, reserve, idle_per_sec, wait_sec, margin):
    """Choose a restriction. A ready result never approves a mission on its own."""
    full = battery_verdict(level, job=job, reserve=reserve, idle_per_sec=idle_per_sec,
                           wait_sec=wait_sec, margin=margin)
    if full in (UNKNOWN, INFEASIBLE):
        return full
    if charging is True:
        return 'charging'
    if charging is not False:
        return UNKNOWN
    if full == READY:
        return READY
    home = battery_verdict(level, job=0, reserve=reserve, idle_per_sec=0,
                           wait_sec=0, margin=margin)
    return 'return_only' if home == READY else 'insufficient_return'
