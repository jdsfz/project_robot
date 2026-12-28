"""
단일 AMR 배터리 판단 정책 (5단계 설계안) — 순수 함수 하나, 어디에도 연결하지 않았다.

C 임의, 다른 파트 미합의. 임무 노드·자동 출동·ROS·실물과 연동하지 않으며, 값(복귀를 뺀 임무
소모량, 복귀에 드는 양, 대기 소모율)은 팀이 정하지 않았으므로 이 파일에 기본값을 두지 않는다. 잠정
숫자는 시험에만 있다. 복귀해 도착한 뒤 남길 여유분도 정해지지 않았고 식에 넣지 않았다.

잔량과 양은 모두 C 의 Inputs.battery 와 같은 0..1 (RobotStatus.battery_percent / 100).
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


def battery_verdict(battery, *, job, reserve, idle_per_sec, wait_sec):
    """
    지금 잔량으로 임무 하나를 시작해도 되는지: 'ready' | 'charge' | 'unknown' | 'infeasible'.

    요구량 = job(임무 한 번의 소모, 복귀는 빼고) + reserve(복귀에 드는 양)
             + idle_per_sec * wait_sec(출발 전 대기 중 소모).
    도착한 뒤 남길 여유분은 미정이라 식에 없다: 잔량이 요구량과 같으면 복귀를 마칠 때 0 이 된다.
    판정 순서:
      unknown     정책 값이 없거나(None) 수가 아니거나 음수이다. 판단할 수 없다.
      infeasible  요구량이 1 을 넘는다. 가득 충전해도 못 하므로 충전으로 풀리지 않는다.
      unknown     잔량을 모른다(None, NaN, 0..1 밖). C 가 배터리를 모른다고 보는 경우와 같다.
      ready       잔량 >= 요구량. 같으면 ready 이다.
      charge      잔량 < 요구량. 충전하면 할 수 있다.
    ready 는 배터리 조건만 채웠다는 뜻이고 출동 허가가 아니다(대상·센서·A 준비 등은 보지 않는다).
    ready 가 아닌 값은 모두 "지금 시작하지 않는다"로 다뤄야 한다.
    """
    parts = [_exact(v) for v in (job, reserve, idle_per_sec, wait_sec)]
    if any(v is None or v < 0 for v in parts):
        return UNKNOWN
    need = parts[0] + parts[1] + parts[2] * parts[3]
    if need > 1:
        return INFEASIBLE
    level = _exact(battery)
    if level is None or not 0 <= level <= 1:
        return UNKNOWN
    return READY if level >= need else CHARGE
