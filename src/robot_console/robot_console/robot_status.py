"""
A 로봇 상태(RobotStatus) 변환 (ROS 의존 없음).

메시지 객체의 속성만 읽으므로 시험에서 간단한 가짜 객체로 바꿔 쓸 수 있다.
근거: src/project_robot_interfaces/msg/RobotStatus.msg, docs/interfaces/ros_interfaces.md §4,
D 상세설계서 P7(D는 값을 만들지 않는다).

status_value   메시지 → 화면용 사전. 모르는 코드는 「알 수 없음 n」, NaN은 None으로 둔다.
SessionWatch   session 값이 바뀌면 A 재시작으로 기록한다 (처음 받은 값은 재시작이 아니다).
"""
import math

from raspbot_bringup import safety_monitor as sm

# 이동 상태 코드는 RobotStatus.msg 상수와 같다 (0 대기, 1 이동 중, 2 성공, 3 실패, 4 취소).
NAV_IDLE, NAV_MOVING, NAV_SUCCEEDED, NAV_FAILED, NAV_CANCELED = 0, 1, 2, 3, 4
NAV_LABELS = {
    NAV_IDLE: '대기', NAV_MOVING: '이동 중', NAV_SUCCEEDED: '성공',
    NAV_FAILED: '실패', NAV_CANCELED: '취소',
}
# 정지 사유 코드는 safety_monitor 값을 그대로 쓴다 (숫자 재정의 금지).
STOP_REASONS = {
    sm.REASON_NONE: '없음',
    sm.REASON_CMD_TIMEOUT: '명령 만료',
    sm.REASON_ESTOP: '비상 정지',
    sm.REASON_OBSTACLE: '전방 장애물',
    sm.REASON_SENSOR_LOST: '센서 끊김',
}
# 화면이 「로봇이 알린 비상 정지」를 가릴 때 쓰는 코드 (화면에 숫자를 따로 적지 않는다, 작업 55)
STOP_CODE_ESTOP = int(sm.REASON_ESTOP)


def stop_reason_value(code):
    """정지 사유 코드를 {code, label}로 바꾼다. 모르는 코드는 「알 수 없음 n」."""
    return {'code': int(code), 'label': STOP_REASONS.get(int(code), f'알 수 없음 {int(code)}')}


def nav_value(code):
    """이동 상태 코드를 {code, label}로 바꾼다. 모르는 코드는 「알 수 없음 n」."""
    return {'code': int(code), 'label': NAV_LABELS.get(int(code), f'알 수 없음 {int(code)}')}


def yaw_of(q):
    """쿼터니언의 yaw(rad)."""
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def battery_value(percent, charging):
    """
    배터리·충전을 화면 값으로 바꾼다. 값을 지어내지 않는다.

    NaN·무한대는 percent=None, unknown=True(A 모름). 0 미만·100 초과는 숫자를 그대로
    두고 out_of_range=True. 시뮬 값인지는 메시지에 근거가 없어 표시하지 않는다.
    """
    p = float(percent)
    known = math.isfinite(p)
    return {
        'percent': round(p, 2) if known else None,
        'unknown': not known,
        'out_of_range': known and (p < 0.0 or p > 100.0),
        'charging': bool(charging),
        'source': 'A',
    }


def status_value(msg):
    """로봇 상태 메시지를 화면용 사전으로 바꾼다. 재시작 시각은 SessionWatch가 덧붙인다."""
    stamp = msg.header.stamp
    p = msg.pose
    return {
        'stamp': stamp.sec + stamp.nanosec * 1e-9,
        'session': msg.session,
        'nav': nav_value(msg.nav_state),
        'goal_id': msg.goal_id,
        'stop_reason': stop_reason_value(msg.stop_reason),
        'pose_valid': bool(msg.pose_valid),
        # pose_valid가 false면 화면은 이 값을 쓰지 않는다. 원값을 그대로 둔다.
        'pose': {
            'x': round(p.position.x, 3), 'y': round(p.position.y, 3),
            'yaw': round(yaw_of(p.orientation), 3),
            'frame_id': msg.header.frame_id,
        },
        'battery': battery_value(msg.battery_percent, msg.charging),
        'restart_wall': None,
    }


class SessionWatch:
    """로봇 하나의 session 변화를 지켜본다. 쓰는 스레드: ROS 콜백 하나."""

    def __init__(self):
        """처음 받은 session을 기억하기 전 상태로 시작한다."""
        self._session = None
        self._restart_wall = None

    def observe(self, session, wall):
        """session을 받아 가장 최근 재시작 감지 시각(벽시계)을 돌려준다. 없으면 None."""
        if self._session is not None and session != self._session:
            self._restart_wall = wall
        self._session = session
        return self._restart_wall
