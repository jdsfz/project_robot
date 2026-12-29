"""
P0 관측 두 경로 (P0-3·P0-4): CCTV 와 탑재 카메라 관측을 따로 보관한다 (ROS 의존 없음).

CCTV 는 발견에, 탑재 카메라는 도착 뒤 수령 확인에만 쓴다. 두 카메라의 트랙 번호는 서로
관계가 없어 짝짓지 않고, 받은 메시지의 camera_id·session_id·track_id 도 바꾸지 않는다.
관측 내용은 observation_intake 로 검사한다.

C 임의, 다른 파트 미합의: 카메라 ID 고정, 시간 한도 두 개, 끝난 세션 거부, 수령 확인 조건.
"""

from . import dispatch, observation_intake as intake
from .fixed_mission import candidate

CCTV_ID = 'cctv_0'             # B 의 perception_cctv.yaml 과 같은 값
ONBOARD_ID = 'raspbot_cam_0'   # B 의 perception.yaml 과 같은 값
SIM_EXPIRY_NS = 1_000_000_000  # 촬영하고 이만큼 지나면 만료 (ROS 시계, Gazebo 는 /clock)
WALL_LIMIT_NS = 2_000_000_000  # 새 관측이 이만큼 없으면 수신 중단 (단조 시계)

# health() 의 값. OK 말고는 모두 새 출동에 쓸 수 없는 상태다.
OK = 'ok'                      # 정상. 보이는 사람이 0명이어도 정상이다
NEVER = 'never'                # 시작한 뒤 또는 시계가 되돌아간 뒤 쓸 수 있는 관측이 없음
TIMEOUT = 'timeout'            # 수신 중단 (WALL_LIMIT_NS)
EXPIRED = 'expired'            # 가장 새로운 관측이 만료 (SIM_EXPIRY_NS)
STALE = 'stale'                # 아래 넷은 B 의 source_status
DISCONNECTED = 'disconnected'
INVALID = 'invalid'            # 좌표계가 틀리거나 이상 상태에 사람이 들어 있는 관측도 포함
UNKNOWN = 'unknown'

_FAULTS = {
    intake.STALE: STALE,
    intake.DISCONNECTED: DISCONNECTED,
    intake.SOURCE_INVALID_STATUS: INVALID,
    intake.UNEXPECTED_OBSERVATIONS: INVALID,
    intake.WRONG_FRAME: INVALID,
    intake.SOURCE_UNKNOWN_STATUS: UNKNOWN,
}
# 어느 카메라의 언제 관측인지 알 수 없거나 형식이 깨진 것
_UNUSABLE = (intake.INVALID_SOURCE_ID, intake.INVALID_STAMP, intake.FUTURE_STAMP,
             intake.MALFORMED_FRAME)


class _Source:
    """카메라 하나의 가장 새로운 관측. 거부한 관측은 아무것도 바꾸지 않는다."""

    def __init__(self, camera_id):
        self.camera_id = camera_id
        self.frame = None
        self.mono_ns = 0        # frame 을 받은 단조 시각
        self.conflict = False   # 촬영 시각은 frame 과 같고 내용이 다른 관측도 왔다
        self.session = None
        self.ended = set()      # 다른 세션으로 바뀌어 끝난 세션

    def take(self, msg, now_ns, mono_ns):
        """새 관측이면 보관한다. 만료 전의 새 관측(또는 내용 충돌)이면 True."""
        if (now_ns <= 0 or intake.classify_frame(msg, now_ns=now_ns)[0] in _UNUSABLE
                or msg.camera_id != self.camera_id or msg.session_id in self.ended):
            return False
        stamp = intake.time_to_ns(msg.header.stamp)
        fresh = now_ns - stamp < SIM_EXPIRY_NS
        if self.frame is not None:
            # 순서는 Controller._order 와 같다: 이상 상태와 새 세션은 촬영 시각이 같아도 새 관측.
            last = intake.time_to_ns(self.frame.header.stamp)
            if stamp < last:
                return False
            if (stamp == last and msg.session_id == self.session
                    and msg.source_status == intake.SOURCE_CAMERA_OK):
                if (self.frame.source_status != intake.SOURCE_CAMERA_OK
                        or msg == self.frame):
                    return False
                self.conflict = True
                return fresh
        if self.session not in (None, msg.session_id):
            self.ended.add(self.session)
        self.frame, self.mono_ns, self.conflict = msg, mono_ns, False
        self.session = msg.session_id
        return fresh

    def health(self, now_ns, mono_ns):
        if self.frame is None:
            return NEVER
        if not 0 <= mono_ns - self.mono_ns < WALL_LIMIT_NS:
            return TIMEOUT
        if now_ns - intake.time_to_ns(self.frame.header.stamp) >= SIM_EXPIRY_NS:
            return EXPIRED
        return _FAULTS.get(intake.classify_frame(self.frame, now_ns=now_ns)[0], OK)


class P0Observations:
    """now_ns 는 관측과 같은 ROS 시계, mono_ns 는 단조 시계의 현재 시각이다."""

    def __init__(self):
        self._cctv = _Source(CCTV_ID)
        self._onboard = _Source(ONBOARD_ID)
        self._now_ns = 0

    def _sync(self, now_ns):
        """시계가 되돌아가면(Gazebo 초기화) 촬영 시각을 비교할 수 없으므로 관측을 버린다."""
        if now_ns < self._now_ns:
            self._cctv.frame = self._onboard.frame = None
        self._now_ns = now_ns

    def cctv(self, msg, now_ns, mono_ns):
        """
        CCTV 관측을 보관하고, bridge.on_frame 에 넘길 것이면 True.

        영상 이상을 알리는 관측도 넘긴다. 막으면 bridge 가 마지막 정상 관측을 시간 한도까지
        계속 쓴다. 같은 촬영 시각에 내용이 다른 관측도 Controller 가 충돌로 막도록 넘긴다.
        """
        self._sync(now_ns)
        return self._cctv.take(msg, now_ns, mono_ns)

    def onboard(self, msg, now_ns, mono_ns):
        """탑재 카메라 관측을 보관한다. CCTV 임무의 bridge 에는 넘기지 않는다."""
        self._sync(now_ns)
        self._onboard.take(msg, now_ns, mono_ns)

    def latest_onboard(self, msg, now_ns, mono_ns):
        return (self._onboard.frame is msg and not self._onboard.conflict
                and self._onboard.health(now_ns, mono_ns) == OK)

    def health(self, now_ns, mono_ns):
        """CCTV 관측 경로의 상태 (위 OK ~ UNKNOWN)."""
        self._sync(now_ns)
        return self._cctv.health(now_ns, mono_ns)

    def cctv_count(self, now_ns, mono_ns):
        if self.health(now_ns, mono_ns) != OK or self._cctv.conflict:
            return None
        return len(self._cctv.frame.observations)

    def receipt_ok(self, now_ns, mono_ns):
        """
        운영자가 수령을 확인해도 되는지. 탑재 카메라의 지금 관측만 본다.

        미착용이 확정된 사람이 한 명이고, 함께 보이는 사람은 모두 착용이 확정됐을 때만 True
        (Controller._only_unworn 과 같은 기준). 받는 사람이 이미 안전모를 썼으면 False 다.
        """
        return self.receipt_target(now_ns, mono_ns, -1) is not None

    def receipt_target(self, now_ns, mono_ns, stopped_ns):
        """Bind the operator's confirmation to one post-stop onboard track."""
        self._sync(now_ns)
        source, frame = self._onboard, self._onboard.frame
        if source.health(now_ns, mono_ns) != OK or source.conflict:
            return None
        unworn = []
        for ob, code in zip(frame.observations, intake.classify_frame(frame, now_ns=now_ns)):
            if code == intake.EXPIRED:
                continue   # 사라진 사람. 방금 놓친 사람(TEMPORARILY_LOST)은 아래에서 막는다
            key = (frame.camera_id, frame.session_id, getattr(ob, 'track_id', None))
            if candidate(frame, key, now_ns) is ob and dispatch.helmet_confirmed(ob):
                if intake.time_to_ns(ob.last_seen) <= stopped_ns:
                    return None
                unworn.append(key)
            elif not (code == intake.VALID and ob.helmet.state == intake.PPE_WORN
                      and getattr(ob.helmet, 'confirmed_state', None) == intake.PPE_WORN):
                return None
        return unworn[0] if len(unworn) == 1 else None
