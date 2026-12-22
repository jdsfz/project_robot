"""
C가 실제로 받은 B 관측의 수신 간격과 input_lost 진단 (진단 전용, 순수: ROS·DB 없음).

C 임의, 다른 파트 미합의 — 12-21 시연 진단용. 판정·한도·출동·취소 결정은 바꾸지 않는다. 이 모듈의
값을 읽어 무엇을 결정하는 코드는 없다.

세 가지를 따로 남긴다.
  1) 수신(receipt): C 노드 콜백(on_frame)에 관측 배열이 실제로 도착한 단조 시계(monotonic) 간격과
     그때의 source_status. B가 발행한 주기가 아니라 C가 받은 주기다. CAMERA_OK가 아닌 수신은
     틱 사이에 잠깐 지나가도 수신 순간에 센다(상태가 바뀐 수신은 사건으로 남김).
  2) 틱 분류(tick): 0.1 s 틱마다 마지막 수신 뒤 경과와 마지막 상태로
        ok             단조 경과 < 한도, 상태 CAMERA_OK
        no_frame_yet   시작 뒤 한 번도 받지 못함
        no_receipt     단조 시계 경과 ≥ 수신 한도 (실제로 메시지가 안 옴)
        slow_receipt   단조 경과는 한도 이상이지만 별도 수신 한도(receipt_limit_ns) 미만이고 ROS
                       경과는 한도 미만 (느린 시뮬, 입력 두절 아님). Gazebo 시연 설정에서만 나온다
        ros_age_only   단조 경과 < 한도인데 ROS 시계(시뮬 시각) 경과만 ≥ 한도
        status:<이름>  마지막 수신의 상태가 CAMERA_OK가 아님 (STALE 등)
     별도 수신 한도가 없으면 수신 한도 = 한도다. 있어도 ROS 경과가 한도 이상이거나 알 수 없으면
     (시계 0·역행) 한도로 판정한다 (mission_bridge._receipt_ok와 같은 규칙).
     여러 개면 '+'로 잇는다. 이것은 수신 쪽 정황일 뿐 실제 판정이 아니다: fixed_mission._loss는
     콜백 시각이 아니라 카메라별로 '받아들인' 최신 프레임의 ROS 시각(_rx_ns)과 그 프레임 내용을 본다.
  3) 임무 사유(reason): C 임무 상태의 실제 reason·phase·mission_id가 바뀔 때, 그 순간의 수신 정황
     (마지막 상태, 단조 경과, ROS 경과, 대상 카메라의 '받아들인' 프레임 ROS 경과)을 함께 남긴다.
     input_lost는 틱뿐 아니라 bridge.on_frame 안에서도 생기므로 노드가 두 곳 모두에서 부른다.

메모리는 고정 크기다: 간격 표본 최근 GAP_WINDOW개, 사건 최근 EVENT_WINDOW개, 나머지는 누계.
"""

from collections import Counter, deque

NS_PER_MS = 1_000_000

# B TargetObservationArray.source_status 값 → 이름 (project_robot_interfaces 정의와 같음)
STATUS_NAMES = {0: 'UNKNOWN', 1: 'CAMERA_OK', 2: 'STALE', 3: 'DISCONNECTED', 4: 'INVALID'}
CAMERA_OK = 1

OK = 'ok'
NO_FRAME_YET = 'no_frame_yet'
NO_RECEIPT = 'no_receipt'
ROS_AGE_ONLY = 'ros_age_only'
SLOW_RECEIPT = 'slow_receipt'

GAP_WINDOW = 1000     # p95 계산용 최근 간격 표본 수. C 임의, 다른 파트 미합의
EVENT_WINDOW = 100    # 최근 사건 수. C 임의, 다른 파트 미합의


def status_name(value):
    return STATUS_NAMES.get(value, f'code{value}')


def percentile(values, q):
    """최근접 순위 백분위수 (q는 0..100). 값이 없으면 None."""
    if not values:
        return None
    ordered = sorted(values)
    rank = max(1, -(-len(ordered) * q // 100))   # ceil(n*q/100), 최소 1
    return ordered[min(rank, len(ordered)) - 1]


def to_ms(ns):
    return None if ns is None else round(ns / NS_PER_MS, 1)


def _age(now, then):
    return now - then if now and now > 0 and then and then > 0 else None


class ObsIntervalDiag:
    """B 관측 수신 진단을 모은다. 한 스레드(노드 실행기)에서만 부른다."""

    def __init__(self, gap_window=GAP_WINDOW, event_window=EVENT_WINDOW,
                 receipt_limit_ns=None):
        self.receipt_limit_ns = receipt_limit_ns   # 별도 단조 수신 한도 (없으면 None)
        self.frames = 0
        self.empty_frames = 0
        self.status_counts = Counter()
        self.gaps = deque(maxlen=gap_window)   # 최근 수신 간격(단조 ns)
        self.gap_count = 0
        self.gap_max_ns = None
        self.gaps_over_limit = 0               # 간격이 그때의 한도 이상이었던 수
        self.gaps_over_receipt_limit = 0       # 간격이 그때의 수신 한도 이상이었던 수
        self.last_mono = None
        self.last_ros = None
        self.last_status = None
        self.first_mono = None
        self.ticks = 0
        self.tick_causes = Counter()           # 틱 분류별 틱 수
        self.active_tick_causes = Counter()    # 임무가 열려 있던 틱만
        self.age_max_ns = None                 # 틱에서 본 최대 단조 경과
        self.cause = None
        self.cause_since_mono = None
        self.longest = {}                      # 틱 분류별 가장 긴 연속 구간(ns)
        self.reason_key = None                 # (mission_id, phase, reason)
        self.reason_events = 0
        self.events = deque(maxlen=event_window)
        self.event_count = 0

    def _event(self, event):
        self.events.append(event)
        self.event_count += 1
        return event

    def receipt_limit(self, limit_ns):
        """단조 수신 한도: 별도 값이 없으면 limit_ns와 같다."""
        return limit_ns if self.receipt_limit_ns is None else self.receipt_limit_ns

    def _snapshot(self, mono, ros_now, limit_ns, accepted_ros=None):
        return {
            'mono_ms': to_ms(mono),
            'last_status': (None if self.last_status is None
                            else status_name(self.last_status)),
            'age_ms': to_ms(None if self.last_mono is None else mono - self.last_mono),
            'age_ros_ms': to_ms(_age(ros_now, self.last_ros)),
            'accepted_age_ros_ms': to_ms(_age(ros_now, accepted_ros)),
            'limit_ms': to_ms(limit_ns),
            'receipt_limit_ms': to_ms(self.receipt_limit(limit_ns)),
        }

    # ---------------------------------------------------------------- 입력
    def on_frame(self, mono, ros_now, source_status, n_observations, limit_ns=None):
        """
        C 콜백에 관측 배열 하나가 도착했다 (mono: 단조 ns, ros_now: 노드 ROS ns).

        상태가 직전 수신과 달라졌으면 사건(dict)을, 아니면 None을 돌려준다.
        """
        gap = None
        if self.last_mono is not None:
            gap = mono - self.last_mono
            self.gaps.append(gap)
            self.gap_count += 1
            if self.gap_max_ns is None or gap > self.gap_max_ns:
                self.gap_max_ns = gap
            if limit_ns is not None and gap >= limit_ns:
                self.gaps_over_limit += 1
                if gap >= self.receipt_limit(limit_ns):
                    self.gaps_over_receipt_limit += 1
        else:
            self.first_mono = mono
        previous = self.last_status
        self.frames += 1
        if not n_observations:
            self.empty_frames += 1
        self.status_counts[status_name(source_status)] += 1
        self.last_mono, self.last_ros, self.last_status = mono, ros_now, source_status
        if source_status == previous or (previous is None and source_status == CAMERA_OK):
            return None
        return self._event({
            'kind': 'receipt_status', 'mono_ms': to_ms(mono),
            'from': None if previous is None else status_name(previous),
            'to': status_name(source_status), 'gap_ms': to_ms(gap),
            'limit_ms': to_ms(limit_ns), 'observations': n_observations})

    def classify(self, mono, ros_now, limit_ns):
        """틱 분류 (수신 쪽 정황). (분류, 단조 경과 ns, ROS 경과 ns). 결정에 쓰지 않는다."""
        if self.last_mono is None:
            return NO_FRAME_YET, None, None
        age = mono - self.last_mono
        age_ros = _age(ros_now, self.last_ros)
        parts = []
        if limit_ns is not None and age >= limit_ns:
            slow = (age < self.receipt_limit(limit_ns)
                    and age_ros is not None and 0 <= age_ros < limit_ns)
            parts.append(SLOW_RECEIPT if slow else NO_RECEIPT)
        elif limit_ns is not None and age_ros is not None and age_ros >= limit_ns:
            parts.append(ROS_AGE_ONLY)
        if self.last_status != CAMERA_OK:
            parts.append(f'status:{status_name(self.last_status)}')
        return ('+'.join(parts) or OK), age, age_ros

    def on_tick(self, mono, ros_now, limit_ns, active=False):
        """틱마다 한 번. 분류가 바뀌었으면 사건(dict)을, 아니면 None을 돌려준다."""
        cause, age, _ = self.classify(mono, ros_now, limit_ns)
        self.ticks += 1
        self.tick_causes[cause] += 1
        if active:
            self.active_tick_causes[cause] += 1
        if age is not None and (self.age_max_ns is None or age > self.age_max_ns):
            self.age_max_ns = age
        if cause == self.cause:
            return None
        event = None
        if self.cause is not None:
            held = mono - self.cause_since_mono
            if held > self.longest.get(self.cause, -1):
                self.longest[self.cause] = held
            event = self._event(self._snapshot(mono, ros_now, limit_ns) | {
                'kind': 'tick_cause', 'from': self.cause, 'to': cause,
                'held_ms': to_ms(held)})
        self.cause, self.cause_since_mono = cause, mono
        return event

    def on_mission(self, mono, ros_now, limit_ns, mission, where, accepted_ros=None):
        """
        C 임무의 실제 상태를 본다. (mission_id, phase, reason)이 바뀌었으면 사건을 돌려준다.

        mission: {'mission_id', 'phase', 'point', 'reason'} 또는 None (임무 없음).
        where: 'frame'(bridge.on_frame 직후) 또는 'tick'. accepted_ros: 대상 카메라에서 C가
        받아들인 최신 프레임의 ROS 시각(fixed_mission._rx_ns), 모르면 None.
        """
        mission = mission or {}
        mid = mission.get('mission_id') or None
        # No mission: one key whatever the caller passes ({} after a frame, phase 'idle' on
        # a tick), so alternating frames and ticks never log a change.
        key = ((mid, mission.get('phase') or None, mission.get('reason') or '') if mid
               else (None, None, ''))
        if key == self.reason_key:
            return None
        previous, self.reason_key = self.reason_key, key
        if previous is None and not key[0]:
            return None   # 시작했는데 임무가 없음: 남길 것 없음
        if not key[0]:
            accepted_ros = None   # 임무(대상 카메라) 없음: 받아들인 프레임 경과는 뜻이 없다
        self.reason_events += 1
        cause = self.classify(mono, ros_now, limit_ns)[0]
        return self._event(self._snapshot(mono, ros_now, limit_ns, accepted_ros) | {
            'kind': 'mission_reason', 'where': where,
            'mission_id': key[0], 'phase': key[1], 'point': mission.get('point'),
            'reason': key[2], 'previous_reason': None if previous is None else previous[2],
            'previous_phase': None if previous is None else previous[1],
            'receipt_cause': cause})

    # ---------------------------------------------------------------- 출력
    def summary(self, mono=None):
        """누계와 최근 창 통계 (JSON으로 낼 수 있는 dict)."""
        gaps = list(self.gaps)
        span = (None if self.first_mono is None or self.last_mono is None
                or self.frames < 2 else self.last_mono - self.first_mono)
        longest = dict(self.longest)
        if self.cause is not None and mono is not None:
            held = mono - self.cause_since_mono
            longest[self.cause] = max(held, longest.get(self.cause, -1))
        return {
            'frames': self.frames, 'empty_frames': self.empty_frames,
            'status_counts': dict(self.status_counts),
            'rx_hz_mean': (None if not span else round((self.frames - 1) * 1e9 / span, 2)),
            'gap_count': self.gap_count, 'gap_max_ms': to_ms(self.gap_max_ns),
            'gaps_over_limit': self.gaps_over_limit,
            'gaps_over_receipt_limit': self.gaps_over_receipt_limit,
            'gap_window': len(gaps),
            'gap_p50_ms': to_ms(percentile(gaps, 50)), 'gap_p95_ms': to_ms(percentile(gaps, 95)),
            'gap_window_max_ms': to_ms(max(gaps) if gaps else None),
            'ticks': self.ticks, 'tick_causes': dict(self.tick_causes),
            'active_tick_causes': dict(self.active_tick_causes),
            'age_max_ms': to_ms(self.age_max_ns),
            'cause': self.cause,
            'longest_ms': {k: to_ms(v) for k, v in longest.items()},
            'reason_events': self.reason_events,
            'event_count': self.event_count,
            'last_status': (None if self.last_status is None
                            else status_name(self.last_status)),
        }

    def recent_events(self, n=10):
        return list(self.events)[-n:]
