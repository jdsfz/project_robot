"""단일 AMR 대기열. 활성 임무의 소유권은 임무 제어기에 있다.

규칙
- 먼저 들어온 대상이 먼저다. 선두가 보류되면 뒤의 대상이 앞지르지 않는다.
- 대상은 (camera_id, session_id, track_id). 이미 기다리면 자리는 그대로 두고 유효기간만 늘린다.
- 마지막 관측에서 ttl_ns 가 지나면(같아도) 버린다. 모든 시각은 같은 시계의 ns 정수다.
- take() 는 승인 직전에 부른다. check 가 사유를 하나라도 내면 대기열은 그대로다.
- 시각이 거꾸로 가면 나이를 알 수 없으므로 기다리던 것을 모두 버린다. 진행 중 표시는 남는다.
- 기억은 메모리에만 있다. 다시 시작하면 빈 대기열이다 (알아서 다시 출동하지 않는다).
"""

from collections import deque

DROPPED_KEPT = 100      # dropped 에 남기는 최근 기록 수


def _whole(value, least):
    return type(value) is int and value >= least


def valid_target(target):
    return (isinstance(target, tuple) and len(target) == 3
            and all(isinstance(v, str) and v.strip() for v in target[:2])
            and _whole(target[2], 0))


class MissionQueue:
    """
    기다리는 대상과 진행 중인 대상 하나.

    사유 문자열은 거부·보류의 이유이고 '' 나 [] 는 성공이다. dropped 는 스스로 버린 대상의
    (대상, 사유) 최근 기록이다: expired, session_replaced, clock_reversed.
    """

    def __init__(self, *, capacity, ttl_ns):
        if not _whole(capacity, 1) or not _whole(ttl_ns, 1):
            raise ValueError('capacity and ttl_ns must be positive integers')
        self.capacity, self.ttl_ns = capacity, ttl_ns
        self.active = None              # 승인되어 진행 중인 대상
        self.dropped = deque(maxlen=DROPPED_KEPT)
        self._seen = {}                 # 대상 -> 마지막 관측 시각. 넣은 순서가 차례다
        self._sessions = {}             # camera_id -> 지금 세션 (replace_session 으로 알린 것만)
        self._now = 0

    @property
    def waiting(self):
        """기다리는 대상, 차례대로. 만료는 시각을 받는 호출에서만 반영된다."""
        return tuple(self._seen)

    def _drop(self, targets, reason):
        for target in targets:
            del self._seen[target]
            self.dropped.append((target, reason))

    def _advance(self, now):
        """시각을 반영하고 만료된 것을 버린다. 쓸 수 없는 시각이면 사유."""
        if not _whole(now, 1):
            return 'clock_invalid'
        back, self._now = now < self._now, now
        if back:
            self._drop(self.waiting, 'clock_reversed')
            return 'clock_reversed'
        self._drop([t for t, seen in self._seen.items() if now - seen >= self.ttl_ns], 'expired')
        return ''

    def sync(self, active, *, now):
        """Use the actual committed mission as the sole owner of the active slot."""
        problem = self._advance(now)
        self.active = active
        if active is not None:
            self.cancel(active)
        return problem

    def add(self, target, *, now):
        """
        지금 관측한 대상을 맨 뒤에 넣는다. 거부 사유, 넣었으면 ''.

        duplicate 는 이미 기다린다는 뜻이고 유효기간은 늘어난다. clock_reversed 면 대기열이
        비워졌고 이 대상도 넣지 않았다. 새 시계로 다시 부르면 된다.
        """
        if not valid_target(target):
            return 'invalid_target'
        problem = self._advance(now)
        if problem:
            return problem
        if self._sessions.get(target[0], target[1]) != target[1]:
            return 'old_session'
        if target == self.active:
            return 'active'
        if target in self._seen:
            self._seen[target] = now    # dict 는 값을 바꿔도 순서가 그대로다
            return 'duplicate'
        if len(self._seen) >= self.capacity:
            return 'full'
        self._seen[target] = now
        return ''

    def cancel(self, target):
        """기다리는 대상을 뺀다. 뺐으면 True. 진행 중 임무의 취소는 여기서 하지 않는다."""
        return self._seen.pop(target, None) is not None

    def replace_session(self, camera_id, session_id):
        """
        그 카메라의 지금 세션을 알린다. 다른 세션의 대기 대상은 버리고 앞으로도 받지 않는다.

        track_id 는 세션 안에서만 뜻이 있어서다. 진행 중 임무는 건드리지 않는다 (임무 쪽 판단).
        """
        if not valid_target((camera_id, session_id, 0)):
            raise ValueError('camera_id and session_id must be non-empty strings')
        self._sessions[camera_id] = session_id
        self._drop([t for t in self._seen if t[0] == camera_id and t[1] != session_id],
                   'session_replaced')

    def take(self, check, *, now):
        """
        선두를 다시 확인하고, 문제가 없으면 진행 중으로 옮긴다: (대상 또는 None, 사유 목록).

        check(대상) 은 지금의 불충족 사유 목록을 준다 (예: dispatch.unmet). 사유가 있거나 예외가
        나면 아무것도 옮기지 않으므로 다음 호출이 같은 선두부터 다시 본다. 실제 승인·출동은 부르는
        쪽의 일이고, 그 승인이 거부되면 finish() 로 진행 중 표시를 지운다.
        """
        problem = self._advance(now)
        if problem:
            return None, [problem]
        if self.active is not None:
            return None, ['active_mission']
        if not self._seen:
            return None, ['empty']
        target = next(iter(self._seen))
        reasons = check(target)
        if not isinstance(reasons, (list, tuple)):      # None 을 '문제 없음' 으로 읽지 않는다
            raise TypeError('check must return a list of reasons')
        if not reasons and (self.active is not None or self.waiting[:1] != (target,)):
            reasons = ['queue_changed']                 # check 가 대기열을 바꿨다
        if reasons:
            return None, list(reasons)
        del self._seen[target]
        self.active = target
        return target, []

    def finish(self, target):
        """진행 중 표시를 지운다. 그 대상이 진행 중이었으면 True. 재출동 제한은 다루지 않는다."""
        if target is None or target != self.active:
            return False
        self.active = None
        return True
