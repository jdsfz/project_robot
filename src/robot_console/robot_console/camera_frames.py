"""
카메라 프레임 저장소와 새 프레임 대기 (ROS 불필요, 작업 15 · C-D2 「D 수용 12-21」).

- 로봇마다 받은 프레임에 번호를 붙인다(1부터 증가). 노드를 다시 띄우면 1부터 다시 시작한다.
- JPEG 변환은 프레임 하나에 한 번만 한다(마지막 1개 캐시). 브라우저가 여러 개여도 다시 변환하지 않는다.
- `wait_frame(after, wait_sec)`은 번호가 after와 다른 프레임이 있으면 바로, 없으면 wait_sec까지
  threading.Condition으로 기다린다(바쁜 대기 없음). 기다리는 동안 저장소 잠금은 놓는다.
"""
from collections import deque
import threading
import time

RX_WINDOW_SEC = 3.0     # 수신 Hz를 재는 최근 구간
AFTER_MAX_DIGITS = 18   # after에 허용하는 자릿수 (C-D2 표 3)

RESULT_FRAME = 'frame'    # 프레임을 줌
RESULT_EMPTY = 'empty'    # 프레임이 없거나 기한 안에 새 프레임이 없음 (204)


def parse_after(text):
    """
    쿼리의 after 값을 정수로 바꾼다. 0 이상 18자리 이하 ASCII 숫자가 아니면 ValueError.

    int()는 '-1'·'+5'·' 5'·'1_0'·전각 숫자도 받아들이므로 직접 검사한다.
    """
    if not (text.isascii() and text.isdigit()) or len(text) > AFTER_MAX_DIGITS:
        raise ValueError(f'after는 0 이상 {AFTER_MAX_DIGITS}자리 이하 정수여야 합니다: {text!r}')
    return int(text)


class FrameStore:
    """로봇 ID별 마지막 프레임·번호·수신 시각."""

    def __init__(self, robot_ids, rx_window=RX_WINDOW_SEC):
        self._cond = threading.Condition()
        self._frames = {rid: None for rid in robot_ids}     # (seq, msg)
        self._seq = {rid: 0 for rid in robot_ids}
        self._times = {rid: deque() for rid in robot_ids}   # 최근 수신 monotonic 시각
        self._cache = {rid: None for rid in robot_ids}      # (seq, jpg, reason)
        self._convert_lock = {rid: threading.Lock() for rid in robot_ids}
        self.rx_window = rx_window
        self.conversions = 0    # 시험·측정용: JPEG 변환을 실제로 한 횟수

    def known(self, robot_id):
        return robot_id in self._frames

    def put(self, robot_id, msg, now=None):
        """프레임 하나를 저장하고 기다리는 요청을 깨운다. 새 번호를 돌려준다."""
        now = time.monotonic() if now is None else now
        with self._cond:
            self._seq[robot_id] += 1
            seq = self._seq[robot_id]
            self._frames[robot_id] = (seq, msg)
            times = self._times[robot_id]
            times.append(now)
            while times and now - times[0] > self.rx_window:
                times.popleft()
            self._cond.notify_all()
            return seq

    def latest(self, robot_id):
        """(번호, 메시지) 또는 None."""
        with self._cond:
            return self._frames[robot_id]

    def wait_frame(self, robot_id, after, wait_sec):
        """
        번호가 after와 다른 프레임을 (RESULT_FRAME, seq, msg)로, 기한까지 없으면 (RESULT_EMPTY,).

        after가 서버 번호보다 크면(노드를 다시 띄운 경우) 다르므로 기다리지 않고 마지막 프레임을 준다.
        우연히 같은 번호면 다음 프레임까지 기다린다.
        """
        deadline = time.monotonic() + wait_sec
        with self._cond:
            while True:
                item = self._frames[robot_id]
                if item is not None and item[0] != after:
                    return (RESULT_FRAME, item[0], item[1])
                left = deadline - time.monotonic()
                if left <= 0:
                    return (RESULT_EMPTY,)
                self._cond.wait(left)

    def jpeg(self, robot_id, seq, msg, convert):
        """
        프레임 seq의 JPEG. 마지막 1개만 캐시하며 변환은 번호당 한 번.

        convert(msg) → (바이트 또는 None, 실패 이유 또는 None). 실패도 캐시한다(같은 프레임을
        다시 변환하지 않음).
        """
        with self._convert_lock[robot_id]:
            cached = self._cache[robot_id]
            if cached is not None and cached[0] == seq:
                return cached[1], cached[2]
            jpg, reason = convert(msg)
            self.conversions += 1
            self._cache[robot_id] = (seq, jpg, reason)
            return jpg, reason

    def rx_hz(self, robot_id, now=None):
        """최근 구간의 수신 주기(Hz). 표본이 둘 미만이거나 구간 안에 없으면 None."""
        now = time.monotonic() if now is None else now
        with self._cond:
            times = [t for t in self._times[robot_id] if now - t <= self.rx_window]
        if len(times) < 2 or times[-1] <= times[0]:
            return None
        return round((len(times) - 1) / (times[-1] - times[0]), 1)
