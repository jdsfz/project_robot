"""
로봇 위치 기록 (작업 49). ROS 의존 없음.

관제가 받은 로봇 위치를 로봇·출처별로 줄여서 메모리에 두고, 설정하면 SQLite 파일에도 남긴다.
받은 값만 적는다. 보간하거나 지어내지 않고, 정확도를 판단하지 않는다 (좌표계·출처·pose_valid를 그대로 싣는다).

TrackConfig    설정 값 검증 (0·음수·형식 오류는 ValueError)
TrackRecorder  표본 받기(add)·끊김 살피기(tick)·조회(query)·상태(view)·닫기(close)
TrackStore     SQLite 쓰기 흐름 (따로 도는 스레드 + 한도가 있는 대기열). 오류가 나면 저장만 멈춘다
build_track    표본 줄들을 구간 목록으로 나누고 최대 점 수에 맞춰 솎는다 (순수 함수)

표본 한 줄 = (t_ms, robot, source, frame, x, y, yaw, pose_valid, mission, pair, brk)
  t_ms        받은 때의 벽시계 (UTC Unix ms). 주기·끊김 판단은 단조 시계로 한다
  source      SOURCE_STATUS(로봇 상태 전문의 pose) 또는 SOURCE_ODOM(odom 입력)
  pose_valid  True·False(로봇 상태 전문 값) 또는 None(odom에는 그런 값이 없음)
  mission     그때의 임무 ID 또는 None
  pair        임무와 이 로봇의 짝 (R13). PAIR_ASSIGNED(이 로봇에 배정된 임무), PAIR_UNKNOWN(임무는 있으나 어느
              로봇의 것인지 모름: 추측해 붙이지 않고 이렇게 구분한다), PAIR_NONE(임무 없음, mission은 None)
  brk         이 줄에서 새 구간이 시작되는 까닭 ('' = 앞 줄에 이어짐). BRK_* 값

끊김(작업 49 R3): 입력이 gap_sec 넘게 멎었다가 다시 오면 그 줄에 BRK_INPUT_LOST를 붙인다. pose_valid가 거짓인
줄은 그대로 남기되 조회에서는 구간에 넣지 않고 빈 구간(invalid)으로 알린다. 관제가 새로 뜬 뒤의 첫 줄은
BRK_START다. 조회는 이 표식과 좌표계 변화에서 구간을 나눈다.

스레드: add·tick은 ROS 콜백 스레드, query·view는 웹 스레드에서 불린다. TrackRecorder._lock이 메모리 기록을,
TrackStore._lock이 대기열과 상태를 보호한다. SQLite 쓰기 연결은 쓰기 스레드만 쓴다. 조회는 읽기 전용 연결을
그때마다 따로 연다.
"""
from collections import deque
from dataclasses import dataclass
import math
import pathlib
import sqlite3
import threading
import time

SOURCE_STATUS = 'robot_status'
SOURCE_ODOM = 'odom'
SOURCES = (SOURCE_STATUS, SOURCE_ODOM)

BRK_START = 'console_start'        # 관제가 뜬 뒤 그 로봇·출처의 첫 표본
BRK_INPUT_LOST = 'input_lost'      # 입력이 gap_sec 넘게 멎었다가 다시 옴
BRK_CLOCK_BACK = 'clock_back'      # 벽시계가 앞 표본보다 뒤로 감 (시각 순서를 믿을 수 없음)
BRK_STORAGE_GAP = 'storage_gap'    # 파일에 쓰지 못하고 버린 표본이 앞에 있음 (파일에만 붙는다)
# 아래 셋은 조회할 때만 생긴다
BRK_RANGE = 'range_start'          # 조회 범위의 첫 점 (앞이 이어지는지는 범위 밖이라 모름)
BRK_POSE_INVALID = 'pose_invalid'  # 앞에 pose_valid가 거짓인 표본이 있었음
BRK_FRAME = 'frame_changed'        # 좌표계가 바뀜
BRK_MISSION = 'other_mission'      # 임무로 조회할 때 앞에 다른 임무(또는 임무 없음) 표본이 있었음
BRK_PAIR = 'pair_changed'          # 임무로 조회할 때 임무와 로봇의 짝 구분이 바뀜

PAIR_NONE, PAIR_ASSIGNED, PAIR_UNKNOWN = 'none', 'assigned', 'unknown'
PAIR_LABELS = {PAIR_NONE: '임무 없음', PAIR_ASSIGNED: '이 로봇에 배정된 임무',
               PAIR_UNKNOWN: '임무는 있으나 로봇 짝 모름'}

MODE_MEMORY, MODE_FILE, MODE_STOPPED = 'memory', 'file', 'stopped'
MODE_LABELS = {MODE_MEMORY: '메모리만 (파일 저장 꺼짐)', MODE_FILE: '파일 저장 중',
               MODE_STOPPED: '파일 저장 멈춤'}

DEFAULT_MAX_POINTS = 2000
MAX_MAX_POINTS = 20000
QUERY_ROW_LIMIT = 500000           # 한 번의 조회가 읽는 표본 줄 수 상한 (넘으면 범위를 줄이라고 알린다)
APPLICATION_ID = 0x54524B31        # 'TRK1': 이 파일이 위치 기록 파일임을 알아보는 값
SCHEMA_VERSION = 1
COLUMNS = 't_ms, robot, source, frame, x, y, yaw, pose_valid, mission, pair, brk'
SCHEMA = (
    'CREATE TABLE track_point ('
    ' id INTEGER PRIMARY KEY, t_ms INTEGER NOT NULL, robot TEXT NOT NULL, source TEXT NOT NULL,'
    ' frame TEXT NOT NULL, x REAL, y REAL, yaw REAL, pose_valid INTEGER, mission TEXT,'
    " pair TEXT NOT NULL DEFAULT 'none', brk TEXT NOT NULL DEFAULT '',"
    # 어느 실행(boot)이 몇 번째로 남긴 줄(seq)인지. 조회가 메모리에 있는 줄을 파일에서 다시 읽지 않게 가른다.
    # 시각으로 가르지 않는 까닭: 벽시계가 뒤로 가면 메모리의 줄이 「메모리에서 가장 이른 시각」보다 앞이 된다
    ' boot INTEGER, seq INTEGER)',
    'CREATE INDEX track_point_robot_t ON track_point (robot, t_ms)',
    # R13: (로봇 ID, 임무 ID)로 바로 찾는다. 임무 ID만으로 찾을 때는 두 번째 색인을 쓴다
    'CREATE INDEX track_point_robot_mission ON track_point (robot, mission, t_ms)',
    'CREATE INDEX track_point_mission ON track_point (mission, robot)',
    # 보관 규칙으로 앞이 잘려 일부만 남은 (로봇, 임무). cut_ms는 마지막으로 잘린 때(벽시계)
    'CREATE TABLE track_cut ('
    ' robot TEXT NOT NULL, mission TEXT NOT NULL, pair TEXT NOT NULL, cut_ms INTEGER NOT NULL,'
    ' PRIMARY KEY (robot, mission, pair))',
)
(I_T, I_ROBOT, I_SOURCE, I_FRAME, I_X, I_Y, I_YAW, I_VALID, I_MISSION, I_PAIR,
 I_BRK) = range(11)


def _positive(name, value, integer=False, allow_zero=False):
    """설정 값이 0보다 큰(allow_zero면 0 이상) 유한한 수인지 본다. 아니면 ValueError."""
    kinds = (int,) if integer else (int, float)
    if isinstance(value, bool) or not isinstance(value, kinds) or not math.isfinite(value):
        raise ValueError(f'{name}은 {"정수" if integer else "숫자"}여야 합니다: {value!r}')
    if value < 0 or (value == 0 and not allow_zero):
        raise ValueError(f'{name}은 0{" 이상" if allow_zero else "보다 커야"} 합니다: {value!r}')
    return value


@dataclass(frozen=True)
class TrackConfig:
    """위치 기록 설정. 기본값은 작업 49 지시서의 출발값이고 모두 설정으로 바꿀 수 있다."""

    db_path: str = ''             # 빈 값이면 파일을 쓰지 않는다
    rate_hz: float = 2.0          # 로봇·출처마다 초당 남기는 표본 수의 상한
    min_move_m: float = 0.02      # 직전에 남긴 표본에서 이만큼 움직였으면 남긴다
    min_turn_deg: float = 5.0     # 또는 이만큼 돌았으면
    keepalive_sec: float = 5.0    # 또는 이만큼 지났으면 (가만히 있어도)
    memory_min: float = 30.0      # 메모리에 두는 최근 구간
    keep_days: float = 7.0        # 파일 보관 기간
    max_mb: float = 200.0         # 파일 크기 한도
    queue_max: int = 5000         # 쓰기 대기열 한도 (넘으면 버리고 센다)

    def __post_init__(self):
        """값을 검증한다. 틀리면 어느 값이 왜 틀렸는지 적은 ValueError."""
        if not isinstance(self.db_path, str):
            raise ValueError(f'track_db_path는 글자여야 합니다: {self.db_path!r}')
        _positive('track_rate_hz', self.rate_hz)
        _positive('track_min_move_m', self.min_move_m, allow_zero=True)
        _positive('track_min_turn_deg', self.min_turn_deg, allow_zero=True)
        _positive('track_keepalive_sec', self.keepalive_sec)
        _positive('track_memory_min', self.memory_min)
        _positive('track_keep_days', self.keep_days)
        _positive('track_max_mb', self.max_mb)
        _positive('track_queue_max', self.queue_max, integer=True)


def check_db_path(path, mission_paths):
    """위치 기록 파일이 임무 서버 DB와 같은 파일이면 ValueError (임무 서버 DB에는 쓰지 않는다)."""
    if not path:
        return
    mine = pathlib.Path(path).expanduser().resolve()
    for other in mission_paths:
        if other and pathlib.Path(other).expanduser().resolve() == mine:
            raise ValueError(
                f'track_db_path가 임무 서버 DB 경로와 같습니다: {path!r} (관제는 임무 서버 DB에 쓰지 않습니다)')


def _finite(value):
    return (isinstance(value, (int, float)) and not isinstance(value, bool)
            and math.isfinite(value))


def _turn(a, b):
    """두 방향(rad)의 차이를 0..pi로."""
    d = abs(a - b) % (2.0 * math.pi)
    return min(d, 2.0 * math.pi - d)


class _Stream:
    """로봇·출처 하나의 줄이기 상태. TrackRecorder._lock 안에서만 쓴다."""

    def __init__(self):
        self.last_rx = None        # 마지막으로 받은 때 (단조 시계)
        self.kept = None           # 마지막으로 남긴 줄
        self.kept_mono = None
        self.pending = None        # 마지막으로 받았지만 남기지 않은 줄
        self.brk = BRK_START       # 다음에 남길 줄에 붙일 표식


class TrackRecorder:
    """로봇별 위치 표본을 줄여 메모리에 두고, 저장소가 있으면 넘긴다."""

    def __init__(self, config, robot_ids, gap_sec, store=None):
        """Gap_sec = {출처: 이 시간 넘게 멎으면 끊김으로 보는 초} (관제의 입력 단절 기한과 같은 값을 준다)."""
        self.config = config
        self.gap_sec = {source: float(gap_sec[source]) for source in SOURCES}
        self.store = store
        self._lock = threading.Lock()
        self._rows = {rid: deque() for rid in robot_ids}       # (단조 시각, 줄, 순번)
        self._seq = 0                                          # 남긴 줄의 순번 (이 실행 안에서 늘기만 한다)
        self._streams = {(rid, s): _Stream() for rid in robot_ids for s in SOURCES}
        self._rejected = {rid: 0 for rid in robot_ids}         # 숫자가 아니라 남기지 않은 표본 수
        # 메모리에 있는 (임무, 짝)별 줄 수와, 메모리 보관 시간으로 앞이 잘린 (임무, 짝)
        self._counts = {rid: {} for rid in robot_ids}
        self._cut = {rid: set() for rid in robot_ids}

    def add(self, robot_id, source, mono, wall, pose, frame, pose_valid=None, mission=None,
            pair=None):
        """
        받은 위치 하나를 넣는다. 남겼으면 True.

        pose = (x, y, yaw). pose_valid가 거짓이 아닌데 값이 유한한 숫자가 아니면 남기지 않고 센다.
        mono는 단조 시계(주기·끊김 판단), wall은 벽시계(저장 시각)다.
        mission은 그때의 임무 ID, pair는 그 임무와 이 로봇의 짝(PAIR_ASSIGNED·PAIR_UNKNOWN)이다. 부르는
        쪽이 받은 값으로 정한다. mission이 없으면 PAIR_NONE, mission만 주면 PAIR_ASSIGNED로 본다.
        """
        mission = mission or None
        if mission is None:
            pair = PAIR_NONE
        elif pair is None:
            pair = PAIR_ASSIGNED
        elif pair not in (PAIR_ASSIGNED, PAIR_UNKNOWN):
            raise ValueError(f'pair는 {PAIR_ASSIGNED} 또는 {PAIR_UNKNOWN}이어야 합니다: {pair!r}')
        valid = None if pose_valid is None else bool(pose_valid)
        if (robot_id, source) not in self._streams:
            return False
        if not all(_finite(v) for v in pose):
            if valid is not False:
                with self._lock:
                    self._rejected[robot_id] += 1
                return False
            pose = (None, None, None)   # 무효라고 온 값은 숫자가 아니어도 무효였다는 사실은 남긴다
        row = (int(wall * 1000), robot_id, source, str(frame), pose[0], pose[1], pose[2], valid,
               mission, pair, '')
        with self._lock:
            stream = self._streams[(robot_id, source)]
            if stream.last_rx is not None and mono - stream.last_rx > self.gap_sec[source]:
                self._close_segment(stream)
                stream.brk = stream.brk or BRK_INPUT_LOST
            elif stream.kept is not None and _mission_key(row) != _mission_key(stream.kept):
                # 임무가 바뀌었다 (R13 c): 앞 임무에서 마지막으로 받은 표본을 남겨 그 임무의 끝이 비지 않게 한다
                self._close_segment(stream)
            stream.last_rx = mono
            if not self._due(stream, row, mono):
                stream.pending = (mono, row)
                return False
            self._keep(stream, mono, row)
            self._evict(robot_id, mono)
        return True

    def _due(self, stream, row, mono):
        """이 줄을 남길 차례인지. 임무가 바뀐 줄은 늘 남기고, 그 밖에는 초당 상한 다음에 변화·경과를 본다."""
        kept = stream.kept
        if kept is None or stream.brk:
            return True
        if _mission_key(row) != _mission_key(kept):
            return True     # 임무별 구간의 처음이 비지 않게 한다 (R13 c: 줄이기보다 우선)
        elapsed = mono - stream.kept_mono
        if elapsed < 1.0 / self.config.rate_hz:
            return False
        if elapsed >= self.config.keepalive_sec:
            return True
        if (row[I_VALID], row[I_FRAME]) != (kept[I_VALID], kept[I_FRAME]):
            return True
        if row[I_X] is None or kept[I_X] is None:
            return False
        moved = math.hypot(row[I_X] - kept[I_X], row[I_Y] - kept[I_Y])
        turned = math.degrees(_turn(row[I_YAW], kept[I_YAW]))
        # 한도가 0이면 변화가 없어도 주기마다 남긴다
        return moved >= self.config.min_move_m or turned >= self.config.min_turn_deg

    def _keep(self, stream, mono, row):
        brk = stream.brk
        if not brk and stream.kept is not None and row[I_T] < stream.kept[I_T]:
            brk = BRK_CLOCK_BACK
        if brk:
            row = row[:I_BRK] + (brk,)
        stream.kept, stream.kept_mono, stream.pending, stream.brk = row, mono, None, ''
        self._seq += 1
        self._rows[row[I_ROBOT]].append((mono, row, self._seq))
        counts = self._counts[row[I_ROBOT]]
        counts[_mission_key(row)] = counts.get(_mission_key(row), 0) + 1
        if self.store is not None:
            self.store.put(row, self._seq)

    def _close_segment(self, stream):
        """끊기기 직전에 받은 표본이 남지 않았으면 남겨 구간의 끝 시각이 맞게 한다."""
        if stream.pending is not None:
            mono, row = stream.pending
            self._keep(stream, mono, row)

    def _evict(self, robot_id, mono):
        rows = self._rows[robot_id]
        limit = mono - self.config.memory_min * 60.0
        counts, cut = self._counts[robot_id], self._cut[robot_id]
        while rows and rows[0][0] < limit:
            key = _mission_key(rows.popleft()[1])
            counts[key] -= 1
            if counts[key] > 0:
                cut.add(key)        # 이 임무의 기록은 앞이 잘린 채 일부만 남았다
            else:
                del counts[key]
                cut.discard(key)

    def tick(self, mono):
        """주기적으로 부른다. 멎은 입력의 마지막 표본을 남기고 오래된 메모리 기록을 버린다."""
        with self._lock:
            for (_rid, source), stream in self._streams.items():
                if stream.last_rx is not None and mono - stream.last_rx > self.gap_sec[source]:
                    self._close_segment(stream)
            for rid in self._rows:
                self._evict(rid, mono)

    def _memory_rows(self, robot_id):
        """메모리의 (줄 목록, 첫 줄의 순번)을 돌려준다. 순번은 파일에서 겹치는 줄을 빼는 데 쓴다."""
        with self._lock:
            rows = self._rows.get(robot_id, ())
            return [item[1] for item in rows], (rows[0][2] if rows else None)

    def query(self, robot_id, since_ms=None, until_ms=None, mission=None, source=None,
              max_points=DEFAULT_MAX_POINTS):
        """
        한 로봇의 기록을 구간 목록으로 돌려준다 (build_track 결과에 조회 정보를 더한 dict).

        시각 범위(since_ms 이상, until_ms 미만) 또는 임무 ID 가운데 하나로 고른다. 둘 다 없으면 저장된 전부.
        모르는 로봇·기록 없음은 빈 목록이다. 읽을 줄이 QUERY_ROW_LIMIT을 넘으면 ValueError.
        """
        memory, first_seq = self._memory_rows(robot_id)
        rows, file_error, earliest = memory, '', (memory[0][I_T] if memory else None)
        used = MODE_MEMORY
        if self.store is not None and self.store.readable():
            # 메모리에 있는 줄(이 실행이 first_seq부터 남긴 것)은 파일에서 읽지 않는다. 시각이 아니라 순번으로
            # 가르므로 벽시계가 뒤로 가도 같은 줄이 두 번 나오지 않는다 (파일에는 쓰기 주기만큼 늦게 들어간다)
            try:
                older, file_first = self.store.read(robot_id, since_ms, until_ms, mission,
                                                    first_seq)
            except sqlite3.Error as error:
                file_error = f'파일을 읽지 못해 메모리 기록만 보냅니다: {error}'
            else:
                rows, used = older + memory, MODE_FILE
                if file_first is not None:
                    earliest = file_first if earliest is None else min(earliest, file_first)
        if mission is not None:
            times = [r[I_T] for r in rows if r[I_MISSION] == mission
                     and (source is None or r[I_SOURCE] == source)]
            since_ms, until_ms = (min(times), max(times) + 1) if times else (None, None)
            if not times:
                rows = []
        rows = [r for r in rows
                if (since_ms is None or r[I_T] >= since_ms)
                and (until_ms is None or r[I_T] < until_ms)
                and (source is None or r[I_SOURCE] == source)]
        if len(rows) > QUERY_ROW_LIMIT:
            raise ValueError(f'범위가 너무 넓습니다 (표본 {len(rows)}줄 > {QUERY_ROW_LIMIT}). 시각 범위를 줄이세요')
        out = build_track(rows, max_points, mission)
        out.update(robot=robot_id, source=source, mission=mission,
                   range={'since_ms': since_ms, 'until_ms': until_ms},
                   earliest_ms=earliest, read_from=used, file_error=file_error)
        if mission is not None:
            # 이 임무 ID가 이 로봇의 표본에 어떤 짝 구분으로 적혔는지 (배정됨·짝 모름)
            out['pairs'] = sorted({r[I_PAIR] for r in rows if r[I_MISSION] == mission})
        return out

    def query_mission(self, mission, source=None, max_points=DEFAULT_MAX_POINTS):
        """
        임무 ID만으로 찾는다 (R13 e): 그 임무 ID가 표본에 적힌 모든 로봇의 결과를 로봇별로 묶어 돌려준다.

        robots의 항목 하나는 query(로봇, mission=…)의 결과와 같다(max_points는 로봇마다 따로 적용).
        짝을 모르는 채 적힌 표본도 넣되 항목의 pairs와 점의 pair로 구분한다. 없는 임무면 빈 목록이다.
        """
        with self._lock:
            names = [rid for rid, counts in self._counts.items()
                     if any(key[0] == mission for key in counts)]
        file_error = ''
        if self.store is not None and self.store.readable():
            try:
                names += [r for r in self.store.robots(mission) if r not in names]
            except sqlite3.Error as error:
                file_error = f'파일을 읽지 못해 메모리 기록만 보냅니다: {error}'
        results = [self.query(rid, mission=mission, source=source, max_points=max_points)
                   for rid in sorted(names)]
        return {'mission': mission, 'source': source, 'file_error': file_error,
                'robots': [r for r in results if r['segments'] or r['invalid']]}

    def index(self, robot_id=None, since_ms=None, until_ms=None):
        """
        로봇별로 기록이 있는 임무 목록을 돌려준다 (R13 d).

        robots = {로봇 ID: [항목]}. 항목은 (임무 ID, 짝 구분)마다 하나이고 처음·끝 시각, 표본 수, 끊긴 구간 수,
        위치 무효 표본 수, 일부만 남았는지(partial)를 싣는다. 임무 없이 받은 표본도 mission이 None인 항목으로
        나온다. robot_id를 주면 그 로봇만, 시각 범위(since_ms 이상, until_ms 미만)를 주면 그 안의 표본만 센다.
        끊긴 구간 수는 그 임무의 첫 표본 뒤에 구간이 새로 시작된 횟수(입력 끊김·관제 재시작·시계 뒤로 감·
        파일에 못 쓴 구간)를 출처별로 세어 더한 값이다.
        """
        with self._lock:
            memory = {rid: [item[1] for item in rows] for rid, rows in self._rows.items()
                      if robot_id in (None, rid)}
            first_seq = {rid: rows[0][2] for rid, rows in self._rows.items() if rows}
            cuts = {rid: set(self._cut[rid]) for rid in memory}
        names = list(memory)
        if robot_id is not None and robot_id not in memory:
            names = [robot_id]
        use_file = self.store is not None and self.store.readable()
        file_error = ''
        if use_file and robot_id is None:
            try:
                names += [r for r in self.store.robots() if r not in names]
            except sqlite3.Error as error:
                use_file, file_error = False, f'파일을 읽지 못해 메모리 기록만 보냅니다: {error}'
        robots = {}
        for rid in names:
            rows = memory.get(rid, [])
            groups, cut = {}, cuts.get(rid, set())
            if use_file:
                # 메모리에 없는 줄만 파일에서 센다(순번으로 가른다). 파일이 있으면 「일부만 남음」도 파일 기준이다
                try:
                    stats, marks, cut = self.store.stats(
                        rid, since_ms, until_ms, first_seq.get(rid))
                except sqlite3.Error as error:
                    file_error = f'파일을 읽지 못해 메모리 기록만 보냅니다: {error}'
                else:
                    for key, source, count, first, last, bad in stats:
                        _index_add(groups, key, source, count, first, last, bad)
                    for key, source, t_ms in marks:
                        groups[key]['by_source'][source]['marks'].append(t_ms)
            for row in rows:
                if ((since_ms is None or row[I_T] >= since_ms)
                        and (until_ms is None or row[I_T] < until_ms)):
                    _index_add(groups, _mission_key(row), row[I_SOURCE], 1, row[I_T], row[I_T],
                               int(row[I_VALID] is False))
                    if row[I_BRK]:
                        groups[_mission_key(row)]['by_source'][row[I_SOURCE]]['marks'].append(
                            row[I_T])
            robots[rid] = _index_entries(groups, cut)
        return {'robots': robots, 'robot': robot_id,
                'range': {'since_ms': since_ms, 'until_ms': until_ms},
                'read_from': MODE_FILE if use_file else MODE_MEMORY, 'file_error': file_error}

    def view(self):
        """`/api/state`에 실을 상태. 파일 경로는 이름만 내보낸다."""
        with self._lock:
            robots = {}
            for rid, rows in self._rows.items():
                robots[rid] = {
                    'samples': len(rows),
                    'first_ms': min((item[1][I_T] for item in rows), default=None),
                    'last_ms': max((item[1][I_T] for item in rows), default=None),
                    'rejected': self._rejected[rid],
                }
        out = {
            'mode': MODE_MEMORY, 'mode_label': MODE_LABELS[MODE_MEMORY], 'reason': '',
            'file': None, 'dropped': 0, 'written': 0, 'queued': 0, 'file_robots': {},
            'memory_min': self.config.memory_min, 'keep_days': self.config.keep_days,
            'max_mb': self.config.max_mb, 'rate_hz': self.config.rate_hz, 'robots': robots,
        }
        if self.store is not None:
            out.update(self.store.view())
            out['mode_label'] = MODE_LABELS[out['mode']]
        return out

    def close(self, timeout=2.0):
        """남은 표본을 넘기고 저장소를 닫는다. 쓰기 스레드가 timeout 안에 끝났으면 True."""
        with self._lock:
            for stream in self._streams.values():
                self._close_segment(stream)
        return True if self.store is None else self.store.close(timeout)


def _mission_key(row):
    """줄의 (임무 ID, 짝 구분)."""
    return row[I_MISSION], row[I_PAIR]


def _index_add(groups, key, source, count, first, last, bad):
    """목록 집계에 (임무, 짝)·출처 하나의 줄 수·처음·끝 시각·무효 줄 수를 더한다."""
    group = groups.setdefault(key, {'by_source': {}})
    item = group['by_source'].setdefault(
        source, {'samples': 0, 'first_ms': first, 'last_ms': last, 'invalid_samples': 0,
                 'marks': []})
    item['samples'] += count
    item['invalid_samples'] += bad
    item['first_ms'], item['last_ms'] = min(item['first_ms'], first), max(item['last_ms'], last)


def _index_entries(groups, cut):
    """집계를 목록 항목으로 바꾼다 (처음 시각순). cut은 앞이 잘린 (임무, 짝)의 모음이다."""
    entries = []
    for (mission, pair), group in groups.items():
        by_source = {}
        for source, item in group['by_source'].items():
            marks = item.pop('marks')
            # 그 임무의 첫 표본에 붙은 표식은 임무 안의 끊김이 아니다
            item['breaks'] = sum(1 for t_ms in marks if t_ms > item['first_ms'])
            by_source[source] = item
        parts = list(by_source.values())
        entries.append({
            'mission': mission, 'pair': pair, 'pair_label': PAIR_LABELS[pair],
            'first_ms': min(i['first_ms'] for i in parts),
            'last_ms': max(i['last_ms'] for i in parts),
            'samples': sum(i['samples'] for i in parts),
            'breaks': sum(i['breaks'] for i in parts),
            'invalid_samples': sum(i['invalid_samples'] for i in parts),
            # 임무 없이 받은 표본은 하나의 임무가 아니라 「잘림」을 따지지 않는다
            'partial': mission is not None and (mission, pair) in cut,
            'by_source': by_source,
        })
    entries.sort(key=lambda e: (e['first_ms'], e['mission'] or ''))
    return entries


def _point(row):
    return {'t_ms': row[I_T], 'x': row[I_X], 'y': row[I_Y], 'yaw': row[I_YAW],
            'frame_id': row[I_FRAME], 'source': row[I_SOURCE], 'pose_valid': row[I_VALID],
            'mission': row[I_MISSION], 'pair': row[I_PAIR]}


def _thin(points, stride):
    """구간의 첫 점과 끝 점은 두고 사이를 stride 간격으로 고른다."""
    if stride <= 1 or len(points) <= 2:
        return points
    picked = points[:-1:stride]
    return picked + [points[-1]]


def build_track(rows, max_points=DEFAULT_MAX_POINTS, mission=None):
    """
    표본 줄(받은 순서)을 출처별 구간 목록으로 나눈다.

    구간은 이어진 점들이다. 줄의 brk 표식, pose_valid 거짓, 좌표계 변화, (임무 조회면) 다른 임무 표본과 짝 구분이
    바뀌는 곳에서 나눈다. 임무 조회의 구간에는 그 구간의 짝 구분(pair)을 싣는다.
    pose_valid가 거짓인 줄은 구간에 넣지 않고 invalid 목록(출처·처음·끝 시각·줄 수)으로 알린다.
    점이 max_points를 넘으면 구간마다 첫 점·끝 점은 두고 고르게 솎아 thinned를 참으로 한다. 구간이 너무 많아
    그래도 넘으면 구간을 끝 점만 남기고, 그래도 넘으면 앞에서부터 max_points까지만 보내고 truncated를 참으로 한다.
    """
    segments, invalid = [], []
    for source in SOURCES:
        current, why, bad = None, BRK_RANGE, None
        for row in rows:
            if row[I_SOURCE] != source:
                continue
            if row[I_BRK]:
                current, why = None, row[I_BRK]
            if mission is not None and row[I_MISSION] != mission:
                current, why, bad = None, BRK_MISSION, None
                continue
            if row[I_VALID] is False:
                if bad is None or row[I_BRK]:
                    bad = {'source': source, 'start_ms': row[I_T], 'end_ms': row[I_T], 'rows': 0}
                    invalid.append(bad)
                bad['end_ms'], bad['rows'] = row[I_T], bad['rows'] + 1
                current, why = None, BRK_POSE_INVALID
                continue
            bad = None
            if current is not None and current['frame_id'] != row[I_FRAME]:
                current, why = None, BRK_FRAME
            if current is not None and mission is not None and current['pair'] != row[I_PAIR]:
                current, why = None, BRK_PAIR
            if current is None:
                current = {'source': source, 'frame_id': row[I_FRAME], 'begin_reason': why,
                           'start_ms': row[I_T], 'end_ms': row[I_T], 'points': []}
                if mission is not None:
                    current['pair'] = row[I_PAIR]
                segments.append(current)
            current['points'].append(_point(row))
            current['end_ms'] = row[I_T]
    segments.sort(key=lambda s: s['start_ms'])
    total = sum(len(s['points']) for s in segments)
    for s in segments:
        s['total_points'] = len(s['points'])
    stride, truncated = 1, False
    if total > max_points:
        stride = -(-total // max_points)
        longest = max(len(s['points']) for s in segments)
        while stride < longest and sum(
                len(_thin(s['points'], stride)) for s in segments) > max_points:
            stride += 1
        for s in segments:
            s['points'] = _thin(s['points'], stride)
        if sum(len(s['points']) for s in segments) > max_points:
            for s in segments:
                s['points'] = s['points'][-1:]
        if len(segments) > max_points:
            segments, truncated = segments[:max_points], True
    return {
        'segments': segments, 'invalid': invalid, 'total_points': total,
        'returned_points': sum(len(s['points']) for s in segments),
        'max_points': max_points, 'thinned': stride > 1, 'stride': stride, 'truncated': truncated,
    }


def parse_max_points(text):
    """max_points 글자를 1..MAX_MAX_POINTS 정수로. 비면 기본값, 아니면 ValueError."""
    if text is None or text == '':
        return DEFAULT_MAX_POINTS
    if not text.isascii() or not text.isdigit() or not 1 <= int(text) <= MAX_MAX_POINTS:
        raise ValueError(f'max_points는 1~{MAX_MAX_POINTS} 정수여야 합니다: {text!r}')
    return int(text)


QUERY_KEYS = ('robot', 'since_ms', 'until_ms', 'mission', 'source', 'max_points')
MAX_NAME_CHARS = 128


def _query_ms(text, name):
    if text == '':
        return None
    if not text.isascii() or not text.isdigit() or len(text) > 15:
        raise ValueError(f'{name}은 UTC Unix ms(0 이상 15자리 이하 정수)여야 합니다: {text!r}')
    return int(text)


def parse_query(params):
    """
    GET /api/track의 인자(parse_qs 결과)를 TrackRecorder.query 인자 dict로 바꾼다. 틀리면 ValueError.

    robot이나 mission 가운데 하나는 꼭 있어야 한다. mission만 주면 robot_id가 None이다 (그 임무의 모든 로봇,
    R13 e). 시각 범위(since_ms 이상, until_ms 미만)와 mission은 함께 쓸 수 없다. robot만 주면 저장된 전부다.
    모르는 인자, 같은 인자가 두 번 온 것도 거부한다.
    """
    text = _query_text(params, QUERY_KEYS)
    mission = text['mission'] or None
    if not text['robot'] and mission is None:
        raise ValueError('robot이나 mission 가운데 하나는 있어야 합니다 (로봇 ID 또는 임무 ID)')
    since, until = _query_range(text)
    if mission is not None and (since is not None or until is not None):
        raise ValueError('mission과 시각 범위(since_ms·until_ms)는 함께 쓸 수 없습니다')
    return {'robot_id': text['robot'] or None, 'since_ms': since, 'until_ms': until,
            'mission': mission, 'source': check_source(text['source']),
            'max_points': parse_max_points(text['max_points'])}


INDEX_KEYS = ('robot', 'since_ms', 'until_ms')


def parse_index_query(params):
    """GET /api/track/index의 인자를 TrackRecorder.index 인자 dict로 바꾼다. 모두 선택이고 틀리면 ValueError."""
    text = _query_text(params, INDEX_KEYS)
    since, until = _query_range(text)
    return {'robot_id': text['robot'] or None, 'since_ms': since, 'until_ms': until}


def _query_text(params, keys):
    """parse_qs 결과에서 keys의 글자 값을 하나씩 꺼낸다. 모르는 인자·두 번 온 인자·너무 긴 이름은 ValueError."""
    unknown = sorted(set(params) - set(keys))
    if unknown:
        raise ValueError(f'모르는 인자: {", ".join(unknown)} (쓸 수 있는 것: {", ".join(keys)})')
    text = {}
    for name in keys:
        values = params.get(name, [''])
        if len(values) != 1:
            raise ValueError(f'{name}이 두 번 이상 왔습니다')
        text[name] = values[0]
    for name in ('robot', 'mission'):
        if len(text.get(name, '')) > MAX_NAME_CHARS:
            raise ValueError(f'{name}이 너무 깁니다 ({len(text[name])} > {MAX_NAME_CHARS})')
    return text


def _query_range(text):
    since, until = _query_ms(text['since_ms'], 'since_ms'), _query_ms(text['until_ms'], 'until_ms')
    if since is not None and until is not None and since >= until:
        raise ValueError(f'since_ms({since})는 until_ms({until})보다 작아야 합니다')
    return since, until


def check_source(text):
    """출처 인자를 검사한다. 비면 None(모든 출처), 모르는 값이면 ValueError."""
    if text is None or text == '':
        return None
    if text not in SOURCES:
        raise ValueError(f'source는 {" 또는 ".join(SOURCES)}이어야 합니다: {text!r}')
    return text


class TrackStore:
    """
    위치 기록 SQLite 파일. 쓰기는 따로 도는 스레드가 맡아 수신·HTTP 흐름을 막지 않는다.

    put은 대기열에 넣기만 한다(가득 차면 버리고 센다). 쓰기 스레드는 flush_sec마다 모아 쓰고, prune_sec마다
    보관 기간·크기 한도를 넘은 오래된 줄을 지운다. 열기·쓰기가 실패하면 저장을 멈추고 사유를 상태로 알리며
    retry_sec 뒤에 다시 연다 (그 사이 표본은 버리고 센다). 깨진 파일·다른 프로그램의 파일은 고치거나 지우지 않는다.
    """

    def __init__(self, config, clock=time.time, flush_sec=1.0, prune_sec=60.0, retry_sec=30.0,
                 busy_sec=1.0):
        """Clock은 보관 기간 판정에 쓰는 벽시계 함수다. 스레드는 start()가 띄운다."""
        self.path = pathlib.Path(config.db_path).expanduser()
        self.keep_ms = int(config.keep_days * 86400 * 1000)
        self.max_bytes = int(config.max_mb * 1024 * 1024)
        self.queue_max = config.queue_max
        self._clock, self._flush_sec, self._prune_sec = clock, flush_sec, prune_sec
        self._retry_sec, self._busy_sec = retry_sec, busy_sec
        # 이 실행의 표식. 파일을 다시 열어도 같은 값을 써서 이 실행이 쓴 줄을 알아본다
        self.boot = time.time_ns()
        self._lock = threading.Lock()
        self._queue = deque()          # (줄, 순번)
        self._wake = threading.Event()
        self._stop = False
        self._mode, self._reason = MODE_STOPPED, '아직 열지 않음'
        self._dropped = self._written = self._deleted = 0
        self._hole = False             # 버린 표본이 있어 다음에 받는 줄에 표식을 붙여야 함
        self._file_robots = {}         # 로봇별 {samples, first_ms}: 열 때와 지운 뒤에 다시 센다
        self._bytes = None
        self._conn = None              # 쓰기 스레드만 쓴다
        self._next_prune = self._next_retry = 0.0   # 단조 시각. 쓰기 스레드만 쓴다
        self._thread = threading.Thread(target=self._run, name='track_store', daemon=True)

    def start(self, thread=True):
        """
        파일을 한 번 열어 보고(실패해도 예외를 올리지 않는다) 쓰기 스레드를 띄운다.

        thread가 거짓이면 스레드를 띄우지 않는다. 그때는 부르는 쪽이 service()를 직접 돌린다 (시험용).
        """
        self._open()
        if thread:
            self._thread.start()
        return self

    # ---- 다른 스레드에서 부르는 것

    def put(self, row, seq=None):
        """
        표본 한 줄을 대기열에 넣는다. 저장이 멈췄거나 가득 찼으면 버리고 센다.

        seq는 기록기가 이 줄에 붙인 순번이다(늘기만 한다). 조회가 메모리에 있는 줄을 파일에서 빼는 데 쓴다.
        """
        with self._lock:
            if self._stop or self._mode != MODE_FILE or len(self._queue) >= self.queue_max:
                self._dropped += 1
                self._hole = True
                return False
            if self._hole:
                # 바로 앞에 파일에 못 쓴 표본이 있다: 이 줄에서 구간이 나뉘게 표시한다 (메모리 기록은 그대로)
                self._hole = False
                if not row[I_BRK]:
                    row = row[:I_BRK] + (BRK_STORAGE_GAP,)
            self._queue.append((row, seq))
        return True

    def readable(self):
        """조회가 파일을 읽어도 되는 상태인지 (저장이 멈췄으면 메모리만 쓴다)."""
        with self._lock:
            return self._mode == MODE_FILE

    def _not_in_memory(self, where, args, skip_seq):
        """이 실행이 skip_seq번째부터 남긴 줄(메모리에 있다)을 빼는 조건을 더한다."""
        if skip_seq is not None:
            where.append('(boot IS NOT ? OR seq IS NULL OR seq < ?)')
            args.extend((self.boot, skip_seq))

    def read(self, robot_id, since_ms, until_ms, mission, skip_seq=None):
        """
        읽기 전용 연결로 한 로봇의 줄을 넣은 순서대로 읽는다. (줄 목록, 파일에서 가장 이른 시각)을 돌려준다.

        skip_seq가 있으면 이 실행이 그 순번부터 남긴 줄은 읽지 않는다 (메모리에 있다). 임무로 고를 때는 그 임무 표본의
        처음~끝 시각 사이를 모두 읽어 사이에 낀 다른 표본에서 구간이 나뉘게 한다. sqlite3.Error는 그대로 올린다.
        """
        conn = self._read_only()
        try:
            first = conn.execute('SELECT MIN(t_ms) FROM track_point WHERE robot = ?',
                                 (robot_id,)).fetchone()[0]
            if mission is not None:
                since_ms, until = conn.execute(
                    'SELECT MIN(t_ms), MAX(t_ms) FROM track_point WHERE robot = ? AND mission = ?',
                    (robot_id, mission)).fetchone()
                if since_ms is None:
                    return [], first
                until_ms = until + 1
            where, args = ['robot = ?'], [robot_id]
            for clause, value in (('t_ms >= ?', since_ms), ('t_ms < ?', until_ms)):
                if value is not None:
                    where.append(clause)
                    args.append(value)
            self._not_in_memory(where, args, skip_seq)
            cursor = conn.execute(
                f'SELECT {COLUMNS} FROM track_point WHERE {" AND ".join(where)} ORDER BY id'
                f' LIMIT {QUERY_ROW_LIMIT + 1}', args)
            rows = [r[:I_VALID] + (None if r[I_VALID] is None else bool(r[I_VALID]),)
                    + r[I_VALID + 1:] for r in cursor]
            return rows, first
        finally:
            conn.close()

    def _read_only(self):
        return sqlite3.connect(self.path.resolve().as_uri() + '?mode=ro', uri=True,
                               timeout=self._busy_sec)

    def robots(self, mission=None):
        """파일에 기록이 있는 로봇 ID 목록. mission을 주면 그 임무 ID가 적힌 로봇만 (R13 e)."""
        conn = self._read_only()
        try:
            if mission is None:
                cursor = conn.execute('SELECT DISTINCT robot FROM track_point')
            else:
                cursor = conn.execute('SELECT DISTINCT robot FROM track_point WHERE mission = ?',
                                      (mission,))
            return sorted(r[0] for r in cursor)
        finally:
            conn.close()

    def stats(self, robot_id, since_ms, until_ms, skip_seq=None):
        """
        한 로봇의 (임무, 짝)·출처별 집계를 읽는다 (R13 d). (집계, 표식, 잘린 것)을 돌려준다.

        집계 = [((임무, 짝), 출처, 줄 수, 처음 시각, 끝 시각, 무효 줄 수)], 표식 = 구간이 새로 시작된 줄의
        [((임무, 짝), 출처, 시각)], 잘린 것 = 보관 규칙으로 앞이 잘린 (임무, 짝)의 모음.
        skip_seq가 있으면 이 실행이 그 순번부터 남긴 줄은 세지 않는다 (메모리에 있다). sqlite3.Error는 그대로 올린다.
        """
        where, args = ['robot = ?'], [robot_id]
        for clause, value in (('t_ms >= ?', since_ms), ('t_ms < ?', until_ms)):
            if value is not None:
                where.append(clause)
                args.append(value)
        self._not_in_memory(where, args, skip_seq)
        where = ' AND '.join(where)
        conn = self._read_only()
        try:
            stats = [((m, pair), source, count, first, last, bad or 0)
                     for m, pair, source, count, first, last, bad in conn.execute(
                         'SELECT mission, pair, source, COUNT(*), MIN(t_ms), MAX(t_ms),'
                         f' SUM(pose_valid = 0) FROM track_point WHERE {where}'
                         ' GROUP BY mission, pair, source', args)]
            marks = [((m, pair), source, t_ms) for m, pair, source, t_ms in conn.execute(
                f"SELECT mission, pair, source, t_ms FROM track_point WHERE {where} AND brk != ''",
                args)]
            cut = {(m, pair) for m, pair in conn.execute(
                'SELECT mission, pair FROM track_cut WHERE robot = ?', (robot_id,))}
            return stats, marks, cut
        finally:
            conn.close()

    def view(self):
        """상태 dict. 파일은 이름만 싣는다 (경로 전체는 내보내지 않는다)."""
        with self._lock:
            return {
                'mode': self._mode, 'reason': self._reason, 'file': self.path.name,
                'dropped': self._dropped, 'written': self._written, 'deleted': self._deleted,
                'queued': len(self._queue), 'file_bytes': self._bytes,
                'file_robots': {k: dict(v) for k, v in self._file_robots.items()},
            }

    def close(self, timeout=2.0):
        """남은 것을 쓰고 닫는다. 쓰기 스레드가 timeout 안에 끝났으면 True."""
        with self._lock:
            already, self._stop = self._stop, True
        if self._thread.ident is None:
            # 스레드를 띄우지 않았다: 여기서 바로 쓰고 닫는다
            if not already:
                self.service(time.monotonic(), stop=True)
            return True
        self._wake.set()
        self._thread.join(timeout)
        return not self._thread.is_alive()

    # ---- 쓰기 스레드

    def _set(self, mode, reason=''):
        with self._lock:
            self._mode, self._reason = mode, reason

    def _fail(self, what, error):
        """저장을 멈춘다. 연결을 닫고 대기열을 버린다(센다)."""
        if self._conn is not None:
            try:
                self._conn.close()
            except sqlite3.Error:
                pass   # 이미 못 쓰는 연결이다. 닫기 실패는 더 할 것이 없다
            self._conn = None
        with self._lock:
            self._mode, self._reason = MODE_STOPPED, f'{what}: {error}'
            self._dropped += len(self._queue)
            self._hole = self._hole or bool(self._queue)
            self._queue.clear()

    def _open(self):
        """파일을 열고 처음이면 표를 만든다. 위치 기록 파일이 아니면 건드리지 않고 멈춘다."""
        try:
            # 처음 여는 것만 start()를 부른 스레드가 하고(쓰기 스레드를 띄우기 전), 그 뒤는 쓰기 스레드만 쓴다
            conn = sqlite3.connect(self.path, timeout=self._busy_sec, isolation_level=None,
                                   check_same_thread=False)
        except sqlite3.Error as error:
            self._fail('파일을 열 수 없음', error)
            return False
        self._conn = conn
        try:
            tables = conn.execute("SELECT COUNT(*) FROM sqlite_master WHERE type = 'table'"
                                  ).fetchone()[0]
            app = conn.execute('PRAGMA application_id').fetchone()[0]
            version = conn.execute('PRAGMA user_version').fetchone()[0]
            if tables == 0 and app == 0:
                conn.execute('PRAGMA auto_vacuum = INCREMENTAL')   # 표를 만들기 전에만 먹는다
                conn.execute('BEGIN IMMEDIATE')
                for statement in SCHEMA:
                    conn.execute(statement)
                conn.execute(f'PRAGMA application_id = {APPLICATION_ID}')
                conn.execute(f'PRAGMA user_version = {SCHEMA_VERSION}')
                conn.execute('COMMIT')
            elif app != APPLICATION_ID:
                raise sqlite3.DatabaseError('위치 기록 파일이 아닌 다른 SQLite 파일 (쓰지 않음)')
            elif version != SCHEMA_VERSION:
                raise sqlite3.DatabaseError(
                    f'모르는 위치 기록 형식 {version} (이 관제는 {SCHEMA_VERSION}만 씀)')
            conn.execute('PRAGMA journal_mode = WAL')     # 쓰는 동안에도 조회가 읽을 수 있게
            conn.execute('PRAGMA synchronous = NORMAL')
            self._recount()
        except sqlite3.Error as error:
            self._fail('파일을 쓸 수 없음', error)
            return False
        self._set(MODE_FILE)
        return True

    def _recount(self):
        rows = self._conn.execute(
            'SELECT robot, COUNT(*), MIN(t_ms) FROM track_point GROUP BY robot').fetchall()
        size = self._used_bytes()
        with self._lock:
            self._file_robots = {r: {'samples': n, 'first_ms': first} for r, n, first in rows}
            self._bytes = size

    def _used_bytes(self):
        page, pages, free = (self._conn.execute(f'PRAGMA {name}').fetchone()[0]
                             for name in ('page_size', 'page_count', 'freelist_count'))
        return page * (pages - free)

    def _write(self):
        """대기열을 비워 한 번에 쓴다. 쓴 줄 수를 돌려준다."""
        with self._lock:
            batch = [row + (self.boot if seq is not None else None, seq)
                     for row, seq in self._queue]
            self._queue.clear()
        if not batch:
            return 0
        try:
            self._conn.execute('BEGIN IMMEDIATE')
            self._conn.executemany(
                f'INSERT INTO track_point ({COLUMNS}, boot, seq)'
                ' VALUES (?,?,?,?,?,?,?,?,?,?,?,?,?)', batch)
            self._conn.execute('COMMIT')
        except sqlite3.Error as error:
            with self._lock:
                self._dropped += len(batch)
                self._hole = True
            self._fail('쓰기 실패', error)
            return 0
        with self._lock:
            self._written += len(batch)
            for row in batch:
                item = self._file_robots.setdefault(row[I_ROBOT],
                                                    {'samples': 0, 'first_ms': row[I_T]})
                item['samples'] += 1
                item['first_ms'] = min(item['first_ms'], row[I_T])
        return len(batch)

    def _prune(self):
        """
        보관 기간을 넘은 줄을 지우고, 크기 한도를 넘으면 오래 넣은 것부터 지운다.

        지운 줄의 (로봇, 임무)에 남은 줄이 있으면 track_cut에 적어 목록이 「일부만 남음」을 알리게 한다 (R13 f).
        """
        try:
            now_ms = int(self._clock() * 1000)
            touched = set(self._conn.execute(
                'SELECT DISTINCT robot, mission, pair FROM track_point'
                ' WHERE t_ms < ? AND mission IS NOT NULL', (now_ms - self.keep_ms,)))
            deleted = self._conn.execute('DELETE FROM track_point WHERE t_ms < ?',
                                         (now_ms - self.keep_ms,)).rowcount
            for _ in range(200):
                if self._used_bytes() <= self.max_bytes:
                    break
                total = self._conn.execute('SELECT COUNT(*) FROM track_point').fetchone()[0]
                if total == 0:
                    break
                # 한 번에 5%(적어도 100줄)씩 지워 한도 근처에서 매번 조금씩 지우지 않게 한다
                step = max(100, total // 20)
                touched.update(self._conn.execute(
                    'SELECT DISTINCT robot, mission, pair FROM track_point'
                    ' WHERE mission IS NOT NULL AND id IN'
                    ' (SELECT id FROM track_point ORDER BY id LIMIT ?)', (step,)))
                deleted += self._conn.execute(
                    'DELETE FROM track_point WHERE id IN'
                    ' (SELECT id FROM track_point ORDER BY id LIMIT ?)', (step,)).rowcount
            if deleted:
                self._conn.execute('BEGIN IMMEDIATE')
                self._conn.executemany(
                    'INSERT OR REPLACE INTO track_cut (robot, mission, pair, cut_ms)'
                    ' VALUES (?,?,?,?)', [key + (now_ms,) for key in sorted(touched)])
                # 줄이 하나도 남지 않은 임무는 목록에도 나오지 않으므로 잘림 표시도 지운다
                self._conn.execute(
                    'DELETE FROM track_cut WHERE NOT EXISTS (SELECT 1 FROM track_point p'
                    ' WHERE p.robot = track_cut.robot AND p.mission = track_cut.mission'
                    ' AND p.pair = track_cut.pair)')
                self._conn.execute('COMMIT')
                # 지운 자리를 파일에서 돌려준다. 끝까지 읽어야 모든 빈 쪽이 풀린다 (한 번 읽을 때 한 쪽씩)
                self._conn.execute('PRAGMA incremental_vacuum').fetchall()
            self._recount()
        except sqlite3.Error as error:
            self._fail('보관 정리 실패', error)
            return
        with self._lock:
            self._deleted += deleted

    def service(self, mono, stop=False):
        """
        쓰기 흐름의 한 바퀴: (멈춰 있으면 다시 열기) → 대기열 쓰기 → 때가 되면 보관 정리. stop이면 닫는다.

        쓰기 스레드가 부른다. 스레드를 띄우지 않았을 때만 다른 곳에서 불러도 된다. mono는 단조 시계다.
        """
        if self._conn is None and not stop and mono >= self._next_retry:
            self._open()
        opened = self._conn is not None
        if self._conn is not None:
            self._write()
        if self._conn is not None and (mono >= self._next_prune or stop):
            self._next_prune = mono + self._prune_sec
            self._prune()
        if self._conn is None and (opened or mono >= self._next_retry):
            # 방금 실패했다: retry_sec 뒤에 다시 연다 (그 사이 표본은 버리고 센다)
            self._next_retry = mono + self._retry_sec
        if not stop:
            return
        if self._conn is not None:
            try:
                self._conn.execute('PRAGMA wal_checkpoint(TRUNCATE)')
                self._conn.close()
            except sqlite3.Error:
                pass   # 닫는 중이다. 이미 쓴 것은 파일에 있다
            self._conn = None
        with self._lock:
            if self._mode == MODE_FILE:
                self._mode, self._reason = MODE_STOPPED, '닫음'

    def _run(self):
        while True:
            self._wake.wait(self._flush_sec)
            self._wake.clear()
            with self._lock:
                stop = self._stop
            self.service(time.monotonic(), stop)
            if stop:
                break

    def flush_now(self):
        """쓰기 스레드를 바로 깨운다 (시험·종료용)."""
        self._wake.set()
