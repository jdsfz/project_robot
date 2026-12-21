"""
Pure measurement helpers for performance_monitor (no ROS import; unit-testable).

All timing uses a monotonic clock passed in by the caller (seconds, float).
Every buffer is bounded (deque maxlen) so a long run or a flood cannot grow memory.
Values that cannot be measured are None and shown as 'NA'; proxy values say so in
their label. Thresholds here are C provisional values, not agreed with other parts.
"""
from collections import deque
import json
import math
import re
import struct

NA = 'NA'
MAX_SAMPLES = 4096          # per-topic arrival buffer bound (C provisional)
MAX_TEXT = 65536            # longer telemetry texts are rejected unread (C provisional)
MAX_PERF_MS = 86_400_000.0  # a perf value above one day is treated as malformed
_SEQ = re.compile(r'[0-9]{1,18}')            # ASCII digits only ('²'.isdigit() is True)
_TOKEN = re.compile(r'[0-9A-Za-z_.:-]{1,64}')


def check_options(opts):
    """
    Reject bad numeric options before any thread, file or subscription starts.

    opts: {name: value}. duration_sec may be 0 (run until Ctrl+C); the rest must be
    finite and > 0; max_processes must be an int >= 1. Raises ValueError naming all.
    """
    bad = []
    for name, v in opts.items():
        ok = isinstance(v, (int, float)) and not isinstance(v, bool) and math.isfinite(v)
        if name == 'max_processes':
            ok = ok and float(v).is_integer() and v >= 1
        elif name == 'duration_sec':
            ok = ok and v >= 0
        else:
            ok = ok and v > 0
        if not ok:
            bad.append(f'{name}={v!r}')
    if bad:
        raise ValueError('bad option(s): ' + ', '.join(bad) +
                         ' (duration_sec >= 0, max_processes integer >= 1, others > 0)')


def fmt(value, digits=1, unit=''):
    """Format a number or 'NA' for None."""
    if value is None:
        return NA
    if isinstance(value, float) and not math.isfinite(value):
        return NA
    return f'{value:.{digits}f}{unit}'


class RateStats:
    """
    Arrival rate, interval jitter and gaps of one topic over a sliding window.

    window_sec: seconds of arrivals kept for rate/jitter. gap_sec: an interval longer
    than this counts as a gap. stale_sec: no message for this long -> 'stale'.
    """

    def __init__(self, window_sec=5.0, gap_sec=1.0, stale_sec=2.0, maxlen=MAX_SAMPLES):
        self.window = float(window_sec)
        self.gap_sec = float(gap_sec)
        self.stale_sec = float(stale_sec)
        self.times = deque(maxlen=maxlen)
        self.count = 0          # total messages since start
        self.gaps = 0           # total intervals > gap_sec since start
        self.max_gap = None     # longest interval since start (s)
        self.last = None

    def add(self, now):
        """Record one arrival at monotonic time now."""
        if self.last is not None:
            dt = now - self.last
            if dt > self.gap_sec:
                self.gaps += 1
            if self.max_gap is None or dt > self.max_gap:
                self.max_gap = dt
        self.last = now
        self.count += 1
        self.times.append(now)

    def _trim(self, now):
        while self.times and now - self.times[0] > self.window:
            self.times.popleft()

    def status(self, now):
        """'never', 'stale' or 'ok'."""
        if self.last is None:
            return 'never'
        return 'stale' if now - self.last > self.stale_sec else 'ok'

    def snapshot(self, now):
        """Rate (Hz), interval mean/std/max (ms) in the window, age (s), totals."""
        self._trim(now)
        t = list(self.times)
        hz = mean_ms = std_ms = max_ms = None
        if len(t) >= 2:
            span = t[-1] - t[0]
            if span > 0:
                hz = (len(t) - 1) / span
            dts = [(b - a) * 1000.0 for a, b in zip(t, t[1:])]
            mean_ms = sum(dts) / len(dts)
            std_ms = math.sqrt(sum((d - mean_ms) ** 2 for d in dts) / len(dts))
            max_ms = max(dts)
        if self.status(now) != 'ok':
            hz = 0.0 if self.last is not None else None
        return {
            'status': self.status(now), 'hz': hz, 'mean_ms': mean_ms, 'jitter_ms': std_ms,
            'max_ms': max_ms, 'age_s': None if self.last is None else now - self.last,
            'count': self.count, 'gaps': self.gaps,
            'max_gap_ms': None if self.max_gap is None else self.max_gap * 1000.0,
        }


class HeartbeatStats:
    """
    /mission/heartbeat '<session> <seq>' text: rate plus sequence drops and resets.

    A session change or a lower seq counts as a reset (C restart); a jump of more than
    one counts the missing numbers as dropped. Malformed texts are counted in bad and do
    not count as arrivals, so they never keep the signal looking alive.
    """

    def __init__(self, **rate_kw):
        self.rate = RateStats(**rate_kw)
        self.session = None
        self.seq = None
        self.dropped = 0
        self.resets = 0
        self.bad = 0

    def add(self, now, text):
        """Record one heartbeat text received at monotonic time now."""
        parts = text.split(' ') if isinstance(text, str) and len(text) <= 128 else []
        if len(parts) != 2 or not _TOKEN.fullmatch(parts[0]) or not _SEQ.fullmatch(parts[1]):
            self.bad += 1
            return
        self.rate.add(now)
        session, seq = parts[0], int(parts[1])
        if self.session is not None:
            if session != self.session or seq < self.seq:
                self.resets += 1
            elif seq > self.seq + 1:
                self.dropped += seq - self.seq - 1
        self.session, self.seq = session, seq

    def snapshot(self, now):
        """Rate snapshot plus session, seq, dropped, resets, bad."""
        snap = self.rate.snapshot(now)
        snap.update(session=self.session, seq=self.seq, dropped=self.dropped,
                    resets=self.resets, bad=self.bad)
        return snap


def parse_clock_cdr(raw):
    """
    Read sec, nanosec from a serialized rosgraph_msgs/Clock (CDR) without rclpy.

    Layout: 4-byte encapsulation header (byte 1: 0 big, 1 little endian), int32 sec,
    uint32 nanosec. Returns seconds as float or None when the bytes do not fit.
    """
    if raw is None or len(raw) < 12:
        return None
    endian = '<' if raw[1] & 1 else '>'
    sec, nsec = struct.unpack_from(endian + 'iI', raw, 4)
    if nsec >= 1_000_000_000:
        return None
    return sec + nsec * 1e-9


class ClockRtf:
    """
    Gazebo real-time factor from /clock: sim seconds advanced per monotonic second.

    Keeps (wall, sim) pairs in the window; a sim time that goes back (world reset)
    clears the window and counts a reset. A /clock that stops shows stale, RTF 0.
    """

    def __init__(self, window_sec=5.0, stale_sec=2.0, maxlen=MAX_SAMPLES):
        self.window = float(window_sec)
        self.stale_sec = float(stale_sec)
        self.pairs = deque(maxlen=maxlen)
        self.resets = 0
        self.last_wall = None
        self.last_sim = None
        self.count = 0

    def add(self, wall, sim):
        """Record one /clock sample (wall = monotonic s, sim = sim s)."""
        if sim is None:
            return
        if self.last_sim is not None and sim < self.last_sim:
            self.resets += 1
            self.pairs.clear()
        self.last_wall, self.last_sim = wall, sim
        self.count += 1
        self.pairs.append((wall, sim))

    def snapshot(self, now):
        """RTF, sim time, clock message rate, age, resets."""
        while self.pairs and now - self.pairs[0][0] > self.window:
            self.pairs.popleft()
        rtf = hz = None
        if len(self.pairs) >= 2:
            (w0, s0), (w1, s1) = self.pairs[0], self.pairs[-1]
            if w1 > w0:
                rtf = (s1 - s0) / (w1 - w0)
                hz = (len(self.pairs) - 1) / (w1 - w0)
        age = None if self.last_wall is None else now - self.last_wall
        status = 'never' if age is None else ('stale' if age > self.stale_sec else 'ok')
        if status == 'stale':
            rtf, hz = 0.0, 0.0
        return {'status': status, 'rtf': rtf, 'hz': hz, 'sim_s': self.last_sim,
                'age_s': age, 'resets': self.resets, 'count': self.count}


PERF_KEYS = ('tick_ms', 'tick_gap_ms', 'tcp_queue_ms', 'tcp_process_ms')


def parse_perf(text):
    """
    Read C mission/performance JSON. Returns ({key: float or None}, error or None).

    Each key is an interval maximum in ms or null (nothing measured in that interval).
    Missing keys are None; non-numbers, negatives, non-finite values, values above
    MAX_PERF_MS and texts longer than MAX_TEXT are rejected.
    """
    if not isinstance(text, str) or len(text) > MAX_TEXT:
        return None, 'too long or not text'
    try:
        data = json.loads(text)
    except (TypeError, ValueError) as e:
        return None, f'json: {e}'
    if not isinstance(data, dict):
        return None, 'not an object'
    out = {}
    for key in PERF_KEYS:
        v = data.get(key)
        if v is None:
            out[key] = None
        elif isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v) \
                or not 0 <= v <= MAX_PERF_MS:
            return None, f'{key}={str(v)[:40]}'
        else:
            out[key] = float(v)
    return out, None


class PerfStats:
    """
    Latest and run-maximum of each mission/performance key, plus rate and errors.

    Only valid texts count as arrivals: a stream of malformed texts goes stale and its
    last valid values are hidden, instead of looking fresh.
    """

    def __init__(self, **rate_kw):
        self.rate = RateStats(**rate_kw)
        self.last = {k: None for k in PERF_KEYS}
        self.peak = {k: None for k in PERF_KEYS}
        self.errors = 0
        self.last_error = None

    def add(self, now, text):
        """Record one JSON text received at monotonic time now."""
        values, err = parse_perf(text)
        if err:
            self.errors += 1
            self.last_error = err
            return
        self.rate.add(now)
        self.last = values
        for k, v in values.items():
            if v is not None and (self.peak[k] is None or v > self.peak[k]):
                self.peak[k] = v

    def snapshot(self, now):
        """Rate snapshot plus last/peak values; last values are None when stale."""
        snap = self.rate.snapshot(now)
        fresh = snap['status'] == 'ok'
        snap.update({k: (self.last[k] if fresh else None) for k in PERF_KEYS})
        snap.update({f'{k}_peak': self.peak[k] for k in PERF_KEYS})
        snap.update(errors=self.errors, last_error=self.last_error)
        return snap


STATE_FIELDS = ('phase', 'mission_id', 'open', 'auto_on', 'a_ready', 'estop')


def parse_state(text):
    """
    Pick display fields from C mission_state JSON. Returns (dict, error or None).

    Keys follow mission_bridge.mission_state (phase, mission_id, open, auto_on, a_ready,
    estop) and mission_node (d_link). Long strings are cut to 64 characters.
    """
    if not isinstance(text, str) or len(text) > MAX_TEXT:
        return None, 'too long or not text'
    try:
        data = json.loads(text)
    except (TypeError, ValueError) as e:
        return None, f'json: {e}'
    if not isinstance(data, dict):
        return None, 'not an object'
    out = {k: (v[:64] if isinstance(v, str) else v)
           for k, v in ((k, data.get(k)) for k in STATE_FIELDS)}
    out = {k: (v if v is None or isinstance(v, (str, bool, int, float)) else 'invalid')
           for k, v in out.items()}
    link = data.get('d_link')
    out['d_link'] = (None if not isinstance(link, dict)
                     else ('connected' if link.get('connected') else 'not connected'))
    return out, None


def parse_gpu_csv(text):
    """
    Parse nvidia-smi GPU query output into (util %, used MiB, total MiB) rows.

    Input: `--query-gpu=utilization.gpu,memory.used,memory.total
    --format=csv,noheader,nounits`. Lines that do not parse are skipped;
    '[N/A]' fields become None.
    """
    rows = []
    for line in (text or '').strip().splitlines():
        parts = [p.strip() for p in line.split(',')]
        if len(parts) != 3:
            continue
        vals = []
        for p in parts:
            try:
                vals.append(float(p))
            except ValueError:
                vals.append(None)
        rows.append(tuple(vals))
    return rows


def d_camera_from_state(state, robot):
    """
    Read the D console camera input of one robot from GET /api/state JSON.

    Returns {'status', 'rx_hz', 'seq'} (None where absent). rx_hz is the rate the D
    node received frames, not what a browser drew.
    """
    try:
        cam = state['robots'][robot]['inputs']['camera']
    except (KeyError, TypeError):
        return None
    value = cam.get('value') if isinstance(cam, dict) else None
    value = value if isinstance(value, dict) else {}
    return {'status': cam.get('status') if isinstance(cam, dict) else None,
            'rx_hz': value.get('rx_hz'), 'seq': value.get('seq')}


class SeqRate:
    """Unique-frame rate from a growing frame number polled at intervals (D seq)."""

    def __init__(self):
        self.prev = None     # (t, seq)
        self.fps = None
        self.resets = 0

    def add(self, now, seq):
        """Record seq read at monotonic time now; a lower seq is a D restart."""
        if not isinstance(seq, int):
            self.fps = None
            return
        if self.prev is not None:
            t0, s0 = self.prev
            if seq < s0:
                self.resets += 1
                self.fps = None
            elif now > t0:
                self.fps = (seq - s0) / (now - t0)
        self.prev = (now, seq)
