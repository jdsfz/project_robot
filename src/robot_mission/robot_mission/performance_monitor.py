"""
Passive C performance monitor: ros2 run robot_mission performance_monitor.

Shows a terminal dashboard (refresh_sec) and can write a CSV time series (csv_path)
for duration_sec seconds. It only listens. It publishes nothing, calls no service or
action, never connects to the C TCP server, and only sends GET /api/state to D when
d_url is set. Usage and interpretation: docs/parts/C_임무_운영_통합/성능모니터링.md.

Measured (NA when not available; proxies say so in their label):
  host CPU/RAM, CPU and RSS of processes matching process_patterns (and itself),
  GPU util/VRAM via nvidia-smi (gpu_enable, in a thread with a timeout),
  Gazebo RTF from /clock, camera Hz (opt-in: camera_topic), B observations Hz,
  /mission/heartbeat Hz/jitter/gaps/drops/resets, C mission_state, C
  mission/performance JSON (tick_ms, tick_gap_ms, tcp_queue_ms, tcp_process_ms),
  D camera rx_hz and unique-seq fps (opt-in: d_url).

Each topic is subscribed only once a publisher is seen, with a reliability that
matches all publishers seen then (reliable only if every publisher is reliable), so a
reliable subscription never cuts off a best-effort publisher. Image and observation
messages are taken raw (not deserialized) to keep the cost low. Topic names follow
the node namespace and --ros-args remaps. All thresholds are C provisional values.
"""
import csv
from datetime import datetime
import json
import os
import shutil
import subprocess
import sys
import threading
import time
import urllib.error
import urllib.request

import psutil
import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from robot_mission import perf_stats as ps
from robot_mission.perf_stats import fmt
from rosidl_runtime_py.utilities import get_message

IMAGE_TYPES = ('sensor_msgs/msg/Image', 'sensor_msgs/msg/CompressedImage')
OBS_TYPES = ('project_robot_interfaces/msg/TargetObservationArray',)
CLOCK_TYPES = ('rosgraph_msgs/msg/Clock',)
STRING_TYPES = ('std_msgs/msg/String',)
DEFAULT_PATTERNS = ['mission_node', 'console_node', 'perception_node', 'gz sim',
                    'parameter_bridge', 'bt_navigator', 'controller_server']

CSV_COLUMNS = (
    't_s', 'wall', 'host_cpu_pct', 'host_ram_pct', 'host_ram_used_mb',
    'gpu_util_pct', 'gpu_mem_used_mb', 'gpu_mem_total_mb',
    'clock_status', 'clock_rtf', 'clock_hz',
    'camera_status', 'camera_hz', 'camera_jitter_ms', 'camera_max_gap_ms',
    'obs_status', 'obs_hz', 'obs_jitter_ms', 'obs_max_gap_ms',
    'hb_status', 'hb_hz', 'hb_jitter_ms', 'hb_max_ms', 'hb_gaps', 'hb_dropped', 'hb_resets',
    'state_status', 'state_age_s', 'c_phase', 'c_mission_id', 'c_auto_on', 'c_estop',
    'perf_status', 'tick_ms', 'tick_gap_ms', 'tcp_queue_ms', 'tcp_process_ms',
    'd_status', 'd_camera_status', 'd_rx_hz', 'd_seq_fps',
    'monitor_cpu_pct', 'monitor_rss_mb', 'processes')


def choose_reliability(policies):
    """Reliable only when every publisher seen is reliable (else best effort)."""
    if policies and all(p == ReliabilityPolicy.RELIABLE for p in policies):
        return ReliabilityPolicy.RELIABLE
    return ReliabilityPolicy.BEST_EFFORT


class Watched:
    """One topic: subscribed lazily once a publisher of an allowed type appears."""

    def __init__(self, key, topic, types, on_msg, raw, depth):
        self.key, self.topic, self.types = key, topic, types
        self.on_msg, self.raw, self.depth = on_msg, raw, depth
        self.sub = None
        self.note = 'no publisher yet'
        self.qos_text = ''


class GpuSampler(threading.Thread):
    """Run nvidia-smi every period in its own thread so a slow call never blocks ROS."""

    QUERY = ['--query-gpu=utilization.gpu,memory.used,memory.total',
             '--format=csv,noheader,nounits']

    def __init__(self, period, timeout):
        super().__init__(daemon=True)
        self.period, self.timeout = period, timeout
        self.exe = shutil.which('nvidia-smi')
        self.rows, self.when, self.error = None, None, None
        self.stop = threading.Event()

    def run(self):
        if not self.exe:
            self.error = 'nvidia-smi not found'
            return
        while not self.stop.is_set():
            try:
                out = subprocess.run([self.exe] + self.QUERY, capture_output=True, text=True,
                                     timeout=self.timeout, check=True).stdout
                self.rows, self.when, self.error = ps.parse_gpu_csv(out), time.monotonic(), None
            except (subprocess.SubprocessError, OSError) as e:
                self.error = type(e).__name__
            self.stop.wait(self.period)


class DPoller(threading.Thread):
    """GET d_url/api/state every period (read only; never POST, never C TCP)."""

    def __init__(self, url, robot, period, timeout):
        super().__init__(daemon=True)
        self.url = url.rstrip('/') + '/api/state'
        self.robot, self.period, self.timeout = robot, period, timeout
        self.camera, self.when, self.error = None, None, None
        self.seq_rate = ps.SeqRate()
        self.stop = threading.Event()
        # No proxy: the console is local or on the test LAN, and an http_proxy must not see it.
        self.opener = urllib.request.build_opener(urllib.request.ProxyHandler({}))

    def run(self):
        while not self.stop.is_set():
            try:
                with self.opener.open(self.url, timeout=self.timeout) as r:
                    state = json.loads(r.read(4 * 1024 * 1024))
                now = time.monotonic()
                cam = ps.d_camera_from_state(state, self.robot)
                self.camera, self.when, self.error = cam, now, None
                self.seq_rate.add(now, cam.get('seq') if cam else None)
            except (OSError, ValueError, urllib.error.URLError) as e:
                self.error = type(e).__name__
            self.stop.wait(self.period)


class PerformanceMonitor(Node):
    """Passive monitor node. Callbacks only record a monotonic time (and small fields)."""

    def __init__(self):
        super().__init__('performance_monitor')
        p = self.declare_parameter
        # Numbers first: a bad value stops the node before any thread or file starts.
        o = {name: p(name, default).value for name, default in (
            ('duration_sec', 0.0), ('refresh_sec', 1.0), ('window_sec', 5.0),
            ('stale_sec', 2.0), ('camera_gap_sec', 0.25), ('observations_gap_sec', 0.5),
            ('heartbeat_gap_sec', 0.5), ('state_stale_sec', 3.0), ('perf_stale_sec', 3.0),
            ('max_processes', 12), ('process_rescan_sec', 5.0), ('gpu_period_sec', 2.0),
            ('gpu_timeout_sec', 1.5), ('d_period_sec', 1.0), ('d_timeout_sec', 0.5))}
        ps.check_options(o)
        d_url = p('d_url', '').value
        if d_url and not d_url.startswith(('http://', 'https://')):
            raise ValueError(f'd_url {d_url!r}: give http://host:port of the D console or leave '
                             'it empty')
        self.duration, self.refresh = float(o['duration_sec']), float(o['refresh_sec'])
        self.csv_path = p('csv_path', '').value
        self.csv_overwrite = bool(p('csv_overwrite', False).value)
        self.plain = bool(p('plain', False).value)
        window, stale = float(o['window_sec']), float(o['stale_sec'])
        rate_kw = {'window_sec': window, 'stale_sec': stale}
        self.clock = ps.ClockRtf(window, stale)
        self.camera = ps.RateStats(gap_sec=o['camera_gap_sec'], **rate_kw)
        self.obs = ps.RateStats(gap_sec=o['observations_gap_sec'], **rate_kw)
        self.hb = ps.HeartbeatStats(gap_sec=o['heartbeat_gap_sec'], **rate_kw)
        self.state = ps.RateStats(gap_sec=2.0, window_sec=window,
                                  stale_sec=o['state_stale_sec'])
        self.state_fields, self.state_error, self.state_bad = None, None, 0
        self.perf = ps.PerfStats(gap_sec=2.0, window_sec=window,
                                 stale_sec=o['perf_stale_sec'])
        # CSV before threads: an existing file is refused unless csv_overwrite (no silent loss).
        self.csv_file = self.csv = None
        if self.csv_path:
            try:
                self.csv_file = open(self.csv_path, 'w' if self.csv_overwrite else 'x',
                                     newline='', encoding='utf-8')
            except FileExistsError as e:
                raise ValueError(f'csv_path {self.csv_path!r} exists; choose a new name or '
                                 'set csv_overwrite:=true') from e
            self.csv = csv.writer(self.csv_file)
            self.csv.writerow(CSV_COLUMNS)
        mono = time.monotonic
        self.watched = []

        def watch(key, param, default, types, on_msg, raw, depth):
            topic = p(param, default).value
            if topic:
                self.watched.append(Watched(key, topic, types, on_msg, raw, depth))
        watch('clock', 'clock_topic', '/clock', CLOCK_TYPES,
              lambda m: self.clock.add(mono(), ps.parse_clock_cdr(m)), True, 1)
        # Camera is opt-in (empty = off): even raw, every frame crosses DDS to this process.
        watch('camera', 'camera_topic', '', IMAGE_TYPES,
              lambda m: self.camera.add(mono()), True, 1)
        watch('observations', 'observations_topic', '/perception/observations', OBS_TYPES,
              lambda m: self.obs.add(mono()), True, 10)
        watch('heartbeat', 'heartbeat_topic', '/mission/heartbeat', STRING_TYPES,
              lambda m: self.hb.add(mono(), m.data), False, 10)
        watch('state', 'state_topic', '/mission_demo/mission_state', STRING_TYPES,
              self._on_state, False, 10)
        # Relative on purpose: follows the namespace of the C node it watches.
        watch('perf', 'perf_topic', 'mission/performance', STRING_TYPES,
              lambda m: self.perf.add(mono(), m.data), False, 10)

        self.patterns = list(p('process_patterns', DEFAULT_PATTERNS).value)
        self.max_procs = int(o['max_processes'])
        self.rescan = float(o['process_rescan_sec'])
        self.me = psutil.Process(os.getpid())
        self.me.cpu_percent(None)
        self.procs, self.proc_scan = {}, -1e9
        psutil.cpu_percent(None)

        self.gpu = None
        if p('gpu_enable', True).value:   # NA when nvidia-smi is missing
            self.gpu = GpuSampler(o['gpu_period_sec'], o['gpu_timeout_sec'])
            self.gpu.start()
        self.d = None
        if d_url:
            self.d = DPoller(d_url, p('d_robot', 'r1').value,
                             o['d_period_sec'], o['d_timeout_sec'])
            self.d.start()

        self.start = time.monotonic()
        self.done = False
        steady = Clock(clock_type=ClockType.STEADY_TIME)   # /clock pauses never stop it
        self.create_timer(1.0, self._subscribe_pending, clock=steady)
        self.create_timer(self.refresh, self._report, clock=steady)
        self._subscribe_pending()

    def _on_state(self, msg):
        # Only a valid state counts as an arrival: malformed ones must not look fresh.
        fields, err = ps.parse_state(msg.data)
        if err:
            self.state_error = err
            self.state_bad += 1
            return
        self.state.add(time.monotonic())
        self.state_fields, self.state_error = fields, None

    def _subscribe_pending(self):
        """Subscribe each watched topic once a publisher of an allowed type exists."""
        for w in self.watched:
            if w.sub is not None:
                continue
            name = self.resolve_topic_name(w.topic)
            infos = self.get_publishers_info_by_topic(name)
            if not infos:
                w.note = f'{name}: no publisher yet'
                continue
            types = {i.topic_type for i in infos}
            allowed = [t for t in w.types if t in types]
            if not allowed:
                w.note = f'{name}: type {sorted(types)} not monitored'
                continue
            rel = choose_reliability([i.qos_profile.reliability for i in infos
                                      if i.topic_type == allowed[0]])
            qos = QoSProfile(reliability=rel, durability=DurabilityPolicy.VOLATILE,
                             history=HistoryPolicy.KEEP_LAST, depth=w.depth)
            w.sub = self.create_subscription(get_message(allowed[0]), name, w.on_msg, qos,
                                             raw=w.raw)
            w.qos_text = 'reliable' if rel == ReliabilityPolicy.RELIABLE else 'best_effort'
            w.note = f'{name} {allowed[0].split("/")[-1]} {w.qos_text}'

    def _processes(self, now):
        """CPU (% of one core) and RSS of matching processes; rescanned every rescan s."""
        if now - self.proc_scan >= self.rescan:
            self.proc_scan = now
            seen = {}
            for proc in psutil.process_iter(['pid', 'cmdline']):
                if proc.pid == self.me.pid:
                    continue
                cmd = ' '.join(proc.info.get('cmdline') or [])
                label = next((pat for pat in self.patterns if pat in cmd), None)
                if label is None:
                    continue
                old = self.procs.get(proc.pid)
                if old is None:
                    proc.cpu_percent(None)   # first call primes the counter
                seen[proc.pid] = old or (proc, label)
                if len(seen) >= self.max_procs:
                    break
            self.procs = seen
        rows = []
        for pid, (proc, label) in list(self.procs.items()):
            try:
                with proc.oneshot():
                    rows.append((label, pid, proc.cpu_percent(None),
                                 proc.memory_info().rss / 2**20))
            except psutil.Error:
                self.procs.pop(pid, None)
        return rows

    def sample(self):
        """One snapshot of everything as a flat dict (CSV columns) plus extra details."""
        now = time.monotonic()
        vm = psutil.virtual_memory()
        row = {'t_s': round(now - self.start, 3),
               'wall': datetime.now().isoformat(timespec='seconds'),
               'host_cpu_pct': psutil.cpu_percent(None), 'host_ram_pct': vm.percent,
               'host_ram_used_mb': round((vm.total - vm.available) / 2**20)}
        gpu_rows = self.gpu.rows if self.gpu and self.gpu.when and \
            now - self.gpu.when < 3 * self.gpu.period + self.gpu.timeout else None
        g = gpu_rows[0] if gpu_rows else (None, None, None)
        row.update(gpu_util_pct=g[0], gpu_mem_used_mb=g[1], gpu_mem_total_mb=g[2])
        c = self.clock.snapshot(now)
        row.update(clock_status=c['status'], clock_rtf=c['rtf'], clock_hz=c['hz'])
        for key, stats in (('camera', self.camera), ('obs', self.obs)):
            s = stats.snapshot(now)
            row.update({f'{key}_status': s['status'], f'{key}_hz': s['hz'],
                        f'{key}_jitter_ms': s['jitter_ms'], f'{key}_max_gap_ms': s['max_gap_ms']})
        h = self.hb.snapshot(now)
        row.update(hb_status=h['status'], hb_hz=h['hz'], hb_jitter_ms=h['jitter_ms'],
                   hb_max_ms=h['max_ms'], hb_gaps=h['gaps'], hb_dropped=h['dropped'],
                   hb_resets=h['resets'])
        st = self.state.snapshot(now)
        f = (self.state_fields or {}) if st['status'] == 'ok' else {}
        row.update(state_status=st['status'], state_age_s=st['age_s'],
                   c_phase=f.get('phase'), c_mission_id=f.get('mission_id'),
                   c_auto_on=f.get('auto_on'), c_estop=f.get('estop'))
        pf = self.perf.snapshot(now)
        row.update(perf_status=pf['status'], **{k: pf[k] for k in ps.PERF_KEYS})
        dcam = d_fps = None
        d_status = 'off'
        if self.d:
            fresh = self.d.when is not None and now - self.d.when < 3 * self.d.period + 1
            d_status = 'ok' if fresh and not self.d.error else (self.d.error or 'never')
            dcam = self.d.camera if fresh else None
            d_fps = self.d.seq_rate.fps if fresh else None
        row.update(d_status=d_status, d_camera_status=(dcam or {}).get('status'),
                   d_rx_hz=(dcam or {}).get('rx_hz'), d_seq_fps=d_fps)
        procs = self._processes(now)
        with self.me.oneshot():
            row.update(monitor_cpu_pct=self.me.cpu_percent(None),
                       monitor_rss_mb=round(self.me.memory_info().rss / 2**20, 1))
        row['processes'] = ';'.join(f'{lab}[{pid}]:{cpu:.0f}%/{rss:.0f}MB'
                                    for lab, pid, cpu, rss in procs)
        return row, {'clock': c, 'hb': h, 'perf': pf, 'procs': procs, 'state': st}

    def _report(self):
        if self.done:
            return
        row, extra = self.sample()
        if self.csv:
            self.csv.writerow([_cell(row[k]) for k in CSV_COLUMNS])
            self.csv_file.flush()
        text = render(row, extra, self)
        if not self.plain and sys.stdout.isatty():
            sys.stdout.write('\x1b[H\x1b[2J')
        sys.stdout.write(text + '\n')
        sys.stdout.flush()
        if self.duration > 0 and row['t_s'] >= self.duration:
            self.done = True

    def close(self):
        """Stop helper threads and close the CSV file."""
        for t in (self.gpu, self.d):
            if t:
                t.stop.set()
        if self.csv_file:
            self.csv_file.close()


def _cell(v):
    if v is None:
        return ''
    if isinstance(v, float):
        return f'{v:.3f}'
    return v


def _status(s):
    return {'ok': 'ok', 'stale': 'STALE', 'never': 'NA(수신 전)'}.get(s, s)


def render(row, extra, node=None):
    """Terminal dashboard text for one sample (Korean labels; NA = not measured)."""
    c, h, pf = extra['clock'], extra['hb'], extra['perf']
    lines = [
        f'C 성능 모니터  t={row["t_s"]:.0f}s  {row["wall"]}  (수동 관찰: 발행·제어 없음)',
        f'호스트   CPU {fmt(row["host_cpu_pct"])}%  RAM {fmt(row["host_ram_pct"])}% '
        f'({row["host_ram_used_mb"]} MB)  GPU {fmt(row["gpu_util_pct"], 0)}% '
        f'VRAM {fmt(row["gpu_mem_used_mb"], 0)}/{fmt(row["gpu_mem_total_mb"], 0)} MiB',
        f'Gazebo   /clock {_status(c["status"])}  RTF {fmt(c["rtf"], 2)}  '
        f'clock {fmt(c["hz"], 0)} Hz  sim {fmt(c["sim_s"], 1)} s  재설정 {c["resets"]}',
        f'카메라   {_status(row["camera_status"])}  {fmt(row["camera_hz"])} Hz  '
        f'지터 {fmt(row["camera_jitter_ms"])} ms  최대 간격 {fmt(row["camera_max_gap_ms"], 0)} ms'
        '  (토픽 수신 주기)',
        f'B 관측   {_status(row["obs_status"])}  {fmt(row["obs_hz"])} Hz  '
        f'지터 {fmt(row["obs_jitter_ms"])} ms  최대 간격 {fmt(row["obs_max_gap_ms"], 0)} ms',
        f'C 신호   {_status(row["hb_status"])}  {fmt(row["hb_hz"])} Hz  '
        f'지터 {fmt(row["hb_jitter_ms"])} ms  창 최대 {fmt(row["hb_max_ms"], 0)} ms  '
        f'간격 초과 {row["hb_gaps"]}  번호 빠짐 {row["hb_dropped"]}  재시작 {row["hb_resets"]}'
        f'  형식 오류 {h["bad"]}  세션 {h["session"] or NA_}',
        f'C 상태   {_status(row["state_status"])}  phase {row["c_phase"] or NA_}  '
        f'임무 {row["c_mission_id"] or NA_}  자동 {row["c_auto_on"]}  비상 정지 {row["c_estop"]}'
        f'  나이 {fmt(row["state_age_s"])} s  형식 오류 {node.state_bad if node else 0}',
        f'C 내부   {_status(row["perf_status"])}  tick {fmt(row["tick_ms"])} ms  '
        f'tick 간격 {fmt(row["tick_gap_ms"])} ms  TCP 대기 {fmt(row["tcp_queue_ms"])} ms  '
        f'TCP 처리 {fmt(row["tcp_process_ms"])} ms  (1 s 구간 최대)  '
        f'실행 최대 tick 간격 {fmt(pf["tick_gap_ms_peak"])} ms  JSON 오류 {pf["errors"]}',
        f'D 관제   {row["d_status"]}  카메라 {row["d_camera_status"] or NA_}  '
        f'D 수신 {fmt(row["d_rx_hz"])} Hz  고유 seq {fmt(row["d_seq_fps"])} fps'
        '  (D 노드 기준, 브라우저 표시 아님)',
        f'감시 자신 CPU {fmt(row["monitor_cpu_pct"])}%  RSS {fmt(row["monitor_rss_mb"])} MB',
        '프로세스 (CPU는 코어 1개 기준 %):',
    ]
    for lab, pid, cpu, rss in extra['procs']:
        lines.append(f'  {lab:<18} {pid:>7}  CPU {cpu:5.1f}%  RSS {rss:7.1f} MB')
    if not extra['procs']:
        lines.append('  NA (일치하는 프로세스 없음)')
    if node is not None:
        lines.append('구독:')
        lines += [f'  {w.key:<12} {w.note}' for w in node.watched]
        if node.gpu and node.gpu.error:
            lines.append(f'  GPU NA: {node.gpu.error}')
    return '\n'.join(lines)


NA_ = ps.NA


def main():
    rclpy.init()
    try:
        node = PerformanceMonitor()
    except ValueError as e:
        print(f'performance_monitor: {e}', file=sys.stderr)
        rclpy.try_shutdown()
        sys.exit(2)
    try:
        while rclpy.ok() and not node.done:
            rclpy.spin_once(node, timeout_sec=0.2)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.close()
        node.destroy_node()
        rclpy.try_shutdown()
