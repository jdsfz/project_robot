#!/usr/bin/env python3
"""
P0 시험 한 건이 도는 동안 이 PC 의 CPU·메모리·온도를 1초마다 적는다.

  python3 tools/c_link_eval/p0_metrics.py CASE_DIR PARENT_PID

CASE_DIR/performance.csv 를 새로 만든다. 이미 있으면 덮어쓰지 않고 오류로 끝난다. SIGTERM 이나
Ctrl+C 를 받으면 바로, PARENT_PID 가 끝나면 1초 안에 멈춘다. Linux 표준 라이브러리만 쓰며
네트워크를 쓰거나 다른 프로세스를 띄우지 않는다.

  timestamp         이 PC 의 시각 (time.time(), 초)
  host_cpu_pct      직전 줄 뒤 약 1초 동안의 전체 코어 평균 사용률
  host_ram_used_mb  전체 - available (MiB). performance_monitor 와 같은 계산
  temperature_c     thermal_zone0 의 섭씨 온도. 센서가 없으면 빈칸 (WSL 등)
"""
import csv
import os
from pathlib import Path
import select
import signal
import sys
import time

FIELDS = ('timestamp', 'host_cpu_pct', 'host_ram_used_mb', 'temperature_c')
PERIOD_SEC = 1.0
STOP = {signal.SIGTERM, signal.SIGINT}


def cpu_ticks(text):
    """/proc/stat 의 (전체, 쉰 시간). guest 는 user 에 이미 들어 있어 더하지 않는다."""
    ticks = [int(value) for value in text.split('\n', 1)[0].split()[1:9]]
    return sum(ticks), ticks[3] + ticks[4]     # idle + iowait


def cpu_pct(before, after):
    total, idle = (b - a for a, b in zip(before, after))
    return round(100 * (total - idle) / total, 1) if total > 0 else ''


def ram_used_mb(text):
    kb = {name: int(rest.split()[0]) for name, rest in
          (line.split(':', 1) for line in text.splitlines())}
    return round((kb['MemTotal'] - kb['MemAvailable']) / 1024)


def temperature_c(path=Path('/sys/class/thermal/thermal_zone0/temp')):
    try:
        return round(int(path.read_text()) / 1000, 1)
    except (OSError, ValueError):
        return ''


def record(stream, parent):
    """parent(pidfd)가 끝나거나 멈춤 신호가 올 때까지 1초마다 한 줄씩 쓴다."""
    stat, meminfo = Path('/proc/stat'), Path('/proc/meminfo')
    ended = select.poll()
    ended.register(parent, select.POLLIN)
    out = csv.writer(stream, lineterminator='\n')
    out.writerow(FIELDS)
    stream.flush()
    before = cpu_ticks(stat.read_text())
    while signal.sigtimedwait(STOP, PERIOD_SEC) is None and not ended.poll(0):
        after = cpu_ticks(stat.read_text())
        out.writerow((f'{time.time():.3f}', cpu_pct(before, after),
                      ram_used_mb(meminfo.read_text()), temperature_c()))
        stream.flush()
        before = after


def main(argv):
    if len(argv) != 2 or not argv[1].isdecimal():
        sys.exit('usage: p0_metrics.py CASE_DIR PARENT_PID')
    # 막아 둔 신호는 sigtimedwait 에서만 받으므로 줄이 쓰다 만 채로 끝나지 않는다.
    signal.pthread_sigmask(signal.SIG_BLOCK, STOP)
    try:
        parent = os.pidfd_open(int(argv[1]))    # 번호가 재사용돼도 처음 그 프로세스만 가리킨다
        stream = (Path(argv[0]) / 'performance.csv').open('x', encoding='utf-8')
    except (OSError, OverflowError) as error:
        sys.exit(f'p0_metrics: {error}')
    with stream:
        record(stream, parent)


if __name__ == '__main__':
    main(sys.argv[1:])
