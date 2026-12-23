"""
Pi에서 모델을 정해진 시간 동안 계속 돌리며 추론 시간과 부하를 같이 잰다.

python bench_load.py --kind yolo --weights yolo11n_ncnn_model --seconds 60 [--fps 5]
추론은 pi_bench.load() 를 그대로 쓴다. 부하는 부모 프로세스가 1초마다 잰다.
"""
import argparse
import json
from pathlib import Path
import statistics as st
import subprocess
import sys
import time

THR = Path('/sys/devices/platform/soc/soc:firmware/get_throttled')
TEMP = Path('/sys/class/thermal/thermal_zone0/temp')
FREQ = Path('/sys/devices/system/cpu/cpu0/cpufreq/scaling_cur_freq')


def worker(a):
    from PIL import Image
    from pi_bench import load
    ims = [Image.open(p).convert('RGB') for p in sorted(Path('images').glob('*.jpg'))]
    t = time.perf_counter()
    predict = load(a.kind, str(Path(a.weights).resolve()))
    predict(ims[0])
    first = time.perf_counter() - t
    predict(ims[1])
    print('READY', flush=True)
    ms, start, i = [], time.perf_counter(), 0
    while time.perf_counter() - start < a.seconds:
        t = time.perf_counter()
        predict(ims[i % len(ims)])
        ms.append((time.perf_counter() - t) * 1000)
        i += 1
        if a.fps:
            time.sleep(max(0, start + i / a.fps - time.perf_counter()))
    wall = time.perf_counter() - start
    k = max(1, len(ms) // 5)
    s = sorted(ms)
    print(json.dumps({'n': len(ms), 'load_s': round(first, 1), 'median': round(st.median(ms), 1),
                      'p90': round(s[int(len(s) * .9)], 1), 'max': round(s[-1], 1),
                      'fps_actual': round(len(ms) / wall, 2),
                      'first5th': round(st.median(ms[:k]), 1),
                      'last5th': round(st.median(ms[-k:]), 1)}), flush=True)


def main():
    p = argparse.ArgumentParser()
    p.add_argument('--kind', required=True)
    p.add_argument('--weights', required=True)
    p.add_argument('--seconds', type=float, default=60)
    p.add_argument('--fps', type=float, default=0)
    p.add_argument('--worker', action='store_true')
    a = p.parse_args()
    if a.worker:
        return worker(a)
    import psutil
    c = subprocess.Popen([sys.executable, __file__, *sys.argv[1:], '--worker'],
                         stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, text=True)
    t0 = int(TEMP.read_text()) / 1000
    # 라이브러리가 먼저 찍는 줄(Loading ...)은 넘긴다
    if not any(line.strip() == 'READY' for line in iter(c.stdout.readline, '')):
        sys.exit('worker failed')
    ps, rows = psutil.Process(c.pid), []
    psutil.cpu_percent()
    ps.cpu_percent()
    while c.poll() is None:
        time.sleep(1)
        try:
            rows.append((psutil.cpu_percent(), ps.cpu_percent() / 100, ps.memory_info().rss / 2**20,
                         int(TEMP.read_text()) / 1000, int(FREQ.read_text()) / 1000,
                         psutil.virtual_memory().available / 2**20))
        except psutil.Error:
            break
    r = json.loads(c.stdout.read().strip().splitlines()[-1])
    rows = rows[1:-1] or rows
    col = list(zip(*rows))
    r.update(cpu_total_pct=round(st.mean(col[0])), cores=round(st.mean(col[1]), 2),
             rss_mb=round(max(col[2])), temp=[round(t0, 1), round(max(col[3]), 1)],
             mhz_min=round(min(col[4])), mhz_mean=round(st.mean(col[4])),
             mem_avail_mb=round(min(col[5])), throttled=THR.read_text().strip())
    print(a.kind, Path(a.weights).name, f'fps_limit={a.fps or "none"}', json.dumps(r))


if __name__ == '__main__':
    main()
