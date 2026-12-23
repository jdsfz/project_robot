"""Pi 5: 안전모 + 사람 YOLO11n(NCNN) 두 개를 한 프레임마다 차례로 돌려 속도·부하를 잰다."""
import argparse
import json
from pathlib import Path
import statistics as st
import subprocess
import sys
import time

THR = Path('/sys/devices/platform/soc/soc:firmware/get_throttled')
TEMP = Path('/sys/class/thermal/thermal_zone0/temp')


def worker(a):
    from PIL import Image
    from ultralytics import YOLO
    size = (320, 416) if a.size == '416x320' else int(a.size)
    raw = [Image.open(p).convert('RGB') for p in sorted(Path('images').glob('*.jpg'))]
    ims = [i.resize((640, 480)) for i in raw]           # 로봇 카메라와 같은 크기
    models = [(n, YOLO(f'{n}_{a.size}_ncnn_model', task='detect')) for n in a.models.split(',')]

    def run(im, n, m):
        kw = {'classes': [0]} if n == 'person' else {}
        return m.predict(im, imgsz=size, conf=0.5, device='cpu', verbose=False, **kw)[0]
    for im in ims[:2]:
        for n, m in models:
            run(im, n, m)
    if a.boxes:
        r = {n: sum(len(run(i, n, m).boxes) for i in raw) for n, m in models}
        print('READY\n' + json.dumps({'boxes': r}), flush=True)
        return
    print('READY', flush=True)
    total, part, start, i = [], {n: [] for n, _ in models}, time.perf_counter(), 0
    while time.perf_counter() - start < a.seconds:
        t0 = time.perf_counter()
        for n, m in models:
            t = time.perf_counter()
            run(ims[i % len(ims)], n, m)
            part[n].append((time.perf_counter() - t) * 1000)
        total.append((time.perf_counter() - t0) * 1000)
        i += 1
        if a.fps:
            time.sleep(max(0, start + i / a.fps - time.perf_counter()))
    s = sorted(total)
    print(json.dumps({'fps': round(i / (time.perf_counter() - start), 2), 'median': round(st.median(s)),
                      'p90': round(s[int(len(s) * .9)]), 'max': round(s[-1]),
                      **{n: round(st.median(v)) for n, v in part.items()}}), flush=True)


def main():
    p = argparse.ArgumentParser()
    p.add_argument('--size', required=True)
    p.add_argument('--models', default='helmet,person')
    p.add_argument('--seconds', type=float, default=30)
    p.add_argument('--fps', type=float, default=0)
    p.add_argument('--boxes', action='store_true')
    p.add_argument('--worker', action='store_true')
    a = p.parse_args()
    if a.worker:
        return worker(a)
    import psutil
    c = subprocess.Popen([sys.executable, '-B', __file__, *sys.argv[1:], '--worker'],
                         stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True)
    t0 = int(TEMP.read_text()) / 1000
    if not any(x.strip() == 'READY' for x in iter(c.stdout.readline, '')):
        sys.exit('worker failed: ' + c.stderr.read()[-600:])
    psutil.cpu_percent()
    cpu, temp = [], []
    while c.poll() is None:
        time.sleep(1)
        cpu.append(psutil.cpu_percent())
        temp.append(int(TEMP.read_text()) / 1000)
    r = json.loads(c.stdout.read().strip().splitlines()[-1])
    if not a.boxes:
        cpu = cpu[1:-1] or cpu
        r.update(cpu=round(st.mean(cpu)), temp=[round(t0, 1), round(max(temp), 1)],
                 throttled=THR.read_text().strip())
    print(f'{a.size:8} {a.models} limit={a.fps or "none"}', json.dumps(r), flush=True)


if __name__ == '__main__':
    main()
