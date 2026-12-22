"""화질(JPEG quality)별 안전모 판정 비교. scale_eval.py의 파이프라인·판정 정의를 그대로 쓴다.
공개 자료 test 이미지를 640x480 회색 캔버스에 맞춰 넣고(축소 s), JPEG 화질 q로 다시 압축한 뒤 판정한다.
CSI 카메라의 노이즈·흐림·조명은 반영하지 않는다(JPEG 압축 영향만).

    ~/venvs/ppe-train/bin/python -I tools/ppe_training/jpeg_quality_eval.py 200 ~/ppe_runs/jpegq_1222
"""
import csv, json, random, sys
from pathlib import Path
import cv2, numpy as np
ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / 'src' / 'robot_perception'))
from robot_perception.association import UNKNOWN
from robot_perception.ppe_pipeline import PipelineConfig, PpePipeline

N = int(sys.argv[1]); OUT = Path(sys.argv[2])
SCALES = [1.0, 0.5, 0.25]
QUALS = [None, 95, 90, 50]          # None = 재압축 없음(기준)
BINS = [0, 8, 12, 16, 24, 48, 1e9]

def iou(a, b):
    ix = max(0.0, min(a[2], b[2]) - max(a[0], b[0])); iy = max(0.0, min(a[3], b[3]) - max(a[1], b[1]))
    inter = ix * iy
    u = (a[2]-a[0])*(a[3]-a[1]) + (b[2]-b[0])*(b[3]-b[1]) - inter
    return inter / u if u > 0 else 0.0

d = json.loads(Path('~/datasets/ppe_b_v1/test/_annotations.coco.json').expanduser().read_text())
cats = {c['id']: c['name'] for c in d['categories']}
by = {}
for a in d['annotations']:
    x, y, w, h = a['bbox']; by.setdefault(a['image_id'], []).append((cats[a['category_id']], (x, y, x+w, y+h)))
imgs = [i for i in d['images'] if i['id'] in by]
random.Random(1222).shuffle(imgs); imgs = imgs[:N]
pipe = PpePipeline(PipelineConfig.from_yaml(ROOT / 'src/robot_perception/config/perception.yaml'))
folder = Path('~/datasets/ppe_b_v1/test').expanduser()
rows, extra, sizes = [], [], {q: [] for q in QUALS}
for k, info in enumerate(imgs):
    bgr = cv2.imread(str(folder / info['file_name']))
    h, w = bgr.shape[:2]
    for s in SCALES:
        f = min(640 / w, 480 / h) * s
        sw, sh = max(1, round(w*f)), max(1, round(h*f))
        small = cv2.resize(bgr, (sw, sh), interpolation=cv2.INTER_AREA)
        canvas = np.full((480, 640, 3), 114, np.uint8)
        ox, oy = (640 - sw)//2, (480 - sh)//2
        canvas[oy:oy+sh, ox:ox+sw] = small
        sx, sy = sw / w, sh / h
        gts = [(b[0]*sx+ox, b[1]*sy+oy, b[2]*sx+ox, b[3]*sy+oy) for _, b in by[info['id']]]
        for q in QUALS:
            if q is None:
                img = canvas
            else:
                ok, buf = cv2.imencode('.jpg', canvas, [cv2.IMWRITE_JPEG_QUALITY, q])
                sizes[q].append(len(buf)); img = cv2.imdecode(buf, cv2.IMREAD_COLOR)
            res, _ = pipe.process(cv2.cvtColor(img, cv2.COLOR_BGR2RGB))
            heads = [p.head for p in res.people if p.head] + list(res.unassigned_heads)
            for p in res.people:
                if p.head and p.helmet.state != UNKNOWN:
                    extra.append({'q': q, 'scale': s, 'matched': any(iou(g, p.head.box) >= .5 for g in gts)})
            for (label, _), g in zip(by[info['id']], gts):
                size = min(g[2]-g[0], g[3]-g[1])
                found = max((iou(g, hd.box) for hd in heads), default=0.0)
                judged = correct = False
                for p in res.people:
                    if p.head and iou(g, p.head.box) >= .5:
                        judged = p.helmet.state != UNKNOWN; correct = judged and p.head.label == label
                rows.append({'q': q, 'scale': s, 'size': size, 'gt': label, 'det': found >= .5, 'jud': judged, 'cor': correct})
    if (k+1) % 25 == 0: print(k+1, '/', len(imgs), flush=True)
OUT.mkdir(parents=True, exist_ok=True)
L = [f'이미지 {len(imgs)}장 × 축소 {SCALES} × 화질 {QUALS}(None=재압축 없음), 640×480 캔버스', '']
def line(sel):
    n = len(sel); det = sum(r['det'] for r in sel); jud = sum(r['jud'] for r in sel); cor = sum(r['cor'] for r in sel)
    return n, det/n, jud/n, cor, (cor/jud if jud else float('nan')), cor/n
L += ['## 화질별 전체', '', '| 화질 | 정답 머리 | 검출 | 판정 | 판정 중 정답 | 판정 정답률 | 전체 대비 정답 | 가짜 판정 | 평균 프레임 KB |', '|---|---|---|---|---|---|---|---|---|']
for q in QUALS:
    n, de, ju, co, ac, ov = line([r for r in rows if r['q'] == q])
    ex = [e for e in extra if e['q'] == q]; bad = sum(not e['matched'] for e in ex)
    kb = f"{np.mean(sizes[q])/1024:.1f}" if q else '-'
    L.append(f'| {q} | {n} | {de:.1%} | {ju:.1%} | {co} | {ac:.1%} | {ov:.1%} | {bad}/{len(ex)} | {kb} |')
for s in SCALES:
    L += ['', f'## 축소 {s} (머리 크기별)', '', '| 머리 px | 화질 | 정답 머리 | 검출 | 판정 | 전체 대비 정답 |', '|---|---|---|---|---|---|']
    for lo, hi in zip(BINS, BINS[1:]):
        for q in QUALS:
            sel = [r for r in rows if r['q'] == q and r['scale'] == s and lo <= r['size'] < hi]
            if not sel: continue
            n, de, ju, co, ac, ov = line(sel)
            nm = f'{lo:g}~{hi:g}' if hi < 1e8 else f'{lo:g}+'
            L.append(f'| {nm} | {q} | {n} | {de:.1%} | {ju:.1%} | {ov:.1%} |')
(OUT / 'summary.md').write_text('\n'.join(L) + '\n', encoding='utf-8')
with open(OUT / 'rows.csv', 'w', newline='') as f:
    wr = csv.DictWriter(f, fieldnames=list(rows[0])); wr.writeheader(); wr.writerows(rows)
print('\n'.join(L))
