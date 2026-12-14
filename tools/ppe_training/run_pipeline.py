"""
사람별 안전모 판정 파일럿 (12-14): 검출 → 사람-머리 연결 → 판정.

이미지 폴더나 영상을 받아 결과를 그린 이미지, 사람별 CSV, 요약을 남긴다.
설정은 src/robot_perception/config/perception.yaml의 recognition 절을 쓴다.

    V=~/venvs/ppe-train/bin/python
    # 공개 자료 test에서 1인 20장 + 다인 20장 (정답 머리 박스와 비교)
    $V tools/ppe_training/run_pipeline.py --images ~/datasets/ppe_b_v1/test \\
        --gt ~/datasets/ppe_b_v1/test/_annotations.coco.json \\
        --pick-single 20 --pick-multi 20 --out ~/ppe_runs/pipeline_1214
    # 영상 (N 프레임마다 하나)
    $V tools/ppe_training/run_pipeline.py --video clip.mp4 --every 5 --out ...

정답(--gt)이 있으면 판정에 쓴 머리 박스를 정답 머리 박스(IoU 0.5)와 맞춰
착용 여부가 맞는지 본다. 사람 정답이 없으므로 '누구의 머리인지'(연결)가
맞는지는 결과 이미지를 눈으로 보고 잘못 연결된 사례를 기록한다.
"""

import argparse
import csv
import json
from pathlib import Path
import random
import sys

import cv2

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / 'src' / 'robot_perception'))

from robot_perception.association import STATE_NAMES, UNKNOWN  # noqa: E402,E501
from robot_perception.ppe_pipeline import (  # noqa: E402
    PipelineConfig, PpePipeline)

COLORS = {'WORN': (0, 180, 0), 'NOT_WORN': (0, 0, 230),
          'UNKNOWN': (0, 200, 230)}   # BGR


def iou(a, b):
    ix = max(0.0, min(a[2], b[2]) - max(a[0], b[0]))
    iy = max(0.0, min(a[3], b[3]) - max(a[1], b[1]))
    inter = ix * iy
    union = ((a[2] - a[0]) * (a[3] - a[1])
             + (b[2] - b[0]) * (b[3] - b[1]) - inter)
    return inter / union if union > 0 else 0.0


def load_gt(path):
    """파일 이름 → [(클래스 이름, box)]."""
    d = json.loads(Path(path).expanduser().read_text())
    cats = {c['id']: c['name'] for c in d['categories']}
    names = {i['id']: i['file_name'] for i in d['images']}
    gt = {}
    for a in d['annotations']:
        x, y, w, h = a['bbox']
        gt.setdefault(names[a['image_id']], []).append(
            (cats[a['category_id']], (x, y, x + w, y + h)))
    return gt


def draw(bgr, result):
    for k, p in enumerate(result.people):
        st = STATE_NAMES[p.helmet.state]
        c = COLORS[st]
        x1, y1, x2, y2 = map(int, p.person.box)
        cv2.rectangle(bgr, (x1, y1), (x2, y2), c, 2)
        label = f'P{k} {st}'
        label += f' {p.helmet.confidence:.2f}' if p.head else ''
        label += f' {p.helmet.reason}' if p.helmet.reason else ''
        cv2.putText(bgr, label, (x1 + 2, max(12, y1 + 14)),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.45, c, 1, cv2.LINE_AA)
        if p.head:
            hx1, hy1, hx2, hy2 = map(int, p.head.box)
            cv2.rectangle(bgr, (hx1, hy1), (hx2, hy2), c, 1)
            cx, cy = map(int, p.head.center)
            cv2.line(bgr, (cx, cy), ((x1 + x2) // 2, y1), c, 1)
        for h in p.candidate_heads:
            hx1, hy1, hx2, hy2 = map(int, h.box)
            cv2.rectangle(bgr, (hx1, hy1), (hx2, hy2), (255, 0, 255), 1)
    for h in result.unassigned_heads:
        if h in result.ambiguous_heads:
            continue
        hx1, hy1, hx2, hy2 = map(int, h.box)
        cv2.rectangle(bgr, (hx1, hy1), (hx2, hy2), (160, 160, 160), 1)
        cv2.putText(bgr, h.label, (hx1, max(10, hy1 - 2)),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.35, (160, 160, 160), 1)
    return bgr


def frames(args):
    if args.video:
        cap = cv2.VideoCapture(str(Path(args.video).expanduser()))
        n = 0
        while True:
            ok, bgr = cap.read()
            if not ok:
                break
            if n % args.every == 0:
                yield f'{Path(args.video).stem}_{n:06d}', bgr
            n += 1
        return
    for f in args.files:
        bgr = cv2.imread(str(f))
        if bgr is not None:
            yield f.name, bgr


def pick(args, pipe):
    """사람 수로 1인·다인 이미지를 골라 args.files에 넣는다."""
    files = sorted(Path(args.images).expanduser().glob('*.jpg'))
    random.Random(args.seed).shuffle(files)
    if not (args.pick_single or args.pick_multi):
        return files[:args.limit] if args.limit else files
    single, multi = [], []
    for f in files:
        if len(single) >= args.pick_single and len(multi) >= args.pick_multi:
            break
        rgb = cv2.cvtColor(cv2.imread(str(f)), cv2.COLOR_BGR2RGB)
        n = len(pipe.person.detect(rgb))
        if n == 1 and len(single) < args.pick_single:
            single.append(f)
        elif n >= 2 and len(multi) < args.pick_multi:
            multi.append(f)
    return single + multi


def main():
    ap = argparse.ArgumentParser()
    src = ap.add_mutually_exclusive_group(required=True)
    src.add_argument('--images', help='이미지 폴더 (*.jpg)')
    src.add_argument('--video', help='영상 파일')
    ap.add_argument('--every', type=int, default=5, help='영상: N 프레임마다')
    ap.add_argument('--config', type=Path,
                    default=ROOT / 'src/robot_perception/config/perception.yaml')
    ap.add_argument('--gt', help='COCO 정답 (head·helmet)')
    ap.add_argument('--pick-single', type=int, default=0)
    ap.add_argument('--pick-multi', type=int, default=0)
    ap.add_argument('--limit', type=int, default=0)
    ap.add_argument('--seed', type=int, default=1214)
    ap.add_argument('--out', type=Path, required=True)
    args = ap.parse_args()

    pipe = PpePipeline(PipelineConfig.from_yaml(args.config))
    if args.images:
        args.files = pick(args, pipe)
    gt = load_gt(args.gt) if args.gt else {}
    out = args.out.expanduser()
    (out / 'images').mkdir(parents=True, exist_ok=True)

    rows, times = [], []
    stats = {'frames': 0, 'people': 0, 'WORN': 0, 'NOT_WORN': 0,
             'UNKNOWN': 0, 'gt_match': 0, 'gt_agree': 0, 'gt_nomatch': 0,
             'heads_unassigned': 0, 'heads_ambiguous': 0, 'gt_heads': 0,
             'gt_heads_used': 0}
    reasons = {}
    for name, bgr in frames(args):
        rgb = cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB)
        result, dt = pipe.process(rgb)
        times.append(dt)
        stats['frames'] += 1
        stats['heads_unassigned'] += (len(result.unassigned_heads)
                                      - len(result.ambiguous_heads))
        stats['heads_ambiguous'] += len(result.ambiguous_heads)
        g = gt.get(name, [])
        stats['gt_heads'] += len(g)
        used = set()
        for k, p in enumerate(result.people):
            st = STATE_NAMES[p.helmet.state]
            stats['people'] += 1
            stats[st] += 1
            if p.helmet.reason:
                reasons[p.helmet.reason] = reasons.get(p.helmet.reason, 0) + 1
            gt_label = ''
            if p.head and g and p.helmet.state != UNKNOWN:
                best = max(range(len(g)), key=lambda i: iou(g[i][1],
                                                            p.head.box))
                if iou(g[best][1], p.head.box) >= 0.5:
                    gt_label = g[best][0]
                    used.add(best)
                    stats['gt_match'] += 1
                    stats['gt_agree'] += gt_label == p.head.label
                else:
                    gt_label = 'no_match'
                    stats['gt_nomatch'] += 1
            rows.append({
                'frame': name, 'person': k,
                'person_box': [round(v) for v in p.person.box],
                'person_score': round(p.person.score, 3),
                'helmet': st, 'confidence': round(p.helmet.confidence, 3),
                'reason': p.helmet.reason,
                'head_label': p.head.label if p.head else '',
                'head_box': [round(v) for v in p.head.box] if p.head else '',
                'gt_head_label': gt_label})
        stats['gt_heads_used'] += len(used)
        cv2.imwrite(str(out / 'images' / f'{Path(name).stem}.jpg'),
                    draw(bgr, result))

    with open(out / 'people.csv', 'w', newline='', encoding='utf-8') as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0]) if rows else ['frame'])
        w.writeheader()
        w.writerows(rows)

    warm = times[1:] or times
    lines = [
        f"프레임 {stats['frames']}, 사람 {stats['people']} "
        f"(WORN {stats['WORN']}, NOT_WORN {stats['NOT_WORN']}, "
        f"UNKNOWN {stats['UNKNOWN']})",
        f'UNKNOWN 사유: {reasons}',
        f"사람에 안 붙은 머리 {stats['heads_unassigned']}, "
        f"모호해서 안 붙인 머리 {stats['heads_ambiguous']}",
        f'처리 시간(첫 장 제외) 평균 {1000 * sum(warm) / len(warm):.1f} ms, '
        f'최대 {1000 * max(warm):.1f} ms' if warm else '처리 없음',
    ]
    if gt:
        m = stats['gt_match']
        lines += [
            f"정답 비교: 판정에 쓴 머리 {m + stats['gt_nomatch']}개 중 "
            f"정답 머리와 맞음 {m}, 정답에 없음 {stats['gt_nomatch']}",
            f"  착용 여부 일치 {stats['gt_agree']}/{m}"
            + (f" ({stats['gt_agree'] / m:.1%})" if m else ''),
            f"  정답 머리 {stats['gt_heads']}개 중 사람 판정에 쓰임 "
            f"{stats['gt_heads_used']}",
        ]
    (out / 'summary.txt').write_text('\n'.join(lines) + '\n',
                                     encoding='utf-8')
    print('\n'.join(lines))
    print(f'결과: {out}')


if __name__ == '__main__':
    main()
