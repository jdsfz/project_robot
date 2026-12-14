"""
공개 PPE 데이터셋(COCO JSON)을 B 라벨(person·head·helmet)로 바꾼다.

입력은 Roboflow COCO 내보내기 형식입니다.
    <src>/{train,valid,test}/_annotations.coco.json + 이미지
출력도 같은 형식이며 RF-DETR 학습에 바로 씁니다. 이미지는 복사하지 않고
심볼릭 링크로 겁니다 (원본은 git 밖에 둠, 상세설계서 6.4절).

클래스 매핑 (상세설계서 6.4절 "공개 자료 사용 규칙")
    hardhat         Hardhat: head→head, helmet→helmet (person은 버림)
    hardhat_person  Hardhat: head·helmet·person 모두 사용
    shwd            SHWD: hat→helmet, person(안전모 안 쓴 머리)→head
Hardhat 원본의 person 박스는 약 600개뿐이고 대부분 사진에서 사람이 라벨되어
있지 않아, 학습하면 사람을 배경으로 배웁니다. 그래서 기본 hardhat 매핑은
person을 버리고, 사람 검출은 COCO 사전학습 모델을 따로 씁니다.
출력 클래스는 매핑에 쓰인 B 클래스만 들어갑니다.
매핑에 없는 클래스(Roboflow가 앞에 붙이는 상위 분류 등)의 박스는 버리고
개수를 출처 기록용으로 출력합니다.

사용 예
    ~/venvs/ppe-train/bin/python tools/ppe_training/prepare_dataset.py \\
        --src ~/datasets/hardhat_coco --dst ~/datasets/ppe_b_v1 --mapping hardhat
"""

import argparse
from collections import Counter
import json
from pathlib import Path

B_CLASSES = ['person', 'head', 'helmet']   # 라벨 규칙 5번
MAPPINGS = {
    'hardhat': {'head': 'head', 'helmet': 'helmet'},
    'hardhat_person': {'person': 'person', 'head': 'head', 'helmet': 'helmet'},
    'shwd': {'hat': 'helmet', 'person': 'head'},
    'identity': {c: c for c in B_CLASSES},
}
SPLITS = ('train', 'valid', 'test')
ANN = '_annotations.coco.json'


def convert_split(src_dir, dst_dir, mapping):
    with open(src_dir / ANN, encoding='utf-8') as f:
        coco = json.load(f)
    src_names = {c['id']: c['name'] for c in coco['categories']}
    used = [c for c in B_CLASSES if c in mapping.values()]
    b_ids = {name: i + 1 for i, name in enumerate(used)}

    kept, dropped = Counter(), Counter()
    anns = []
    for a in coco['annotations']:
        name = src_names.get(a['category_id'], '?')
        target = mapping.get(name)
        if target is None:
            dropped[name] += 1
            continue
        a = dict(a, id=len(anns) + 1, category_id=b_ids[target])
        anns.append(a)
        kept[target] += 1

    dst_dir.mkdir(parents=True, exist_ok=True)
    for img in coco['images']:
        link = dst_dir / img['file_name']
        if not link.exists():
            link.symlink_to((src_dir / img['file_name']).resolve())
    out = {
        'info': dict(coco.get('info', {}), b_mapping=mapping),
        'licenses': coco.get('licenses', []),
        'images': coco['images'],
        'annotations': anns,
        'categories': [{'id': i, 'name': n, 'supercategory': 'ppe'}
                       for n, i in b_ids.items()],
    }
    with open(dst_dir / ANN, 'w', encoding='utf-8') as f:
        json.dump(out, f)
    return len(coco['images']), kept, dropped


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[1])
    ap.add_argument('--src', type=Path, required=True)
    ap.add_argument('--dst', type=Path, required=True)
    ap.add_argument('--mapping', choices=sorted(MAPPINGS), required=True)
    args = ap.parse_args()

    mapping = MAPPINGS[args.mapping]
    found = False
    for split in SPLITS:
        src = args.src.expanduser() / split
        if not (src / ANN).exists():
            continue
        found = True
        n, kept, dropped = convert_split(
            src, args.dst.expanduser() / split, mapping)
        print(f'{split}: images={n} kept={dict(kept)} dropped={dict(dropped)}')
    if not found:
        raise SystemExit(f'no {SPLITS}/{ANN} under {args.src}')


if __name__ == '__main__':
    main()
