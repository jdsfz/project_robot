"""
Pascal VOC(XML) 데이터셋을 Roboflow COCO 형식으로 바꾼다.

Hardhat 원본(Harvard Dataverse, doi:10.7910/DVN/7CBGOS, CC0 1.0)은
    Hardhat/{Train,Test}/{JPEGImage,Annotation}
구조입니다. Train을 train/valid로 나누고(이미지 단위, 고정 시드),
Test는 test로 씁니다. 클래스 이름은 원본 그대로 두고, B 라벨로 바꾸는 것은
prepare_dataset.py가 맡습니다. 이미지는 심볼릭 링크로 겁니다.

    ~/venvs/ppe-train/bin/python tools/ppe_training/voc_to_coco.py \\
        --src ~/datasets/hardhat_original/extracted/Hardhat \\
        --dst ~/datasets/hardhat_coco
"""

import argparse
from collections import Counter
import json
from pathlib import Path
import random
import xml.etree.ElementTree as ET

ANN = '_annotations.coco.json'


def read_voc(xml_path):
    root = ET.parse(xml_path).getroot()
    size = root.find('size')
    w, h = int(size.findtext('width')), int(size.findtext('height'))
    objs = []
    for o in root.iter('object'):
        b = o.find('bndbox')
        x1, y1, x2, y2 = (float(b.findtext(k))
                          for k in ('xmin', 'ymin', 'xmax', 'ymax'))
        x1, y1 = max(x1, 0.0), max(y1, 0.0)
        x2, y2 = min(x2, w), min(y2, h)
        if x2 <= x1 or y2 <= y1:
            continue
        objs.append((o.findtext('name').strip(), [x1, y1, x2 - x1, y2 - y1]))
    return w, h, objs


def write_split(items, dst, names):
    dst.mkdir(parents=True, exist_ok=True)
    cat_ids = {n: i + 1 for i, n in enumerate(names)}
    images, anns = [], []
    for img_path, (w, h, objs) in items:
        iid = len(images) + 1
        link = dst / img_path.name
        if not link.exists():
            link.symlink_to(img_path.resolve())
        images.append({'id': iid, 'file_name': img_path.name,
                       'width': w, 'height': h})
        for name, box in objs:
            anns.append({'id': len(anns) + 1, 'image_id': iid,
                         'category_id': cat_ids[name], 'bbox': box,
                         'area': box[2] * box[3], 'iscrowd': 0})
    cats = [{'id': i, 'name': n, 'supercategory': 'hardhat'}
            for n, i in cat_ids.items()]
    with open(dst / ANN, 'w', encoding='utf-8') as f:
        json.dump({'info': {'source': 'Hardhat VOC'}, 'images': images,
                   'annotations': anns, 'categories': cats}, f)
    return len(images), Counter(n for _, (_, _, o) in items for n, _ in o)


def load(split_dir):
    items, missing = [], 0
    for xml_path in sorted((split_dir / 'Annotation').glob('*.xml')):
        img = split_dir / 'JPEGImage' / (xml_path.stem + '.jpg')
        if not img.exists():
            missing += 1
            continue
        items.append((img, read_voc(xml_path)))
    return items, missing


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--src', type=Path, required=True)
    ap.add_argument('--dst', type=Path, required=True)
    ap.add_argument('--valid-ratio', type=float, default=0.15)
    ap.add_argument('--seed', type=int, default=0)
    args = ap.parse_args()
    src, dst = args.src.expanduser(), args.dst.expanduser()

    train, miss_tr = load(src / 'Train')
    test, miss_te = load(src / 'Test')
    names = sorted({n for _, (_, _, o) in train + test for n, _ in o})
    rng = random.Random(args.seed)
    rng.shuffle(train)
    n_valid = int(len(train) * args.valid_ratio)
    splits = {'train': train[n_valid:], 'valid': train[:n_valid],
              'test': test}
    for name, items in splits.items():
        n, counts = write_split(items, dst / name, names)
        print(f'{name}: images={n} boxes={dict(counts)}')
    print(f'missing images: train={miss_tr} test={miss_te}')


if __name__ == '__main__':
    main()
