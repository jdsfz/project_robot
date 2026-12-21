#!/usr/bin/env python3
"""
시연용 실험 Gazebo world 생성기 — raspbot 카메라 /camera/image_raw 15→20 Hz (C 전용, ROS 없음).

C 임의, 다른 파트 미합의. 선택 사항인 실험 도구다. 원본 SDF는 읽기만 하고 고치지 않는다.

  python3 tools/demo_front/camera_world.py SOURCE DEST
  # 예) SOURCE=simulation/examples/classroom/classroom.sdf  DEST=<새 OUT 폴더>/classroom_cam20.sdf
  # 사용: ros2 launch raspbot_bringup sim.launch.py world:=<DEST>   (기존 world 파라미터)

바꾸는 것은 두 가지뿐이다.
  1) topic 이 /camera/image_raw 인 camera 센서 하나의 <update_rate>15</update_rate> → 20.
     B가 15 fps로 받을 여유를 주려는 것이다. 물리·안전 설정·다른 센서는 그대로 둔다.
  2) 상대 경로 <uri>(예: ../../models/...)를 원본 파일 위치 기준의 절대 경로로 바꾼다.
     DEST가 다른 폴더에 있어도 메시가 보이게 하려는 것이다. 대상 파일이 없으면 거부한다.
     scheme(https://, model://, file:// 등)이 있거나 이미 절대 경로인 uri는 그대로 둔다.

거부(아무것도 쓰지 않음): 대상 센서가 0개나 2개 이상, 그 센서의 update_rate가 1개가 아니거나 15가
아님, 상대 uri의 파일이 없음, XML 해석 실패, DEST가 이미 있음, DEST가 SOURCE와 같거나 원본
simulation/ 아래, 결과 XML이 위 두 가지 외에 달라짐.
원문은 텍스트로 바꾼다(주석·들여쓰기·순서 보존). 바꾼 뒤 원본과 결과를 XML로 비교해 확인한다.
"""

import argparse
import os
from pathlib import Path
import re
import sys
import xml.etree.ElementTree as ET

TOPIC = '/camera/image_raw'
FROM_HZ, TO_HZ = '15', '20'   # C 임의, 다른 파트 미합의
REPO = Path(__file__).resolve().parents[2]
PROTECTED = REPO / 'simulation'

SENSOR = re.compile(r'<sensor\b[^>]*>.*?</sensor>', re.DOTALL)
CAMERA_TYPE = re.compile(r'<sensor\b[^>]*\btype\s*=\s*["\']camera["\']')
TOPIC_TAG = re.compile(r'<topic>\s*' + re.escape(TOPIC) + r'\s*</topic>')
RATE = re.compile(r'(<update_rate>)\s*([^<]*?)\s*(</update_rate>)')
URI = re.compile(r'(<uri>)\s*([^<]*?)\s*(</uri>)')
SCHEME = re.compile(r'^[A-Za-z][A-Za-z0-9+.-]*://')


class Refused(Exception):
    """만들지 않는 이유."""


def _camera_span(text):
    hits = [m for m in SENSOR.finditer(text)
            if CAMERA_TYPE.match(m.group(0)) and TOPIC_TAG.search(m.group(0))]
    if len(hits) != 1:
        raise Refused(f'{TOPIC} camera 센서가 정확히 하나여야 한다: {len(hits)}개')
    return hits[0]


def _set_rate(text):
    m = _camera_span(text)
    block = m.group(0)
    rates = list(RATE.finditer(block))
    if len(rates) != 1:
        raise Refused(f'대상 센서의 update_rate 가 정확히 하나여야 한다: {len(rates)}개')
    if rates[0].group(2) != FROM_HZ:
        raise Refused(f'대상 센서 update_rate 가 {FROM_HZ} 이 아니다: {rates[0].group(2)!r}')
    r = rates[0]
    new_block = block[:r.start()] + f'{r.group(1)}{TO_HZ}{r.group(3)}' + block[r.end():]
    return text[:m.start()] + new_block + text[m.end():]


def _resolve_uris(text, base):
    changed = []

    def fix(m):
        value = m.group(2)
        if not value or SCHEME.match(value) or os.path.isabs(value):
            return m.group(0)
        target = (base / value).resolve()
        if not target.is_file():
            raise Refused(f'상대 uri 의 파일이 없다: {value} → {target}')
        changed.append((value, str(target)))
        return f'{m.group(1)}{target}{m.group(3)}'

    return URI.sub(fix, text), changed


PREFIX = re.compile(r'(?:\s|</?)([A-Za-z_][\w.-]*):[A-Za-z_][\w.-]*(?=\s*=|[\s>/])')
ROOT_TAG = re.compile(r'<sdf\b')


def _elements(text):
    """비교용으로만 해석한다. SDF 가 선언 없이 쓰는 접두사(gz:expressed_in 등)는 임시로 선언한다."""
    used = {p for p in PREFIX.findall(text) if p not in ('xml', 'xmlns')}
    declared = set(re.findall(r'xmlns:([\w.-]+)\s*=', text))
    extra = ''.join(f' xmlns:{p}="urn:camera_world:{p}"' for p in sorted(used - declared))
    if extra:
        text = ROOT_TAG.sub('<sdf' + extra, text, count=1)
    try:
        root = ET.fromstring(text)
    except ET.ParseError as error:
        raise Refused(f'XML 해석 실패: {error}') from error
    return list(root.iter())


def parse(path):
    """SDF 파일의 루트 요소 (선언 없는 접두사를 허용해 읽기만 한다)."""
    return _elements(Path(path).read_text(encoding='utf-8'))[0]


def _verify(before, after, base):
    """두 가지 변경 외에는 같은지 XML로 확인한다."""
    a, b = _elements(before), _elements(after)
    if len(a) != len(b):
        raise Refused('결과 요소 수가 원본과 다르다')
    rate_changes = 0
    for x, y in zip(a, b):
        same_tail = (x.tail or '').strip() == (y.tail or '').strip()
        if x.tag != y.tag or x.attrib != y.attrib or not same_tail:
            raise Refused(f'{x.tag} 요소가 달라졌다')
        tx, ty = (x.text or '').strip(), (y.text or '').strip()
        if tx == ty:
            continue
        if x.tag == 'update_rate' and (tx, ty) == (FROM_HZ, TO_HZ):
            rate_changes += 1
        elif x.tag == 'uri' and Path(ty) == (base / tx).resolve():
            pass
        else:
            raise Refused(f'{x.tag} 값이 예상 밖으로 달라졌다: {tx!r} → {ty!r}')
    if rate_changes != 1:
        raise Refused(f'update_rate 변경이 1건이 아니다: {rate_changes}')


def _inside(path, root):
    try:
        path.relative_to(root)
        return True
    except ValueError:
        return False


def build(source, dest):
    """DEST 에 새 SDF 를 만들고 (상대 uri 변경 목록) 을 돌려준다. 실패하면 Refused."""
    src = Path(source).resolve()
    out = Path(os.path.abspath(dest))
    if not src.is_file():
        raise Refused(f'SOURCE 가 없다: {src}')
    if out.exists() or out.is_symlink():
        raise Refused(f'DEST 가 이미 있다 (새 파일만 만든다): {out}')
    if out.resolve() == src or _inside(out.resolve(), PROTECTED):
        raise Refused(f'DEST 는 원본이나 {PROTECTED} 아래일 수 없다: {out}')
    text = src.read_text(encoding='utf-8')
    _elements(text)
    result, changed = _resolve_uris(_set_rate(text), src.parent)
    _verify(text, result, src.parent)
    out.parent.mkdir(parents=True, exist_ok=True)
    with open(out, 'x', encoding='utf-8') as f:   # 'x': 이미 있으면 실패
        f.write(result)
    return changed


def main(argv=None):
    ap = argparse.ArgumentParser(description='raspbot camera 15→20 Hz 실험 world 생성 (원본 불변)')
    ap.add_argument('source')
    ap.add_argument('dest')
    args = ap.parse_args(argv)
    try:
        changed = build(args.source, args.dest)
    except (Refused, OSError) as error:
        print(f'거부: {error}', file=sys.stderr)
        return 2
    print(f'작성: {os.path.abspath(args.dest)}')
    print(f'변경: {TOPIC} update_rate {FROM_HZ}→{TO_HZ} 1건, 상대 uri→절대 {len(changed)}건')
    print(f'사용: ros2 launch raspbot_bringup sim.launch.py world:={os.path.abspath(args.dest)}')
    return 0


if __name__ == '__main__':
    sys.exit(main())
