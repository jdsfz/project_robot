"""Headless Gazebo trial profile generator. Reads the repository, writes only under --out.

  python3 tools/c_link_eval/headless_profile.py --stage 1|2|3 --out DIR

DIR/classroom.sdf      current classroom world, worker4_no_helmet removed, real_time_factor by stage
DIR/recognition.yaml   perception_pi.yaml as is, plus the top-level key headless_stage: 1|2|3
"""
# 화면 없는 Gazebo 단계 시험용 사본만 만든다. 원본 world 와 B 설정은 읽기만 하고 고치지 않는다.
# 단계별 실시간 배율과 "안전모 미착용 1명" 구성은 C 가 시험을 위해 임의로 정한 잠정 값이며
# 다른 파트와 합의한 값이 아니다. 실제 배율은 PC 부하에 따라 목표보다 낮을 수 있다.
import argparse
import os
from pathlib import Path
import re
import sys
import xml.etree.ElementTree as ET

import yaml

ROOT = Path(__file__).resolve().parents[2]
WORLD = ROOT/'simulation/examples/classroom/classroom.sdf'
RECOGNITION = ROOT/'src/robot_perception/config/perception_pi.yaml'
# C 임의, 다른 파트 미합의. 목표 배율이며 달성 값이 아니다.
RTF = {1: '0.6', 2: '0.8', 3: '1.0'}
KEEP, REMOVE = 'worker2_no_helmet', 'worker4_no_helmet'
UNHELMETED = re.compile(r'worker\d+_no_helmet$')
KEY = 'headless_stage'

MODEL = re.compile(r'[ \t]*<model name="' + REMOVE + r'">.*?</model>[ \t]*\n', re.DOTALL)
FACTOR = re.compile(r'(<real_time_factor>)\s*([^<]*?)\s*(</real_time_factor>)')
URI = re.compile(r'(<uri>)\s*([^<]*?)\s*(</uri>)')
SCHEME = re.compile(r'^[A-Za-z][A-Za-z0-9+.-]*://')
PREFIX = re.compile(r'(?:\s|</?)([A-Za-z_][\w.-]*):[A-Za-z_][\w.-]*(?=\s*=|[\s>/])')


class Refused(Exception):
    """Nothing is written."""


def tree(text):
    """Parse for comparison only. SDF may use prefixes such as gz: without declaring them."""
    used = {p for p in PREFIX.findall(text) if p not in ('xml', 'xmlns')}
    declared = set(re.findall(r'xmlns:([\w.-]+)\s*=', text))
    extra = ''.join(f' xmlns:{p}="urn:headless_profile:{p}"' for p in sorted(used - declared))
    try:
        return ET.fromstring(re.sub(r'<sdf\b', '<sdf' + extra, text, count=1))
    except ET.ParseError as error:
        raise Refused(f'world is not valid XML: {error}') from error


def unhelmeted(root):
    return sorted(m.get('name') for m in root.iter('model') if UNHELMETED.match(m.get('name', '')))


def absolute(value, base):
    """Relative mesh paths must still resolve after the copy leaves the source folder."""
    if not value or SCHEME.match(value) or os.path.isabs(value):
        return value
    target = (base/value).resolve()
    if not target.is_file():
        raise Refused(f'relative uri has no file: {value}')
    return str(target)


def expected(source, stage, base):
    """The source tree with exactly the intended differences applied."""
    root = tree(source)
    world = root.find('world')
    models = [] if world is None else [m for m in world.findall('model') if m.get('name') == REMOVE]
    if len(models) != 1 or unhelmeted(root) != [KEEP, REMOVE]:
        raise Refused(f'expected only {KEEP} and {REMOVE} without helmets: {unhelmeted(root)}')
    world.remove(models[0])
    factors = list(root.iter('real_time_factor'))
    if len(factors) != 1:
        raise Refused(f'expected one real_time_factor: {len(factors)}')
    factors[0].text = RTF[stage]
    for uri in root.iter('uri'):
        uri.text = absolute((uri.text or '').strip(), base)
    return root


def same(a, b):
    x, y = list(a.iter()), list(b.iter())
    return len(x) == len(y) and all(
        p.tag == q.tag and p.attrib == q.attrib and (p.text or '').strip() == (q.text or '').strip()
        and (p.tail or '').strip() == (q.tail or '').strip() for p, q in zip(x, y))


def world(source, stage, base=WORLD.parent):
    """Edit the text so comments and layout survive, then prove the result by XML comparison."""
    if stage not in RTF:
        raise Refused(f'unknown stage: {stage!r}')
    want = expected(source, stage, base)
    text, removed = MODEL.subn('', source)
    text, factors = FACTOR.subn(lambda m: m.group(1) + RTF[stage] + m.group(3), text)
    text = URI.sub(lambda m: m.group(1) + absolute(m.group(2), base) + m.group(3), text)
    note = (f'<!-- headless_profile.py stage {stage}: {REMOVE} 제거, real_time_factor {RTF[stage]}. '
            'C 임의, 다른 파트 미합의. 원본은 simulation/examples/classroom/classroom.sdf -->\n')
    text, noted = re.subn(r'(<sdf\b)', note + r'\1', text, count=1)
    got = tree(text)
    # The note above names the removed model, so look for leftovers in the elements, not the text.
    leftover = any(REMOVE in (e.text or '') or REMOVE in ' '.join(e.attrib.values())
                   for e in got.iter())
    if (removed, factors, noted) != (1, 1, 1) or leftover or not same(want, got):
        raise Refused('world differs from the intended profile')
    if unhelmeted(got) != [KEEP]:
        raise Refused(f'expected only {KEEP} without a helmet: {unhelmeted(got)}')
    return text


def recognition(source, stage):
    """Keep B's Pi file byte for byte and append one top-level key for the launch."""
    if stage not in RTF:
        raise Refused(f'unknown stage: {stage!r}')
    before = yaml.safe_load(source)
    if not isinstance(before, dict) or KEY in before:
        raise Refused(f'recognition file is not a mapping or already has {KEY}')
    text = (source.rstrip('\n') + '\n# headless_profile.py 가 붙인 값. C 임의, 다른 파트 미합의. '
            'ROS 파라미터가 아니라 C 실행 설정용이다.\n' + f'{KEY}: {stage}\n')
    after = yaml.safe_load(text)
    if after != {**before, KEY: stage} or type(after[KEY]) is not int:
        raise Refused('recognition file differs from the intended profile')
    return text


def inside(path, parent):
    try:
        path.relative_to(parent)
        return True
    except ValueError:
        return False


def build(stage, out):
    """Write both files, or neither. Returns their paths."""
    out = Path(out).resolve()
    if any(inside(out, ROOT/name) for name in ('simulation', 'src')):
        raise Refused('write outside the repository simulation and src folders')
    files = {out/'classroom.sdf': world(WORLD.read_text(encoding='utf-8'), stage),
             out/'recognition.yaml': recognition(RECOGNITION.read_text(encoding='utf-8'), stage)}
    present = [str(p) for p in files if p.exists()]
    if present:
        raise Refused(f'already exists, choose a new folder: {present}')
    out.mkdir(parents=True, exist_ok=True)
    written = []
    try:
        for path, text in files.items():
            with path.open('x', encoding='utf-8') as stream:
                stream.write(text)
            written.append(path)
    except BaseException:
        for path in written:
            path.unlink()
        raise
    return list(files)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--stage', type=int, choices=sorted(RTF), required=True)
    parser.add_argument('--out', type=Path, required=True)
    args = parser.parse_args(argv)
    try:
        paths = build(args.stage, args.out)
    except Refused as error:
        print(f'refused: {error}', file=sys.stderr)
        return 1
    print(f'stage {args.stage} real_time_factor {RTF[args.stage]} unhelmeted {KEEP}')
    for path in paths:
        print(path)
    return 0


if __name__ == '__main__':
    sys.exit(main())
