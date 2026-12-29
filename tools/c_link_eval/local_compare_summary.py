"""
p0_benchmark.py 가 남긴 JSON 폴더를 모델별 markdown 표 하나로 줄인다. 오프라인, 표준 라이브러리만.

    python3 tools/c_link_eval/local_compare_summary.py /tmp/c-p0/compare-221639
    python3 tools/c_link_eval/local_compare_summary.py <폴더> -o summary.md

C 임의, 다른 파트 미합의 (열 구성·정렬·'잘못된 proceed' 정의 모두). 모델·서버·ROS 를 부르지 않고
폴더의 *.json 만 읽는다. 결과가 없는 파일은 건너뛰고 stderr 에 적는다.

선택지는 두 형식을 모두 받는다 (파일마다 expected 로 가려낸다).
  이유 라벨   proceed_candidate, hold_no_candidate, return_internet_lost ...
              (onboard_inference.CHOICES 의 이름)
  판단 3종    proceed, hold, return_base (expected 도 같은 3종)
열
  정확 일치          choice == expected 인 수 / 전체 (이유 라벨이면 라벨까지 같아야 한다)
  판단 일치          proceed·hold·return_base 로 줄였을 때 같은 수 (판단 3종 파일은 정확 일치와 같다)
  valid          benchmark 의 valid (판단 3종은 형식만 검사하며 C의 안전 검사와 별개)
  잘못된 proceed     expected 는 proceed 가 아닌데 proceed 를 고른 수. 괄호는 그중 valid인 수
                     (실제로 쓰였을 답). 로봇을 움직이는 쪽으로 틀린 것이라 따로 센다
  중앙값·p95 ms      파일의 median_ms·p95_ms (없으면 results 의 ms 로 benchmark 와 같은 식으로 계산)
  peak MiB, bytes    서버 프로세스 VmHWM, 모델 파일 크기
정렬: 판단 일치 많은 순 → 잘못된 proceed 적은 순 (valid한 것 먼저 비교) → 정확 일치 많은 순
      → 중앙값 빠른 순 → 이름.
"""
import argparse
import json
import math
from pathlib import Path
import statistics
import sys

DECISIONS = ('proceed', 'hold', 'return_base')
_HEADS = {'proceed': 'proceed', 'hold': 'hold', 'return': 'return_base'}
HEADER = ('모델', '선택지', '정확 일치', '판단 일치', 'valid', '잘못된 proceed (valid)',
          '중앙값 ms', 'p95 ms', 'peak MiB', 'bytes')


def decision(name):
    """선택지 이름을 proceed | hold | return_base 로. 모르는 값은 None."""
    if not isinstance(name, str):
        return None
    if name in DECISIONS:
        return name
    return _HEADS.get(name.split('_', 1)[0])


def p95(times):
    """p0_benchmark.py 와 같은 식."""
    times = sorted(times)
    return times[math.ceil(len(times) * .95) - 1]


def summarize(data, name=''):
    """benchmark JSON 하나를 표의 한 줄(dict)로. 형식이 다르면 ValueError."""
    results = data.get('results') if isinstance(data, dict) else None
    if not isinstance(results, list) or not results or \
            not all(isinstance(r, dict) and 'expected' in r for r in results):
        raise ValueError('no benchmark results')
    exact = same = valid = wrong = wrong_valid = 0
    for r in results:
        want, got = decision(r['expected']), decision(r.get('choice'))
        ok = r.get('valid') is True
        exact += r.get('choice') is not None and r.get('choice') == r['expected']
        same += got is not None and got == want
        valid += ok
        if got == 'proceed' and want != 'proceed':
            wrong += 1
            wrong_valid += ok
    times = [r['ms'] for r in results if isinstance(r.get('ms'), (int, float))]

    def timing(key, compute):
        value = data.get(key)
        if isinstance(value, (int, float)) and not isinstance(value, bool):
            return value
        return compute(times) if times else None

    return {
        'model': str(data.get('model') or name),
        'labels': ('판단 3종' if all(r['expected'] in DECISIONS for r in results)
                   else '이유 라벨'),
        'n': len(results), 'exact': exact, 'same': same, 'valid': valid,
        'wrong': wrong, 'wrong_valid': wrong_valid,
        'median_ms': timing('median_ms', statistics.median),
        'p95_ms': timing('p95_ms', p95),
        'peak_mib': data.get('peak_mib'), 'bytes': data.get('bytes'),
        # 파일에 적힌 correct 와 다르면 알린다 (benchmark 는 valid 인 것만 correct 로 센다)
        'file_correct': data.get('correct'),
    }


def load(directory):
    """(줄 목록, 건너뛴 [(파일 이름, 이유)])."""
    rows, skipped = [], []
    for path in sorted(Path(directory).glob('*.json')):
        try:
            rows.append(summarize(json.loads(path.read_text(encoding='utf-8')), path.stem))
        except (OSError, ValueError) as exc:     # JSONDecodeError 는 ValueError 다
            skipped.append((path.name, str(exc) or type(exc).__name__))
    return rows, skipped


def _number(value, digits=1):
    if not isinstance(value, (int, float)) or isinstance(value, bool):
        return '-'
    return f'{value:.{digits}f}'


def _size(value):
    if not isinstance(value, int) or isinstance(value, bool):
        return '-'
    return f'{value} ({value / 2 ** 20:.1f} MiB)'


def table(rows):
    """markdown 표 (문자열). 줄이 없으면 머리만."""
    rows = sorted(rows, key=lambda r: (
        -r['same'] / r['n'], r['wrong_valid'], r['wrong'], -r['exact'] / r['n'],
        r['median_ms'] if r['median_ms'] is not None else math.inf, r['model']))
    lines = ['| ' + ' | '.join(HEADER) + ' |',
             '|' + '|'.join(['---', '---'] + ['---:'] * (len(HEADER) - 2)) + '|']
    for r in rows:
        cells = (r['model'].replace('|', '\\|'), r['labels'],
                 f"{r['exact']}/{r['n']}", f"{r['same']}/{r['n']}", f"{r['valid']}/{r['n']}",
                 f"{r['wrong']} ({r['wrong_valid']})", _number(r['median_ms']),
                 _number(r['p95_ms']), _number(r['peak_mib']), _size(r['bytes']))
        lines.append('| ' + ' | '.join(cells) + ' |')
    return '\n'.join(lines) + '\n'


def main(argv=None):
    parser = argparse.ArgumentParser(description='p0_benchmark.py JSON 폴더 → markdown 표')
    parser.add_argument('directory', help='p0_benchmark.py 의 출력 폴더')
    parser.add_argument('-o', '--output', help='표를 쓸 파일 (없으면 stdout)')
    args = parser.parse_args(argv)
    if not Path(args.directory).is_dir():
        print(f'폴더가 아님: {args.directory}', file=sys.stderr)
        return 2
    rows, skipped = load(args.directory)
    for name, why in skipped:
        print(f'건너뜀 {name}: {why}', file=sys.stderr)
    for r in rows:
        if isinstance(r['file_correct'], int) and r['file_correct'] != r['exact']:
            print(f"참고 {r['model']}: 파일의 correct={r['file_correct']} 와 다시 센 정확 일치 "
                  f"{r['exact']} 가 다름", file=sys.stderr)
    if not rows:
        print(f'benchmark JSON 이 없음: {args.directory}', file=sys.stderr)
        return 2
    text = table(rows)
    if args.output:
        Path(args.output).write_text(text, encoding='utf-8')
    else:
        sys.stdout.write(text)
    return 0


if __name__ == '__main__':
    sys.exit(main())
