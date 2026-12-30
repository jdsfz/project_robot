#!/usr/bin/env python3
"""
A 파트 시연을 명령 하나로. 그냥 실행하면 통합 시연(상황 10) 하나를 끊지 않고 끝까지 돌린다.

실행: python3 tools/battery_demo/run_all.py [--dashboard] [--gui] [상황 번호 ...] [--test] [--out 폴더]
--test 는 점검용: 단위 시험을 하고, 번호가 없으면 모든 상황을 하나씩 새로 켜서 돌린다(약 1 시간).
번호를 여러 개 쓰면 상황마다 시뮬을 새로 켠다. 같은 번호를 여러 번 쓰면 그만큼 반복한다 (예: 10 10 10).
상황 하나가 실패해도 나머지를 계속 돌리고, 실패를 몰래 다시 돌리지 않는다 (가끔 나는 문제를 숨기지 않게).
결과는 <폴더>/결과표.md. 전부 예상대로면 0, 아니면 1 로 끝난다. Ctrl+C 로 멈추면 거기까지의 표를 남긴다.
"""
import argparse
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import time

from battery_demo import REPO, SCENES, WHOLE

SETUP = f'source /opt/ros/jazzy/setup.bash; source {REPO}/install/setup.bash 2>/dev/null; '
TESTS = {'주행·안전·배터리': 'src/raspbot_bringup', '시연 판단 규칙': 'tools/battery_demo'}
LIMIT = 3000.0                  # 상황 하나의 시한 (초). 안쪽 시한(2400)보다 길게


def free_domain():
    """이 PC 의 다른 시뮬과 섞이지 않게 아무도 안 쓰는 ROS_DOMAIN_ID (60~69)."""
    used = set()
    for f in Path('/proc').glob('[0-9]*/environ'):
        try:
            used |= {v[14:].decode() for v in f.read_bytes().split(b'\0')
                     if v.startswith(b'ROS_DOMAIN_ID=')}
        except OSError:                 # 남의 것이거나 그새 끝남
            pass
    return next(str(n) for n in range(60, 70) if str(n) not in used)


def start(command, env, log=None):
    return subprocess.Popen(['bash', '-c', SETUP + command], cwd=REPO, env=env, stdout=log,
                            stderr=subprocess.STDOUT if log else None, start_new_session=True)


def finish(p, limit=None):
    """끝날 때까지 기다림. 시한이 지나거나 Ctrl+C 면 SIGINT 를 보내 Gazebo 까지 정리하게 함."""
    try:
        return p.wait(limit)
    except (subprocess.TimeoutExpired, KeyboardInterrupt) as e:
        os.killpg(p.pid, signal.SIGINT)
        try:
            p.wait(60)
        except subprocess.TimeoutExpired:
            os.killpg(p.pid, signal.SIGKILL)
            p.wait()
        if isinstance(e, KeyboardInterrupt):
            raise
        return p.returncode


def row(number, r):
    """결과표 한 줄. r 이 None 이면 결과 파일 없이 끝난 것."""
    title = f'{number}. {SCENES[number][0]}'
    if r is None:
        return f'| {title} | **실행 오류** |' + ' - |' * 7
    result = '예상대로' if r['as_expected'] else '**예상과 다름**'
    if not r['rule']:
        result += ' (비교용, 실패가 정상)'
    low = ' / '.join(f'{b:.1f}%' for _, b in sorted(r['lowest'].items()))
    gap = '-' if r['gap_m'] is None else f"{r['gap_m'] * 100:.1f} cm"
    speed = '-' if r['sim_speed'] is None else f"{r['sim_speed']:.2f}배"
    return (f"| {title} | {result} | {r['delivered']}/{r['wanted']} | {r['seconds']:.0f}초 | "
            f"{', '.join(r['dead']) or '-'} | {low} | {r['retries']} | {gap} | {speed} |")


def main():
    parser = argparse.ArgumentParser(description='A 파트 시연')
    parser.add_argument('scenes', nargs='*', type=int)
    parser.add_argument('--test', action='store_true',
                        help='점검용: 단위 시험 + (번호가 없으면) 모든 상황을 하나씩, 약 1시간')
    parser.add_argument('--gui', action='store_true', help='Gazebo 화면을 띄움 (기본은 안 띄움)')
    parser.add_argument('--dashboard', action='store_true',
                        help='대시보드를 같이 띄움 (CCTV 에 미착용 라벨, http://127.0.0.1:8080)')
    parser.add_argument('--out', type=Path, default=Path.home() / 'ppe_runs' / 'integration'
                        / time.strftime('%m%d_%H%M%S'))
    args = parser.parse_args()
    args.scenes = args.scenes or (list(SCENES) if args.test else [WHOLE])
    if set(args.scenes) - set(SCENES):
        parser.error(f'상황 번호는 {list(SCENES)} 중에서')
    signal.signal(signal.SIGINT, signal.default_int_handler)    # 백그라운드 실행도 끌 수 있게
    out = args.out.resolve()
    out.mkdir(parents=True, exist_ok=True)
    env = dict(os.environ, ROS_DOMAIN_ID=free_domain(), GZ_PARTITION=f'run_all_{os.getpid()}',
               ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST')
    commit = subprocess.run(['git', 'describe', '--always', '--dirty'], cwd=REPO,
                            capture_output=True, text=True).stdout.strip()
    lines = [f"# 통합 시험 결과 ({time.strftime('%Y-%m-%d %H:%M')}, 코드 {commit})", '']
    ok = True

    print('빌드 중', flush=True)
    with open(out / 'build.log', 'w') as log:
        if finish(start('colcon build --packages-up-to raspbot_bringup robot_perception robot_console',
                        env, log)):
            print(f'빌드 실패: {out}/build.log')
            return 1

    try:
        if args.test:
            print('단위 시험 중', flush=True)
        running = []
        for i, (name, folder) in enumerate(TESTS.items() if args.test else ()):
            path = out / f'unit{i}.log'
            with open(path, 'w') as log:
                running.append((name, path, start(f'cd {folder} && python3 -m pytest -q', env, log)))
        for name, path, p in running:
            good = finish(p, 600) == 0
            ok &= good
            last = path.read_text().strip().splitlines()[-1:] or ['출력 없음']
            lines.append(f"- 단위 시험 {name}: {'통과' if good else '**실패**'} ({last[0]})")
            print(' ', lines[-1], flush=True)
        lines += ['', '| 상황 | 결과 | 전달 | 시간 | 멈춘 로봇 | 배터리 최저 r1 / r2 | 이동 실패 | '
                  '차체 최소 간격 | 시뮬 속도 |', '|' + '---|' * 9]

        for i, number in enumerate(args.scenes, 1):
            print(f'시연 {i}/{len(args.scenes)}', flush=True)
            folder = out / f'{i:02d}_scene{number}'
            finish(start(f'exec python3 -u tools/battery_demo/battery_demo.py {number} '
                         f"--out '{folder}'{' --gui' if args.gui else ''}"
                         f"{' --dashboard' if args.dashboard else ''}", env), LIMIT)
            file = folder / f'scene{number}.json'
            r = json.loads(file.read_text()) if file.exists() else None
            ok &= bool(r and r['as_expected'])
            lines.append(row(number, r))
            (out / '결과표.md').write_text('\n'.join(lines) + '\n')     # 중간에 꺼져도 남게
    except KeyboardInterrupt:
        ok = False
        lines += ['', '**중간에 멈춤 (Ctrl+C)**']
    lines += ['', f"**{'전부 예상대로' if ok else '예상과 다른 것이 있음'}**"]
    (out / '결과표.md').write_text('\n'.join(lines) + '\n')
    print('\n' + '\n'.join(lines) + f'\n\n기록: {out}')
    return 0 if ok else 1


if __name__ == '__main__':
    sys.exit(main())
