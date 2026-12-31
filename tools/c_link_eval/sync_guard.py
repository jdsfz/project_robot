"""Run one bounded classroom session in a private partition, optionally with a Pi peer."""
# 12-30 mock350_4가 WSL 메모리가 거의 바닥난 상태에서 중단된 뒤, PC 자원을 지키려고 둔 실험용 실행기다.
# 매회 별도 Gazebo를 띄우고 자원을 기록하며, 한도를 넘으면 자신이 띄운 프로세스만 정리한다.
# 비상정지가 아니다. 중단 뒤 Pi 드라이버 종료와 바퀴 정지는 따로 확인하며, 확인 간격(약 0.5초) 사이의 급증은 못 막는다.
import argparse
from contextlib import ExitStack
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import time
import uuid

from sync_process import group_rss_mib, stop_group
from sync_resources import check, snapshot

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]


def supervise(args, interrupted=None):
    out = args.out.resolve()
    out.mkdir(parents=True, exist_ok=False)
    env = dict(os.environ, GZ_PARTITION='sync_' + uuid.uuid4().hex, GZ_IP='127.0.0.1',
               ROS_LOG_DIR=str(out/'ros'), ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST',
               ROS_DOMAIN_ID='153', C_DECISION_URL='off')
    started = time.monotonic()
    services = {}
    trial = None
    with ExitStack() as stack:
        log = stack.enter_context((out/'resources.jsonl').open('x', buffering=1))

        def launch(name, command):
            if interrupted:
                raise SystemExit(128 + interrupted[0])
            stderr = stack.enter_context((out/f'{name}.log').open('xb'))
            stdout = stack.enter_context((out/'trace.jsonl').open('xb')) if name == 'run' else stderr
            proc = subprocess.Popen(command, env=env, start_new_session=True,
                                    stdin=subprocess.DEVNULL, stdout=stdout, stderr=stderr)
            stack.callback(stop_group, proc)
            return proc

        def sample():
            if interrupted:
                raise SystemExit(128 + interrupted[0])
            mem = snapshot()
            rss = {name: group_rss_mib(proc) for name, proc in services.items()}
            elapsed = time.monotonic() - started
            print(json.dumps(dict(seconds=round(elapsed, 3), rss_mib=rss, **mem)), file=log)
            check(mem)
            if sum(rss.values()) >= 6144:
                raise RuntimeError('Gazebo RSS reached 6 GiB')
            return elapsed

        sample()
        world = ROOT/'simulation/examples/classroom/classroom.sdf'
        services['server'] = launch('server', ['gz', 'sim', '-s', '-r', str(world)])
        if args.gui:
            services['gui'] = launch('gui', ['gz', 'sim', '-g'])
        while True:
            elapsed = sample()
            for name, proc in services.items():
                if proc.poll() is not None:
                    raise RuntimeError(f'{name} exited early, see {out}')
            if trial is not None and trial.poll() is not None:
                return trial.returncode
            if elapsed >= args.seconds:
                if args.peer:
                    raise TimeoutError('session deadline')
                return 0
            if args.peer and trial is None and elapsed >= 8:
                profile = ['--detour'] if args.detour else ['--a-input', args.a_input]
                trial = launch('run', [sys.executable, str(HERE/'sync_trial.py'), 'pc',
                                       '--sim-domain', '153', *profile,
                                       '--peer', *args.peer])
            time.sleep(.5)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('out', type=Path)
    parser.add_argument('--seconds', type=int, default=120)
    parser.add_argument('--gui', action='store_true')
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument('--detour', action='store_true')
    mode.add_argument('--a-input', choices=('mock', 'lifted'))
    parser.add_argument('--peer', nargs=argparse.REMAINDER)
    args = parser.parse_args()
    if not 1 <= args.seconds <= 300 or bool(args.a_input or args.detour) != bool(args.peer):
        parser.error('limit to 1..300 seconds and specify --a-input or --detour together with --peer')

    # Defer exit until every launched process has a registered cleanup.
    # Repeated signals must never interrupt ExitStack callbacks.
    interrupted = []

    def interrupt(signum, frame):
        if not interrupted:
            interrupted.append(signum)

    for sig in (signal.SIGTERM, signal.SIGHUP, signal.SIGINT):
        signal.signal(sig, interrupt)
    status = supervise(args, interrupted)
    return 128 + interrupted[0] if interrupted else status


if __name__ == '__main__':
    sys.exit(main())
