#!/usr/bin/env python3
"""
느린 시뮬 비교 측정 (Gazebo 전용): 관측 수신 한도 2 s(demo)와 1 s(strict). 판정은 slow_judge.py.

iso_sim.sh 가 만든 격리 사본에서만 실행한다 (직접 부르지 않음):
  bash test/C/iso_sim.sh slow          demo·strict 를 차례로
  bash test/C/iso_sim.sh slow strict   하나만

A 시뮬·Nav2 + 가짜 B(static) + 실제 C 를 띄우고, 이동 중 이 시험의 Gazebo 배속만 10 s 동안 0.15 로 낮췄다가
되돌린다. strict 는 결과 폴더에 만든 설정 복사본에서 sim_frame_receipt_timeout_ns 한 줄만 뺀다.
저장소의 설정은 바꾸지 않는다. 배속 0.15·10 s 는 C 가 시험용으로 고른 값(다른 파트 미합의).
종료 코드: 0 기대대로, 1 기대와 다름, 2 비교가 성립하지 않음.
"""

import argparse
import json
import math
import os
from pathlib import Path
import re
import signal
import subprocess
import sys
import time

from project_robot_interfaces.msg import TargetObservationArray

sys.path.insert(0, str(Path(__file__).resolve().parent))
import slow_judge  # noqa: E402
import tc15_probe as tp  # noqa: E402

KEY = 'sim_frame_receipt_timeout_ns'
SLOW_RTF, SLOW_SEC = 0.15, 10.0
ENDED = ('halting', 'failed', 'operator_wait', 'cancelled', 'cancelling')


def strict_config(text):
    """한도 키 한 줄만 뺀 설정. 정확히 한 줄이 아니면 거부."""
    text, n = re.subn(rf'(?m)^[ \t]*{KEY}:.*\n', '', text)
    if n != 1:
        raise tp.NotATest(f'{KEY} 줄이 {n}개')
    return text


def set_rtf(value):
    r = subprocess.run(
        ['gz', 'service', '-s', '/world/classroom/set_physics', '--reqtype', 'gz.msgs.Physics',
         '--reptype', 'gz.msgs.Boolean', '--timeout', '5000', '--req',
         f'max_step_size: 0.001, real_time_factor: {value}'],
        capture_output=True, text=True, timeout=15)
    if 'data: true' not in r.stdout:
        raise tp.NotATest(f'배속 {value} 설정 실패: {(r.stdout + r.stderr).strip()}')


def run(p, arm, frames):
    def state():
        return p.states[-1][1] if p.states else {}

    def ended():
        return state().get('phase') in ENDED or bool(state().get('recovering'))

    p.start('sim', ['ros2', 'launch', 'raspbot_bringup', 'sim.launch.py',
                    'gz_flags:=-r -s --headless-rendering'])
    if not p.spin(40, lambda: len(p.odom) > 20):
        raise tp.NotATest('Gazebo /odom 이 오지 않음')
    subprocess.run([sys.executable, str(tp.ROOT / 'tools/demo_front/place.py')], check=True,
                   timeout=60)
    nav_t0 = time.monotonic()
    p.start('nav', ['ros2', 'launch', 'raspbot_bringup', 'nav.launch.py', 'start_x:=-1.6',
                    'start_y:=2.9', 'start_yaw:=0.0', 'mission_watchdog:=true'])
    p.start('fake_b', ['ros2', 'launch', 'robot_perception', 'perception.launch.py',
                       'source:=fake', 'scenario:=static'])
    p.start_c('mission')
    p.wait_nav(nav_t0)
    if not p.spin(60, lambda: state().get('a_ready')):
        raise tp.NotATest('C mission_state.a_ready 가 true 가 되지 않음')
    if not p.spin(20, lambda: sum(f[1] == slow_judge.CAMERA_OK for f in frames) > 15):
        raise tp.NotATest('B 관측이 오지 않음')
    for _ in range(5):
        ok, text = p.call('approve')
        print(f'approve: {ok} {text}', flush=True)
        if ok:
            break
        p.spin(2)
    else:
        raise tp.NotATest('출동 요청이 받아들여지지 않음')
    x0 = p.pose[-1][1:]
    if not p.spin(30, lambda: math.dist(p.pose[-1][1:], x0) >= 0.15) or ended():
        raise tp.NotATest(f'로봇이 출발하지 않음 (phase={state().get("phase")}, '
                          f'reason={state().get("reason")})')

    start = time.monotonic()
    set_rtf(SLOW_RTF)
    slow_from = time.monotonic()
    p.spin(SLOW_SEC, ended)
    slow_end = time.monotonic()
    rtf = tp.rtf(p.sim, slow_from, slow_end)
    set_rtf(1.0)
    p.spin(35, lambda: ended() or state().get('phase') == 'receipt')
    p.spin(1)                                   # 마지막 간격을 닫을 프레임과 로그
    end = time.monotonic()
    p.marks = {'start': start, 'slow_end': slow_end, 'end': end}
    log = (p.out / 'mission.log').read_text(encoding='utf-8', errors='replace').splitlines()
    return slow_judge.judge(arm, frames=frames, start=start, slow_end=slow_end, end=end,
                            rtf=rtf, final=state(), events=slow_judge.diag_events(log))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('arm', choices=('demo', 'strict'))
    ap.add_argument('--out', type=Path, required=True)
    a = ap.parse_args()
    if os.environ.get('TC15_ISOLATED') != str(tp.ROOT):
        sys.exit('iso_sim.sh 로 실행할 것 (격리 사본·도메인 필요)')
    signal.signal(signal.SIGTERM, lambda *_: sys.exit(143))
    p, frames, code, result = tp.Probe(a.out), [], 2, {'arm': a.arm}
    try:
        text = tp.CONFIG.read_text(encoding='utf-8')
        cut = strict_config(text)               # demo 에서도 키가 있는지 확인
        tp.CONFIG = a.out / 'mission.yaml'
        tp.CONFIG.write_text(cut if a.arm == 'strict' else text, encoding='utf-8')
        p.node.create_subscription(
            TargetObservationArray, '/perception/observations',
            lambda m: frames.append((time.monotonic(), m.source_status)), 10)
        code, m, why = run(p, a.arm, frames)
        result |= {'measured': m, 'fail': why}
    except Exception as e:      # noqa: B902 — 예상 밖 오류도 '비교 불성립'(2)
        result['error'] = f'{type(e).__name__}: {e}'
    finally:
        p.stop_all()
        result['exit'] = code
        (a.out / 'result.json').write_text(json.dumps(result, ensure_ascii=False, indent=1))
        (a.out / 'samples.json').write_text(json.dumps(
            {'frames': frames, 'sim': p.sim, 'states': p.states, 'marks': p.marks}))
        print(json.dumps(result, ensure_ascii=False, indent=1), flush=True)
    sys.exit(code)


if __name__ == '__main__':
    main()
