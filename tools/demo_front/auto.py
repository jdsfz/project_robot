#!/usr/bin/env python3
"""
승인 → 도착 → 수령 → 복귀를 자동으로 부르고 결과를 출력한다. 종료 코드 0 = 복귀 완료.

`swap`을 주면 도착 뒤 같은 자리의 작업자를 안전모 착용 모델로 바꾼 다음 수령한다.
"""
import json
import os
from pathlib import Path
import sys
import time

import rclpy
from std_msgs.msg import String
from std_srvs.srv import Trigger

rclpy.init()
node = rclpy.create_node('demo_auto')
state = {}
t0 = time.monotonic()


def log(text):
    print(f'[{time.monotonic() - t0:6.1f}] {text}', flush=True)


def on_state(msg):
    data = json.loads(msg.data)
    key = ('phase', 'reason', 'recovering')
    if any(data.get(k) != state.get(k) for k in key):
        log(' '.join(f'{k}={data.get(k)}' for k in key))
    state.update(data)


node.create_subscription(String, '/mission_demo/mission_state', on_state, 10)


def spin_until(done, sec):
    end = time.monotonic() + sec
    while time.monotonic() < end and not done():
        rclpy.spin_once(node, timeout_sec=0.1)
    return done()


def call(name):
    client = node.create_client(Trigger, '/mission_demo/' + name)
    if not client.wait_for_service(timeout_sec=20):
        log(f'{name}: 서비스 없음')
        return False
    future = client.call_async(Trigger.Request())
    spin_until(future.done, 15)
    result = future.result() if future.done() else None
    log(f'{name}: {result.success} {result.message}' if result else f'{name}: 응답 없음')
    return bool(result and result.success)


def finish(code, text):
    log(text)
    os._exit(code)


def stuck():
    return state.get('recovering') or state.get('phase') in ('operator_wait', 'failed')


for _ in range(10):
    if call('approve'):
        break
    spin_until(lambda: False, 3)
else:
    finish(1, 'RESULT 승인 실패')
if not spin_until(lambda: state.get('phase') == 'receipt' or stuck(), 150) or stuck():
    finish(1, f'RESULT 도착 전 중단 reason={state.get("reason")}')
spin_until(lambda: False, 4)
if 'swap' in sys.argv:
    sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'gazebo_eval'))
    import position_eval as pe
    yaw = {w['name']: w['yaw'] for w in pe.world.WORKERS}
    # 착용 모델을 같은 자세로 겹쳐 둔 뒤 미착용 모델을 치워, B가 대상을 놓치지 않게 한다
    pe.set_pose('worker1_helmet', 2.4, 2.9, yaw['worker4_no_helmet'])
    pe.set_pose('worker4_no_helmet', *pe.PARK[3], yaw['worker4_no_helmet'])
    log('작업자를 안전모 착용 모델로 바꿈')
    spin_until(lambda: False, 8)
    # 그래도 놓치면 C가 operator_wait가 되고, 착용 상태라 resume도 거부된다
    if state.get('phase') == 'operator_wait':
        finish(1, f'RESULT 수령 전 대상 놓침 reason={state.get("reason")}')
if not call('receive'):
    finish(1, f'RESULT 수령 실패 reason={state.get("reason")}')
if not spin_until(lambda: state.get('phase') == 'completed' or stuck(), 150) or stuck():
    finish(1, f'RESULT 복귀 중단 reason={state.get("reason")}')
finish(0, 'RESULT 복귀 완료')
