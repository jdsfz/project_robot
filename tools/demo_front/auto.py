#!/usr/bin/env python3
"""
승인 → 도착 → 수령 → 복귀를 자동으로 부르고 결과를 출력한다. 종료 코드 0 = 복귀 완료.

`swap`을 주면 도착 뒤 같은 자리의 작업자를 안전모 착용 모델로 바꾼 다음 수령한다.

승인 응답의 mission_id 하나만 끝까지 인정한다(판정 규칙은 demo_flow.py). 도착·수령·복귀 완료가
다른 임무로 보이거나, 승인 응답이 오지 않으면(임무가 열렸는지 모름) 다시 승인하지 않고 실패로 끝낸다.
종료 코드: 0 복귀 완료, 1 실패·중단, 2 승인 응답 없음(상태 확인 필요).
"""
import json
import os
import sys
import time

import rclpy
from std_msgs.msg import String
from std_srvs.srv import Trigger

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from demo_flow import approved_mission_id, Flow, receive_matches  # noqa: E402

rclpy.init()
node = rclpy.create_node('demo_auto')
flow = Flow()
t0 = time.monotonic()


def log(text):
    print(f'[{time.monotonic() - t0:6.1f}] {text}', flush=True)


def on_state(msg):
    try:
        data = json.loads(msg.data)
    except ValueError:
        log('mission_state JSON 아님 (무시)')
        return
    if flow.on_state(data):
        log(' '.join(f'{k}={data.get(k)}' for k in ('mission_id', 'phase', 'reason',
                                                   'recovering')))


node.create_subscription(String, '/mission_demo/mission_state', on_state, 10)


def spin_until(done, sec):
    end = time.monotonic() + sec
    while time.monotonic() < end and not done():
        rclpy.spin_once(node, timeout_sec=0.1)
    return done()


def call(name):
    """(success, message) 또는 서비스 없음·응답 없음이면 (None, 사유)."""
    client = node.create_client(Trigger, '/mission_demo/' + name)
    if not client.wait_for_service(timeout_sec=20):
        log(f'{name}: 서비스 없음')
        return None, 'no_service'
    future = client.call_async(Trigger.Request())
    spin_until(future.done, 15)
    result = future.result() if future.done() else None
    if result is None:
        log(f'{name}: 응답 없음')
        return None, 'no_response'
    log(f'{name}: {result.success} {result.message}')
    return result.success, result.message


def finish(code, text):
    log(text)
    os._exit(code)


spin_until(lambda: bool(flow.state), 10)    # 승인 전 상태(이전 임무 ID)를 먼저 본다
for _ in range(10):
    flow.freeze_before()                     # 응답을 기다리는 동안 온 상태는 이전 임무로 보지 않음
    ok, message = call('approve')
    if ok is None and message == 'no_response':
        finish(2, 'RESULT 승인 응답 없음 — 임무가 열렸는지 모름, 다시 승인하지 않음')
    mid = approved_mission_id(ok, message)
    if ok and mid is None:
        finish(1, f'RESULT 승인 응답 형식 이상 message={message!r}')
    if mid:
        flow.approved(mid)
        log(f'승인한 임무 {mid}')
        break
    spin_until(lambda: False, 3)
else:
    finish(1, 'RESULT 승인 실패')

if not spin_until(lambda: flow.at_receipt() or flow.stuck(), 150) or flow.stuck():
    finish(1, f'RESULT 도착 전 중단 {flow.why()}')
spin_until(lambda: False, 4)
if 'swap' in sys.argv:
    if not flow.at_receipt():
        finish(1, f'RESULT 바꾸기 전 수령 단계 아님 {flow.why()}')
    from swap import swap
    swap()
    log('작업자를 안전모 착용 모델로 바꿈')
    spin_until(lambda: False, 8)
    # 그래도 놓치면 C가 operator_wait가 되고, 착용 상태라 resume도 거부된다
    if flow.state.get('phase') == 'operator_wait':
        finish(1, f'RESULT 수령 전 대상 놓침 {flow.why()}')
if not flow.at_receipt():
    finish(1, f'RESULT 수령 직전 상태가 다름 {flow.why()}')
ok, message = call('receive')
if not receive_matches(ok, message, flow.mission_id):
    finish(1, f'RESULT 수령 실패 message={message!r} {flow.why()}')
if not spin_until(lambda: flow.completed() or flow.stuck(), 150) or flow.stuck():
    finish(1, f'RESULT 복귀 중단 {flow.why()}')
finish(0, f'RESULT 복귀 완료 mission_id={flow.mission_id}')
