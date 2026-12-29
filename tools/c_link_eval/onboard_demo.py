#!/usr/bin/env python3
"""
온보드 판단 PC 데모: 가짜 모델 서버 → 실제 OnboardInference → 실제 DecisionFeed → 실제 기록 화면.

C 임의, 다른 파트 미합의. 전부 이 PC 의 127.0.0.1 안에서 돌고 밖으로 연결하지 않는다(시도하면 막는다).
Haiku·로컬 모델은 정해진 규칙으로 답하는 가짜이고, 인터넷 상태도 스위치이다. 그래서 모델의 판단
품질·속도, 실제 통신, 로봇 동작은 확인하지 못한다. 로봇 명령과 복귀 정책은 들어 있지 않다.

    python3 tools/c_link_eval/onboard_demo.py                       # 약 1분, 통과 0 / 실패 1
    python3 tools/c_link_eval/onboard_demo.py --loop --port 18770   # 화면을 보며 반복, Ctrl+C 로 끝냄
"""
import argparse
from http.client import HTTPConnection
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
from pathlib import Path
import socket
import sys
import threading
import time

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'src' / 'robot_mission'))

from robot_mission import onboard_inference as oi  # noqa: E402
from robot_mission.decision_feed import DecisionFeed, make_server  # noqa: E402

FAKE_KEY = 'demo-not-a-real-key'
STEP_LIMIT_SEC = 25.0
DELAY_SEC = {'api': 0.3, 'local': 0.8}      # 가짜 응답 지연 (잰 값이 아님)
SWITCH = {'internet': True, 'api_status': 200, 'local_lies': False}

BASE = {'mission_id': '', 'phase': 'idle', 'at_base': True, 'cctv_ok': True, 'candidate_id': ''}
MISSION = BASE | {'mission_id': 'demo-1', 'phase': 'moving', 'at_base': False,
                  'candidate_id': 'cam:demo:1'}
# (이름, context, 스위치, 기대하는 internet_ok·api·local, 기대하는 문구 일부)
STEPS = [
    ('기지 대기', BASE, {}, (True, 'hold', 'hold'), {}),
    ('대상 후보', BASE | {'candidate_id': 'cam:demo:1'}, {}, (True, 'proceed', 'proceed'), {}),
    ('임무 이동 중', MISSION, {}, (True, 'proceed', 'proceed'), {}),
    ('CCTV 단절', MISSION | {'cctv_ok': False}, {}, (True, 'return_base', 'return_base'), {}),
    ('CCTV 복구', MISSION, {}, (True, 'proceed', 'proceed'), {}),
    ('인터넷 단절', MISSION, {'internet': False}, (False, 'unavailable', 'return_base'),
     {'api_reason': '인터넷 연결 안 됨'}),
    ('인터넷 복구', MISSION, {}, (True, 'proceed', 'proceed'), {}),
    ('로컬이 틀린 답', MISSION | {'cctv_ok': False}, {'local_lies': True},
     (True, 'return_base', 'unavailable'), {'local_reason': '맞지 않는'}),
    ('API 만 오류', MISSION | {'phase': 'loading'}, {'api_status': 500},
     (True, 'unavailable', 'proceed'), {'api_reason': 'API 서버 오류'}),
]


def block_outside():
    """이 프로세스가 127.0.0.1 밖으로 연결하지 못하게 한다."""
    real = socket.socket.connect

    def connect(self, address):
        if address[0] != '127.0.0.1':
            raise OSError('데모는 외부 연결을 막는다')
        return real(self, address)
    socket.socket.connect = connect


def pick(facts):
    """가짜 모델의 규칙: onboard_inference.SYSTEM 에 적힌 순서 그대로."""
    base = facts['at_base']
    if not facts['internet_ok']:
        return 'hold_internet_lost' if base else 'return_internet_lost'
    if not facts['cctv_ok']:
        return 'hold_cctv_lost' if base else 'return_cctv_lost'
    if facts['has_mission']:
        return 'proceed_mission'
    if facts['has_candidate']:
        return 'proceed_candidate'
    return 'hold_no_candidate' if base else 'return_no_work'


class FakeModels(BaseHTTPRequestHandler):
    """/v1/messages 는 가짜 Haiku, /v1/chat/completions 는 가짜 llama-server."""

    def do_POST(self):
        body = json.loads(self.rfile.read(int(self.headers['content-length'])))
        side = 'api' if self.path == '/v1/messages' else 'local'
        time.sleep(DELAY_SEC[side])
        choice = pick(json.loads(body['messages'][-1]['content']))
        if side == 'local' and SWITCH['local_lies']:
            choice = 'proceed_mission'
        text = json.dumps({'choice': choice})
        reply = ({'stop_reason': 'end_turn', 'content': [{'type': 'text', 'text': text}]}
                 if side == 'api' else
                 {'choices': [{'message': {'content': text}, 'finish_reason': 'stop'}]})
        data = json.dumps(reply).encode()
        try:
            self.send_response(SWITCH['api_status'] if side == 'api' else 200)
            self.send_header('content-length', str(len(data)))
            self.end_headers()
            self.wfile.write(data)
        except OSError:
            pass                                # context 가 바뀌어 묻는 쪽이 끊었다

    def log_message(self, *_):
        pass


def dashboard(port, path):
    """기록 화면 서버에 브라우저처럼 GET 한다."""
    conn = HTTPConnection('127.0.0.1', port, timeout=3)
    try:
        conn.request('GET', path)
        reply = conn.getresponse()
        return reply.status, reply.read().decode()
    finally:
        conn.close()


def run_step(step, judge, feed, port, slowest):
    """10 Hz 로 update·submit 하며 기대한 판단이 나오고 화면에도 도착하는지 본다."""
    name, context, switch, expected, texts = step
    SWITCH.update({'internet': True, 'api_status': 200, 'local_lies': False} | switch)
    start = time.monotonic()
    out = event = None
    while time.monotonic() - start < STEP_LIMIT_SEC:
        before = time.monotonic()
        out = judge.update(context)
        event = {**context, **out, 'action': 'record_only',
                 'reason': f'데모 "{name}": 기록만 하고 조치하지 않음'}
        feed.submit(event)
        slowest[0] = max(slowest[0], time.monotonic() - before)
        if ((out['internet_ok'], out['api'], out['local']) == expected
                and all(text in out[key] for key, text in texts.items())):
            latest = json.loads(dashboard(port, '/api/state')[1])['latest'] or {}
            if all(latest.get(key) == value for key, value in event.items()):
                print(f'통과  {name}: 인터넷 {"정상" if out["internet_ok"] else "끊김"} | '
                      f'API {out["api"]} ({out["api_reason"]}) | '
                      f'로컬 {out["local"]} ({out["local_reason"]}) | '
                      f'{time.monotonic() - start:.1f}초', flush=True)
                return True
        time.sleep(0.1)
    print(f'실패  {name}: 기대 {expected} {texts}, 실제 {out}', flush=True)
    return False


def main(argv=None):
    parser = argparse.ArgumentParser(description='온보드 판단 PC 데모 (127.0.0.1 전용, 가짜 모델)')
    parser.add_argument('--loop', action='store_true', help='Ctrl+C 까지 반복')
    parser.add_argument('--port', type=int, default=0, help='기록 화면 포트 (기본: 빈 포트)')
    args = parser.parse_args(argv)
    block_outside()
    try:
        screen = make_server('127.0.0.1', args.port)
    except (OSError, OverflowError) as error:
        parser.exit(2, f'기록 화면을 열 수 없음: {error}\n')
    models = ThreadingHTTPServer(('127.0.0.1', 0), FakeModels)
    models.daemon_threads = True
    for server in (screen, models):
        threading.Thread(target=server.serve_forever, daemon=True).start()
    port, model_port = screen.server_address[1], models.server_address[1]
    print(f'기록 화면: http://127.0.0.1:{port}/  (가짜 모델, 외부 연결 없음)', flush=True)
    feed = DecisionFeed(f'http://127.0.0.1:{port}', '')
    judge = oi.OnboardInference(
        benchmark=True,  # exercise the two fake servers together
        environ={'ANTHROPIC_API_KEY': FAKE_KEY, 'ONBOARD_LOCAL_PORT': str(model_port)},
        probe=lambda: SWITCH['internet'],
        api=lambda facts, call: oi.ask_api(
            facts, call, FAKE_KEY,
            lambda timeout: HTTPConnection('127.0.0.1', model_port, timeout=timeout)))
    failed, slowest = 0, [0.0]
    try:
        while True:
            failed += sum(not run_step(step, judge, feed, port, slowest) for step in STEPS)
            if not args.loop:
                break
        status, page = dashboard(port, '/')
        state = dashboard(port, '/api/state')[1]
        for name, ok in (('화면이 열림', status == 200 and '판단 기록' in page),
                         ('키가 기록에 없음', FAKE_KEY not in state),
                         ('버리거나 거절된 기록 없음', feed.dropped == feed.rejected == 0),
                         ('연결 상태 정상', json.loads(state)['link'] == 'ok')):
            print('통과 ' if ok else '실패 ', name)
            failed += not ok
        print(f'update+submit 최대 {slowest[0] * 1000:.1f} ms, 기록 {feed.seq}건')
        print('결과:', f'실패 {failed}건' if failed else '모두 통과',
              '(가짜 모델 기준. 실제 모델·통신·로봇은 미확인)')
    except KeyboardInterrupt:
        print(f'\n중단함 (그때까지 실패 {failed}건)')
    finally:
        judge.close()
        feed.close()
        for server in (screen, models):
            server.shutdown()
            server.server_close()
    return 1 if failed else 0


if __name__ == '__main__':
    sys.exit(main())
