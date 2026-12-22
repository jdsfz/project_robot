#!/usr/bin/env python3
"""
D 관제가 이 실행의 C 임무 DB(와 켰다면 CCTV)를 실제로 보는지 D HTTP로 확인한다. 표준 라이브러리만.

  python3 d_inputs_check.py <d_http_port> <db 절대 경로> <out.json> [wait_sec=30]
                            [--mission <mid>] [--cctv <토픽>]

- DB: GET /api/history/missions 가 status=ok, events 읽기 ok 이고 db_path가 준 경로와 글자까지 같아야 한다.
  설치된 D가 mission_db_path를 모르면(오래된 설치본) 여기서 걸린다.
- --mission: 그 임무가 D 이력에 phase=completed 로 있어야 한다 (auto 완료 뒤 확인).
- --cctv: /api/state 의 cctv가 켜져 있고 토픽·전송이 맞고, 어댑터가 D 직접 구독으로 알려야 한다.
  영상이 안 온 것은 실패로 보지 않고 WARN으로 알린다 (화면 표시용이라 임무를 막지 않음).
종료 코드 0 = 확인됨, 1 = 아님, 2 = 인자 오류.
"""
import argparse
import json
import sys
import time
from urllib.parse import quote
import urllib.request


def judge_db(got, path, mission=''):
    """(ok, 사유). got = /api/history/missions 응답."""
    if not isinstance(got, dict):
        return False, f'임무 이력 응답 형식 이상: {got!r}'
    if got.get('db_path') != path:
        return False, f'D가 보는 DB {got.get("db_path")!r} != {path!r}'
    if got.get('status') != 'ok':
        return False, f'status={got.get("status")!r} {got.get("message")}'
    events = got.get('events')
    if not isinstance(events, dict) or events.get('ok') is not True:
        return False, f'events 읽기 실패: {events!r}'
    if mission:
        row = next((m for m in got.get('missions') or [] if m.get('mid') == mission), None)
        if row is None:
            return False, f'임무 {mission} 가 D 이력에 없음'
        if row.get('phase') != 'completed':
            return False, f'임무 {mission} 의 D 이력 phase={row.get("phase")!r} (completed 아님)'
    return True, f'D가 {path} 를 읽음' + (f', 임무 {mission} completed' if mission else '')


def judge_cctv(state, topic):
    """(ok, 사유, 영상 상태)."""
    state = state if isinstance(state, dict) else {}
    cctv = state.get('cctv') or {}
    status = ((state.get('shared') or {}).get('cctv') or {}).get('status')
    route = (state.get('telemetry') or {}).get('cctv_direct')
    if cctv.get('enabled') is not True or cctv.get('topic') != topic:
        return False, f'D CCTV 설정이 다름: {cctv!r}', status
    if cctv.get('transport') != 'raw' or route != topic:
        return False, f'transport={cctv.get("transport")!r} cctv_direct={route!r}', status
    return True, f'CCTV {topic} D 직접 구독', status


def fetch(port, path):
    with urllib.request.urlopen(f'http://127.0.0.1:{port}{path}', timeout=2) as r:
        return json.load(r)


def check(port, db, mission, cctv):
    """한 번 묻는다. (모두 ok, 증거 dict)."""
    got = {}
    try:
        history = fetch(port, '/api/history/missions?limit=500&q=' + quote(mission))
        ok, why = judge_db(history, db, mission)
        got['db'] = {'ok': ok, 'why': why, 'total': history.get('total')}
        if cctv:
            ok2, why2, frames = judge_cctv(fetch(port, '/api/state'), cctv)
            got['cctv'] = {'ok': ok2, 'why': why2, 'frames': frames}
            ok = ok and ok2
    except (OSError, ValueError, AttributeError) as e:
        return False, got | {'error': f'D 응답 이상: {e!r}'}
    return ok, got


def main(argv):
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('port', type=int)
    ap.add_argument('db')
    ap.add_argument('out')
    ap.add_argument('wait', type=float, nargs='?', default=30.0)
    ap.add_argument('--mission', default='')
    ap.add_argument('--cctv', default='')
    a = ap.parse_args(argv[1:])
    if not a.db.startswith('/') or not 0 <= a.wait <= 600:
        ap.error('db는 절대 경로, wait_sec은 0~600')
    end = time.monotonic() + a.wait
    while True:
        ok, got = check(a.port, a.db, a.mission, a.cctv)
        # 영상은 조금 더 기다려 본다. 그래도 없으면 알리기만 한다
        waiting = a.cctv and ok and got['cctv']['frames'] != 'ok'
        if (ok and not waiting) or time.monotonic() >= end:
            break
        time.sleep(0.5)
    for name in ('db', 'cctv'):
        if name in got:
            print(f'D_INPUT {name} {"OK" if got[name]["ok"] else "FAIL"} {got[name]["why"]}')
    if 'error' in got:
        print(f'D_INPUT FAIL {got["error"]}')
    if ok and waiting:
        print(f'D_INPUT cctv WARN 영상이 오지 않음 (상태 {got["cctv"]["frames"]!r})')
    try:
        with open(a.out, 'w', encoding='utf-8') as f:
            json.dump({'ok': ok, 'db_path': a.db, 'mission': a.mission} | got, f,
                      ensure_ascii=False, indent=1)
    except OSError as e:
        print(f'D_INPUT FAIL 증거 기록 실패 {a.out}: {e}')
        return 1
    return 0 if ok else 1


if __name__ == '__main__':
    sys.exit(main(sys.argv))
