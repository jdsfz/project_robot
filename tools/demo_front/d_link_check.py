#!/usr/bin/env python3
"""
D 관제의 C 임무 TCP 연결(모의 아님)을 확인하고 증거를 JSON으로 남긴다. 표준 라이브러리만.

  python3 d_link_check.py <d_http_port> <expected_c_tcp_port> <out.json> [timeout_sec=90]

D GET http://127.0.0.1:<d_http_port>/api/state 의 mission_link(D mission_tcp.py view())가
kind 'tcp', status 'connected', env 'gazebo', port = <expected_c_tcp_port> 이고 mock.mission_link가
정확히 False이면 연결로 본다. 그 밖(모의, 필드 없음)은 실패다. shared.mission(상태·C estop 판단,
D 5601a73 #75 형식 state.estop)은 판정에 쓰지 않고 기록만 한다. 종료 코드 0 = 연결 확인, 1 = 확인 못 함.
"""
import json
import sys
import time
import urllib.request


def judge(state, tcp_port, env='gazebo'):
    """(ok, 사유). state = /api/state JSON."""
    state = state if isinstance(state, dict) else {}
    link = state.get('mission_link')
    mock = state.get('mock')
    if not isinstance(mock, dict) or mock.get('mission_link') is not False:
        got = mock.get('mission_link') if isinstance(mock, dict) else mock
        return False, f'mock.mission_link={got!r} (False가 아님)'
    if not isinstance(link, dict):
        return False, 'mission_link 없음 (D 버전 확인)'
    if link.get('kind') != 'tcp':
        return False, f'mission_link.kind={link.get("kind")!r} (모의 연결)'
    if link.get('port') != tcp_port:
        return False, f'port={link.get("port")!r} != {tcp_port}'
    if link.get('status') != 'connected':
        return False, f'status={link.get("status")!r}'
    if link.get('env') != env:
        return False, f'env={link.get("env")!r} != {env!r}'
    return True, f'tcp 127.0.0.1:{tcp_port} connected env={env} run_id={link.get("run_id")}'


def shared_mission(state):
    """D /api/state shared.mission (D 5601a73 #75 형식): 상태와 C가 보낸 estop 판단. 기록만."""
    item = ((state or {}).get('shared') or {}).get('mission')
    if not isinstance(item, dict):
        return {'present': False}
    value = item.get('value') if isinstance(item.get('value'), dict) else {}
    return {'present': True, 'status': item.get('status'), 'age_s': item.get('age_s'),
            'estop': value.get('estop'), 'mission_id': value.get('mission_id'),
            'phase': value.get('phase')}


def fetch(http_port):
    with urllib.request.urlopen(f'http://127.0.0.1:{http_port}/api/state', timeout=2) as r:
        return json.load(r)


def main(argv):
    http_port, tcp_port, out = int(argv[1]), int(argv[2]), argv[3]
    limit = float(argv[4]) if len(argv) > 4 else 90.0
    t0 = time.monotonic()
    ok, why, link, mock, shared = False, 'no response', None, None, None
    while time.monotonic() - t0 < limit:
        try:
            state = fetch(http_port)
            ok, why = judge(state, tcp_port)
            link, mock = state.get('mission_link'), state.get('mock')
            shared = shared_mission(state)
        except (OSError, ValueError) as e:
            ok, why = False, f'D 응답 없음: {e}'
        if ok:
            break
        time.sleep(2)
    evidence = {'ok': ok, 'why': why, 'checked_after_s': round(time.monotonic() - t0, 1),
                'wall': time.strftime('%Y-%m-%dT%H:%M:%S%z'),
                'd_http_port': http_port, 'c_tcp_port': tcp_port, 'mission_link': link, 'mock': mock, 'shared_mission': shared}
    try:
        with open(out, 'w', encoding='utf-8') as f:
            json.dump(evidence, f, ensure_ascii=False, indent=1)
    except OSError as e:
        print(f'D_LINK FAIL 증거 기록 실패 {out}: {e}', flush=True)
        return 1
    print(f'D_LINK {"OK" if ok else "FAIL"} {why}', flush=True)
    return 0 if ok else 1


if __name__ == '__main__':
    if len(sys.argv) < 4:
        print(__doc__, file=sys.stderr)
        sys.exit(2)
    sys.exit(main(sys.argv))
