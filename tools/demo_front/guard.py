#!/usr/bin/env python3
"""
시작 전 점검: 이미 도는 세션과 겹치면 시작하지 않는다(fail closed). 표준 라이브러리만.

  python3 guard.py --domain 49 --partition demo_front --port 8080 --port 8765

- 같은 사용자의 다른 프로세스 환경에 같은 ROS_DOMAIN_ID 또는 GZ_PARTITION이 있으면 충돌
  (자기 자신과 조상 프로세스 = 이 실행을 부른 셸·run.sh 는 뺀다). 남의 프로세스는 건드리지 않고 이름만 알린다.
- 127.0.0.1의 주어진 TCP 포트가 이미 쓰이면 충돌.
종료 코드 0 = 겹침 없음, 1 = 겹침(목록 출력), 2 = 인자 오류.
"""
import argparse
import os
import socket
import sys

DAEMON_MARKERS = ('_ros2_daemon', 'ros2-daemon')


def ancestors(pid):
    """pid와 그 조상 pid 집합 (/proc/<pid>/stat 의 ppid를 따라감)."""
    out = set()
    while pid > 1 and pid not in out:
        out.add(pid)
        try:
            with open(f'/proc/{pid}/stat', encoding='utf-8', errors='replace') as f:
                pid = int(f.read().rsplit(')', 1)[1].split()[1])
        except (OSError, ValueError, IndexError):
            break
    return out


def environ_of(pid):
    try:
        with open(f'/proc/{pid}/environ', 'rb') as f:
            raw = f.read()
    except OSError:
        return None
    env = {}
    for item in raw.split(b'\0'):
        k, sep, v = item.partition(b'=')
        if sep:
            env[k.decode(errors='replace')] = v.decode(errors='replace')
    return env


def cmdline_of(pid):
    """판정용(데몬 표시 찾기)으로만 쓴다. 출력하지 않는다."""
    try:
        with open(f'/proc/{pid}/cmdline', 'rb') as f:
            return f.read().replace(b'\0', b' ').decode(errors='replace')
    except OSError:
        return ''


def comm_of(pid):
    """출력용 실행 파일 이름 (인자·경로 없음)."""
    try:
        with open(f'/proc/{pid}/comm', encoding='utf-8', errors='replace') as f:
            return f.read().strip()[:32] or '?'
    except OSError:
        return '?'


def session_conflicts(domain, partition, skip, proc='/proc'):
    """(pid, 이유, 실행 파일 이름) 목록. 읽을 수 없는 프로세스(남의 것)는 건너뛴다."""
    found = []
    uid = os.getuid()
    for name in os.listdir(proc):
        if not name.isdigit() or int(name) in skip:
            continue
        pid = int(name)
        try:
            if os.stat(f'{proc}/{name}').st_uid != uid:
                continue
        except OSError:
            continue
        env = environ_of(pid)
        if not env:
            continue
        cmd = cmdline_of(pid)
        if any(d in cmd for d in DAEMON_MARKERS):
            continue    # ros2 CLI 발견 캐시 데몬: 로봇 세션이 아님 (B·C·D·A 노드를 띄우지 않음)
        why = []
        if domain is not None and env.get('ROS_DOMAIN_ID') == str(domain):
            why.append(f'ROS_DOMAIN_ID={domain}')
        if partition and env.get('GZ_PARTITION') == partition:
            why.append(f'GZ_PARTITION={partition}')
        if why:
            found.append((pid, ','.join(why), comm_of(pid)))
    return found


def port_busy(port, host='127.0.0.1'):
    s = socket.socket()
    try:
        s.bind((host, port))
        return False
    except OSError:
        return True
    finally:
        s.close()


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument('--domain', type=int, required=True)
    ap.add_argument('--partition', required=True)
    ap.add_argument('--port', type=int, action='append', default=[])
    a = ap.parse_args(argv)
    if not 0 <= a.domain <= 232 or not a.partition:
        print('guard: ROS_DOMAIN_ID 0~232, GZ_PARTITION 비어 있지 않아야 함', file=sys.stderr)
        return 2
    for p in a.port:
        if not 1 <= p <= 65535:
            print(f'guard: 포트 범위 밖 {p}', file=sys.stderr)
            return 2
    if len(set(a.port)) != len(a.port):
        print(f'guard: 같은 포트를 두 번 씀 {a.port}', file=sys.stderr)
        return 2
    bad = 0
    for pid, why, cmd in session_conflicts(a.domain, a.partition, ancestors(os.getpid())):
        print(f'guard: 이미 도는 프로세스와 겹침 pid={pid} {why} ({cmd})')
        bad = 1
    for p in a.port:
        if port_busy(p):
            print(f'guard: 127.0.0.1:{p} 이미 사용 중')
            bad = 1
    if bad:
        print('guard: 시작하지 않음. 다른 ROS_DOMAIN_ID·GZ_PARTITION·D_HTTP_PORT·D_TCP_PORT를 주거나 '
              '기존 세션을 그 세션에서 끝낼 것 (이 스크립트는 남의 프로세스를 끄지 않음)')
    return bad


if __name__ == '__main__':
    sys.exit(main())
