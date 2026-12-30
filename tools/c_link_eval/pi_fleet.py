"""PC에서 세 Pi의 호스트 점검을 모은다. --collect 전에는 통신하지 않는다."""
import argparse
from datetime import datetime, timezone
import json
import os
from pathlib import Path
import re
import subprocess
import sys
import tempfile

HERE = Path(__file__).resolve().parent
ROLES = ('robot-pi', 'sub-pi', 'cctv-pi')
TARGET = re.compile(r'(?:[a-zA-Z0-9_][a-zA-Z0-9_.-]*@)?[a-zA-Z0-9][a-zA-Z0-9_.-]*')
CODES = {'OK': 0, 'FAIL': 1, '미확인': 2}


def probe(role, target, post):
    if role not in ROLES or not TARGET.fullmatch(target):
        raise ValueError('invalid SSH destination')
    cmd = ['ssh', '-T', '-oBatchMode=yes', '-oConnectTimeout=6',
           '-oStrictHostKeyChecking=yes', '-oUpdateHostKeys=no',
           '-oClearAllForwardings=yes', '-oForwardAgent=no', '-oForwardX11=no',
           '--', target, 'python3', '-IB', '-', '--role', role, '--json', '--inventory']
    if post:
        cmd.append('--post-install')
    try:
        result = subprocess.run(cmd, input=(HERE / 'pi_host_check.py').read_bytes(),
                                capture_output=True, timeout=90)
        if result.returncode == 255:
            return {'error': 'SSH 연결 실패. 주소·호스트 키·계정 확인'}
        data = json.loads(result.stdout)
        mode = 'post-install' if post else 'pre-install'
        if (isinstance(data, dict) and data.get('role') == role and data.get('mode') == mode
                and CODES.get(data.get('verdict')) == result.returncode
                and isinstance(data.get('checks'), list) and data['checks']
                and isinstance(data.get('inventory'), dict)):
            return data
    except subprocess.TimeoutExpired:
        return {'error': '90초 초과'}
    except (ValueError, TypeError, OSError):
        pass
    return {'error': '호스트 검사 실행 또는 응답 형식 확인 필요'}


def assess(results):
    problems = []
    boards = {}
    for role in ROLES:
        row = results[role]
        if 'error' in row:
            problems.append(f"{role} {row['error']}")
            continue
        if row['verdict'] != 'OK':
            problems.append(f"{role} 호스트 검사 {row['verdict']}")
        inv = row['inventory']
        board = inv.get('board_id')
        if not isinstance(board, str) or not re.fullmatch('[0-9a-f]{32}', board):
            problems.append(f'{role} 보드 식별 불가')
        elif board in boards:
            problems.append(f'{role} 및 {boards[board]} 동일 보드')
        else:
            boards[board] = role
        if inv.get('processes') != []:
            problems.append(f'{role} 기존 프로세스 또는 조회 제한 확인 필요')
    return problems


def inputs():
    """Use the PC's existing ROS environment and subscribe only."""
    cmd = [sys.executable, str(HERE / 'pi_link_check.py'), '--json',
           '--include-observations', '--check-mission-inputs', '--diagnose-distributed']
    try:
        proc = subprocess.run(cmd, capture_output=True, timeout=40)
        data = json.loads(proc.stdout)
        if (proc.returncode in (0, 1) and isinstance(data, dict)
                and data.get('verdict') == ('FAIL' if proc.returncode else 'OK')
                and data.get('streams') and 'mission_inputs' in data):
            return data
    except (OSError, ValueError, subprocess.TimeoutExpired):
        pass
    return {'verdict': '실행 오류', 'streams': []}


def team_report(folder, results, summary, link):
    lines = [f'# 통합 점검 {folder.name}', '', summary['utc'], '',
             'C에서 관측한 결과입니다. 장비 배정과 실제 동작은 담당자가 확인합니다.', '',
             '| 호스트 | 검사 |', '|---|---|']
    for role, row in results.items():
        lines.append(f"| [{role}]({role}.json) | {row.get('verdict', '조회 실패')} |")
    lines += ['', '## 확인 사항', '']
    lines += ['- ' + issue for issue in summary['issues']] or ['- 자동 점검에서 발견한 문제 없음']
    if link:
        lines += ['', f"## [ROS 입력](inputs.json) · 도메인 {summary['domain']}", '',
                  '| 토픽 | 수신 수 | 판정 |', '|---|---:|---|']
        for stream in link['streams']:
            lines.append(f"| {stream['topic']} | {stream['count']} | {'OK' if stream['ok'] else 'FAIL'} |")
        lines += ['', 'C 임무 입력 대조 결과는 inputs.json의 mission_inputs에서 확인합니다.']
    else:
        lines += ['', 'ROS 입력은 점검하지 않았습니다.']
    lines += ['', '## 담당자 확인 기록', '', '공통 임무 ID 또는 시험 ID · 미기록', '',
              '| 담당 | 같은 시험에서 확인할 항목 | 결과와 근거 |', '|---|---|---|',
              '| A | 실물 위치·배터리·정지 상태와 주행 결과 | 미확인 |',
              '| B | 실제 영상·관측 상태와 대상 ID | 미확인 |',
              '| C | 대상 ID와 임무 ID 연결, 승인 경로와 복귀 기록 | 미확인 |',
              '| D | 동일 임무 표시, 요청 결과와 거부 사유 | 미확인 |',
              '', '전체 임무 검증은 보류합니다. 이 기록은 구동을 승인하지 않습니다.']
    (folder / 'report.md').write_text('\n'.join(lines) + '\n')


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--collect', action='store_true', help='SSH 읽기 전용 조회')
    parser.add_argument('--inputs', action='store_true', help='PC에서 기존 ROS 입력도 구독')
    parser.add_argument('--post-install', action='store_true', help='기본 경로 ~/project_robot 설치 상태 포함')
    for role in ROLES:
        parser.add_argument('--' + role, dest=role, default=role, metavar='[USER@]HOST')
    args = parser.parse_args(argv)
    targets = {role: vars(args)[role] for role in ROLES}
    if not all(TARGET.fullmatch(t) for t in targets.values()):
        parser.error('SSH 별칭 또는 [user@]host 형식을 사용하세요')
    if not args.collect:
        print('미리보기 (접속 없음)', targets, '설치 후 검사' if args.post_install else '기본 검사')
        return 0
    domain = os.getenv('ROS_DOMAIN_ID', '')
    if args.inputs and (not re.fullmatch('[0-9]{1,3}', domain) or int(domain) > 101):
        parser.error('공동 시험용 ROS_DOMAIN_ID(0~101)를 명시하세요')
    root = HERE.parents[1] / 'log/C/field'
    root.mkdir(parents=True, exist_ok=True)
    folder = Path(tempfile.mkdtemp(dir=root, prefix=datetime.now().strftime('%Y%m%d-%H%M%S-')))
    results = {}
    print(folder, flush=True)
    for role, target in targets.items():
        row = probe(role, target, args.post_install)
        results[role] = row
        print(role, row.get('verdict', row.get('error')), flush=True)
        with (folder / (role + '.json')).open('x') as out:
            json.dump(row, out, ensure_ascii=False, indent=2)
    issues = assess(results)
    link = inputs() if args.inputs else None
    if link:
        (folder / 'inputs.json').write_text(json.dumps(link, ensure_ascii=False, indent=2))
        if link['verdict'] != 'OK':
            issues.append('ROS 입력 ' + link['verdict'])
    summary = {'utc': datetime.now(timezone.utc).isoformat(), 'issues': issues,
               'domain': domain if link else None, 'inputs': link['verdict'] if link else None,
               'post_install': args.post_install, 'motion_authorized': False}
    team_report(folder, results, summary, link)
    (folder / 'summary.json').write_text(json.dumps(summary, ensure_ascii=False, indent=2))
    for issue in issues:
        print('-', issue)
    print('호스트 조회만 완료. ROS 통신·현장 배정·주행 가능 여부는 별도 확인.')
    return int(bool(issues))


if __name__ == '__main__':
    os.umask(0o077)
    raise SystemExit(main())
