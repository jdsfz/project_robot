#!/usr/bin/env python3
"""
로봇 Pi 5 의 SD 카드·설치 상태 점검 — 읽기 전용 (sudo·설치·장치 열기·ROS 실행 없음).

C 임의, 다른 파트 미합의. 통과해도 실물 구동 허가가 아니다. 새 이미지에는 저장소가 없으므로
이 파일 하나만 복사해도 돈다(표준 라이브러리만 씀).

사용 (Pi 에서 일반 계정으로):
  python3 pi_host_check.py                  설치 전: OS, 아키텍처, 루트 읽기 전용, 저장장치 오류
  python3 pi_host_check.py --post-install   설치·재로그인 뒤: 위 + ROS, 빌드, Raspbot_Lib, 장치 파일
  옵션: --json, --ws 저장소경로 (--post-install 에서만 씀)
  python3 pi_host_check.py --role robot-pi|sub-pi|cctv-pi [--post-install]
      장치를 나눠 쓸 때(DEC-012 제안). 그 장치가 맡는 것만 요구하고 다른 장치의 것은 요구하지 않는다.
      robot-pi(Pi 5): 모터·카메라   sub-pi(Pi 4): 이동 연산(Nav2, 잠정)   cctv-pi(Pi 4): 영상만
      cctv-pi 의 CSI 카메라는 이 도구가 판정하지 못해 --post-install 결과가 OK 가 되지 않는다(직접 확인).
      기종, 저전압 기록, 시계, 네트워크 링크도 본다. --role 이 없으면 Pi 5 한 대에 다 올린 구성이다.

설치 스크립트는 tools/pi_setup.sh 와 tools/pi_setup/pi_setup.sh 둘이고, 어느 쪽으로 설치해도
되도록 두 쪽이 공통으로 갖추는 것 가운데 real.launch.py·nav.launch.py 에 필요한 것만 본다.

종료 코드: 0 = 모두 OK, 1 = FAIL 있음, 2 = FAIL 은 없지만 미확인 있음 (인자 오류도 2).
"""

import argparse
import errno
import hashlib
import json
import os
from pathlib import Path
import platform
import re
import stat
import subprocess
import sys
import time

OK, FAIL, UNKNOWN = 'OK', 'FAIL', '미확인'
JOURNAL = ('journalctl', '-k', '-b', 'all', '--no-pager', '-o', 'short-iso')
JOURNAL_TIMEOUT_SEC = 60
ROS = 'opt/ros/jazzy'

# 실물 launch 가 쓰는 ROS 패키지와 실행 파일(None: 라이브러리·플러그인).
# test_pi_host_check.py 가 launch·nav2.yaml 과 맞는지 확인한다.
ROS_NEEDS = {
    'rclpy': None, 'launch_ros': None, 'nav2_common': None,
    'tf2_ros': 'static_transform_publisher',
    'usb_cam': 'usb_cam_node_exe', 'compressed_image_transport': None,
    'nav2_map_server': 'map_server', 'nav2_planner': 'planner_server',
    'nav2_controller': 'controller_server', 'nav2_behaviors': 'behavior_server',
    'nav2_velocity_smoother': 'velocity_smoother', 'nav2_bt_navigator': 'bt_navigator',
    'nav2_lifecycle_manager': 'lifecycle_manager', 'nav2_navfn_planner': None,
    'nav2_regulated_pure_pursuit_controller': None, 'nav2_costmap_2d': None,
}
WS_FILES = (
    'install/setup.bash',
    'install/project_robot_interfaces/share/project_robot_interfaces/package.xml',
    'install/raspbot_bringup/share/raspbot_bringup/launch/real.launch.py',
    'install/raspbot_bringup/share/raspbot_bringup/launch/nav.launch.py',
    'install/raspbot_bringup/lib/raspbot_bringup/raspbot_driver',
    'install/raspbot_bringup/lib/raspbot_bringup/safety_monitor',
    'install/raspbot_bringup/lib/raspbot_bringup/robot_status',
    'simulation/models/raspbot/make_raspbot.py',    # real.launch.py 가 직접 import 한다
)
# 두 설치 스크립트가 고정한 같은 커밋의 파일. 값은 tools/pi_setup/pi_setup.sh 와 같다(시험이 확인).
LIB_DIR = 'usr/local/lib/python3.12/dist-packages/Raspbot_Lib'
LIB_SHA = {
    'Raspbot_Lib.py': 'c135950d1ae178dfc7f28e859140a203e2e16de912af0c9c6b1e09b2822ce7d2',
    '__init__.py': 'f23784e2b3e23bbbbf28708a6d1ba2d072a1bee4e10020b4dd3b83b140a1aafc',
}
DEVICES = {'dev/i2c-1': '모터 보드 I2C', 'dev/video0': '카메라'}

# --role: DEC-012(라즈봇 Pi 2대, 세부 논의 필요)와 DEC-011(CCTV Pi 4)을 C 가 점검용으로 옮긴 잠정
# 구분이다. C 임의, 다른 파트 미합의: 토픽 분담·적용 시점은 정해지지 않았고, sub-pi 가 Nav2 를
# 돌린다는 것도, CCTV 영상을 어떤 노드로 내는지도(미구현) 정해지지 않았다. 정해지면 여기를 고친다.
NAV_ROS = {p: e for p, e in ROS_NEEDS.items() if p.startswith('nav2_') and p != 'nav2_common'}
SHARED_ROS = ('rclpy', 'launch_ros', 'nav2_common', 'tf2_ros')     # 두 launch 가 모두 쓴다
SHARED_WS = WS_FILES[:2]
ROLES = {
    'robot-pi': {
        'does': '모터 구동·카메라·비상정지 (real.launch.py)', 'model': 'Raspberry Pi 5',
        'ros': (*SHARED_ROS, 'usb_cam', 'compressed_image_transport'),
        'ws': tuple(f for f in WS_FILES if 'nav.launch' not in f),
        'lib': True, 'devices': DEVICES, 'wired': True},
    'sub-pi': {
        'does': '이동 연산 (nav.launch.py 의 Nav2, 잠정)', 'model': 'Raspberry Pi 4',
        'ros': (*SHARED_ROS, *NAV_ROS),
        'ws': (*SHARED_WS, *(f for f in WS_FILES if 'nav.launch' in f)),
        'lib': False, 'devices': {}, 'wired': True},
    'cctv-pi': {
        'does': '영상만 (발행 노드는 미구현·방식 미정)', 'model': 'Raspberry Pi 4',
        'ros': ('rclpy', 'sensor_msgs'), 'ws': (),
        'lib': False, 'devices': {}, 'csi_camera': True, 'wired': False},
}
# cctv-pi 의 카메라는 CSI ov5647 이고 rpicam-vid 로 읽는다 (B 12-22 측정). /dev/video0 은 카메라가
# 없어도 생기고 있어도 USB 카메라처럼 열리지 않으므로, 이 역할의 카메라는 판정하지 않는다.
CSI_LOG = re.compile(r'ov5647|unicam', re.IGNORECASE)
CSI_BY_HAND = ('직접 확인: rpicam-hello --list-cameras (또는 libcamera-hello --list-cameras) 에 '
               'ov5647 이 나오는지, rpicam-vid 로 영상이 나오는지')
UNDERVOLTAGE = re.compile(r'under-?voltage detected', re.IGNORECASE)
CLOCK_FLOOR = 1796083200        # 2026-12-01 UTC. 이보다 이르면 시계가 맞춰지지 않은 것이다
SYNCED = 'run/systemd/timesync/synchronized'
ROS_ENV = ('ROS_DOMAIN_ID', 'RMW_IMPLEMENTATION', 'ROS_AUTOMATIC_DISCOVERY_RANGE',
           'ROS_LOCALHOST_ONLY')
# 장치를 열거나 움직여야 알 수 있어 이 도구가 보지 않는 것. 종료 코드에 넣지 않는다.
MANUAL = (
    '모터 보드 0x2b 응답: 설치 스크립트의 마지막 점검, 또는 sudo i2cdetect -y 1',
    '카메라 실제 영상과 ROS 토픽: real.launch.py 실행 뒤 pi_link_check.py',
    '모터·서보·비상정지 동작: 현장 절차에 따라 사람이 확인',
)
ROLE_MANUAL = {
    'robot-pi': MANUAL,
    'sub-pi': ('Nav2 기동과 목표 수행: nav.launch.py 실행 뒤 사람이 확인',),
    'cctv-pi': ('CSI 카메라(ov5647) 인식과 영상: rpicam-hello --list-cameras, rpicam-vid. '
                '이 도구는 판정하지 않으므로 결과가 OK 가 되지 않는다(다른 문제가 없으면 미확인, 종료 코드 2)',
                'CCTV 영상 발행 노드와 실제 영상: 노드가 정해진 뒤 서버에서 pi_link_check.py'),
}
SPLIT_MANUAL = (
    '장치 사이 시각 차이: 두 장치에서 date -u +%s.%N 을 비교 (이 도구는 재지 않음)',
    '상대 장치와 통신: ping, ros2 topic list (ROS_DOMAIN_ID 가 같아야 함)',
    '주행·카메라·모터를 함께 켠 상태의 저전압: vcgencmd get_throttled (0x0 이어야 함)',
)


def run_command(argv):
    """(종료 코드, 표준 출력). 실행할 수 없으면 OSError 나 SubprocessError."""
    done = subprocess.run(argv, stdin=subprocess.DEVNULL, capture_output=True, text=True,
                          errors='replace', timeout=JOURNAL_TIMEOUT_SEC,
                          env={**os.environ, 'LC_ALL': 'C'})
    return done.returncode, done.stdout


def unreadable(error):
    """읽기 실패의 판정: 권한이 없으면 미확인, 파일이 없거나 깨졌으면 FAIL."""
    if isinstance(error, PermissionError):
        return UNKNOWN, '읽을 권한 없음'
    if error.errno in (errno.ENOENT, errno.ENOTDIR):
        return FAIL, '없음'
    return FAIL, f'읽기 오류: {error.strerror}'     # EIO, EUCLEAN 등 카드 손상 가능


def check_paths(name, base, paths, *, empty_ok=()):
    """파일이 모두 있고 비어 있지 않은지. empty_ok 는 크기 0 이 정상인 파일."""
    bad = []
    for path in paths:
        try:
            if not (base / path).stat().st_size and path not in empty_ok:
                bad.append((FAIL, f'{path} 크기 0'))
        except OSError as error:
            status, why = unreadable(error)
            bad.append((status, f'{path} {why}'))
    if not bad:
        return name, OK, f'{len(paths)}개 있음'
    status = FAIL if any(s == FAIL for s, _ in bad) else UNKNOWN
    return name, status, '; '.join(why for _, why in bad)


def check_os(sysroot, machine):
    try:
        text = (sysroot / 'etc/os-release').read_text(encoding='utf-8')
    except (OSError, ValueError) as error:
        release = ('OS', UNKNOWN, f'/etc/os-release 를 읽지 못함: {error}')
    else:
        values = {k: v.strip('"\'') for k, _, v in
                  (line.strip().partition('=') for line in text.splitlines())}
        good = (values.get('ID'), values.get('VERSION_ID')) == ('ubuntu', '24.04')
        name = values.get('PRETTY_NAME', '이름 없음')
        release = ('OS', OK, name) if good else ('OS', FAIL, f'Ubuntu 24.04 가 아님: {name}')
    return [release, ('아키텍처', OK if machine == 'aarch64' else FAIL,
                      machine if machine == 'aarch64' else f'aarch64(Pi) 가 아님: {machine}')]


def root_block(sysroot, device):
    """루트 파일시스템 블록 장치의 sysfs 경로. 알 수 없으면(overlay 등) None."""
    link = sysroot / f'sys/dev/block/{os.major(device)}:{os.minor(device)}'
    try:
        return link.resolve(strict=True)
    except (OSError, RuntimeError):
        return None


def check_ext4_count(sysroot, block):
    """루트 ext4 가 파일시스템 안에 누적한 오류 수. 재부팅해도 남는다."""
    name = 'ext4 누적 오류'
    if block is None:
        return name, UNKNOWN, '루트의 블록 장치를 찾지 못함'
    try:
        count = int((sysroot / 'sys/fs/ext4' / block.name / 'errors_count').read_text())
    except (OSError, ValueError) as error:
        return name, UNKNOWN, f'{block.name} 의 errors_count 를 읽지 못함: {error}'
    return name, FAIL if count else OK, f'{block.name} {count}건'


def storage_error(host):
    """
    커널 로그의 저장장치 오류 줄. host 는 루트 카드의 mmc 이름, 모르면 None(모든 mmc).

    tools/pi_setup.sh 의 card_errors 에 12-22 의 SQUASHFS 오류와 ext4 재기록·읽기 전용 전환을 더했다.
    """
    return re.compile(
        r'ext4-fs error|ext4-fs \(.*\): error count since last fsck|squashfs error'
        r'|remounting filesystem read-only'
        rf'|\b{host or "mmc[0-9]+"}\b.*(tuning failed|i/o error)|i/o error.*mmcblk',
        re.IGNORECASE)


def read_journal(run):
    """(종료 코드, 본문, 실행 오류). 한 번만 읽어 저장장치·저전압 점검이 같이 쓴다."""
    try:
        return (*run(JOURNAL), None)
    except (OSError, subprocess.SubprocessError) as error:
        return 1, '', error


def check_kernel_log(block, journal):
    """남아 있는 모든 부팅의 커널 로그. 로그를 실제로 읽었다는 증거가 없으면 OK 로 하지 않는다."""
    name = '커널 로그 저장장치 오류'
    by_hand = '직접 확인: sudo dmesg | grep -iE "ext4-fs error|mmc|i/o error"'
    code, text, error = journal
    if error is not None:
        return name, UNKNOWN, f'journalctl 실행 실패({type(error).__name__}). {by_hand}'
    found = re.search(r'/mmc_host/(mmc\d+)/', str(block or ''))
    pattern = storage_error(found and found.group(1))
    lines = [line for line in text.splitlines() if pattern.search(line)]
    if lines:
        return name, FAIL, f'{len(lines)}줄, 마지막: {lines[-1].strip()[:200]}'
    if code or 'Linux version' not in text:
        return name, UNKNOWN, f'로그를 다 읽지 못함(권한 또는 기록 없음). {by_hand}'
    return name, OK, f'0줄 (부팅 {text.count("Linux version")}회 기록)'


def check_raspbot_lib(sysroot):
    bad = []
    for file, wanted in LIB_SHA.items():
        try:
            if hashlib.sha256((sysroot / LIB_DIR / file).read_bytes()).hexdigest() != wanted:
                bad.append((FAIL, f'{file} 내용이 고정한 커밋과 다름'))
        except OSError as error:
            status, why = unreadable(error)
            bad.append((status, f'{file} {why}'))
    if not bad:
        return 'Raspbot_Lib', OK, 'sha256 일치'
    status = FAIL if any(s == FAIL for s, _ in bad) else UNKNOWN
    return 'Raspbot_Lib', status, f'/{LIB_DIR}: ' + '; '.join(why for _, why in bad)


def check_device(sysroot, path, label):
    """장치 파일의 종류와 권한만 본다. 열지 않는다."""
    name = f'{label} /{path}'
    try:
        mode = (sysroot / path).stat().st_mode
    except OSError as error:
        return (name, *unreadable(error))
    if not stat.S_ISCHR(mode):
        return name, FAIL, '문자 장치가 아님'
    if not os.access(sysroot / path, os.R_OK | os.W_OK):
        return name, FAIL, '이 계정에 권한 없음 (i2c·video 그룹, 설치 뒤 재로그인)'
    return name, OK, '있음, 권한 있음 (열어 보지 않음)'


def read_text(path):
    try:
        return path.read_text(errors='replace').strip('\0\n ')
    except OSError:
        return '모름'


def check_model(sysroot, wanted):
    model = read_text(sysroot / 'proc/device-tree/model')
    if model == '모름':
        return 'Pi 기종', UNKNOWN, f'/proc/device-tree/model 을 읽지 못함 (기대: {wanted})'
    if wanted in model:
        return 'Pi 기종', OK, model
    return 'Pi 기종', FAIL, f'{model} — 이 역할은 {wanted} (다른 장치이거나 --role 이 틀림)'


def check_undervoltage(sysroot, journal):
    """펌웨어 저전압 경보(hwmon rpi_volt)와 커널 로그의 기록. 둘 다 못 읽으면 미확인."""
    name, read, found = '저전압', [], []
    for hwmon in sorted((sysroot / 'sys/class/hwmon').glob('hwmon*')):
        if read_text(hwmon / 'name') == 'rpi_volt':
            alarm = read_text(hwmon / 'in0_lcrit_alarm')
            if alarm in ('0', '1'):
                read.append('hwmon 경보 ' + alarm)
                found += ['지금 저전압 경보(hwmon rpi_volt)'] * (alarm == '1')
    code, text, error = journal
    lines = [line for line in text.splitlines() if UNDERVOLTAGE.search(line)]
    if lines:
        found.append(f'커널 로그 {len(lines)}줄, 마지막: {lines[-1].strip()[:160]}')
    elif error is None and not code and 'Linux version' in text:
        read.append('커널 로그 0줄')
    if found:
        return name, FAIL, '; '.join(found) + ' — 전원 배선·용량 확인 (DEC-012)'
    if not read:
        return name, UNKNOWN, '경보 파일도 커널 로그도 읽지 못함. 직접 확인: vcgencmd get_throttled'
    return name, OK, '; '.join(read) + ' (점검 시점까지의 기록일 뿐, 부하 중 값은 따로 확인)'


def check_csi_camera(sysroot, journal):
    """cctv-pi 전용: 늘 미확인. 본 흔적만 적고 사람이 확인할 명령을 안내한다."""
    code, text, error = journal
    seen = ['/dev/video0 ' + ('있음' if (sysroot / 'dev/video0').exists() else '없음')]
    if error is None and 'Linux version' in text:
        lines = sum(bool(CSI_LOG.search(line)) for line in text.splitlines())
        seen.append(f'커널 로그의 ov5647·unicam {lines}줄')
    return ('카메라 (CSI, 직접 확인)', UNKNOWN,
            f'이 도구로는 판정할 수 없음 (참고: {", ".join(seen)} — 어느 쪽도 카메라 동작의 '
            f'증거가 아님). {CSI_BY_HAND}')


def check_clock(sysroot, now):
    """시계가 맞춰졌는지. 다른 장치와의 시각 차이는 재지 않는다."""
    if now < CLOCK_FLOOR:
        return '시계', FAIL, '2026-12-01 보다 이전 (맞춰지지 않음: 장치 사이 시각이 어긋남)'
    if (sysroot / SYNCED).exists():
        return '시계', OK, 'systemd-timesyncd 가 동기했다고 표시함 (장치 사이 차이는 따로 확인)'
    return '시계', UNKNOWN, ('동기 여부를 알 수 없음 (timesyncd 표시 없음, chrony 는 보지 못함). '
                           '직접 확인: timedatectl 또는 chronyc tracking')


def interfaces(sysroot):
    """실제 네트워크 장치의 {이름: (유선 여부, 링크 여부)}. 주소는 읽지 않는다."""
    out = {}
    for path in sorted((sysroot / 'sys/class/net').glob('*')):
        if path.name != 'lo' and (path / 'device').exists():
            wired = not ((path / 'wireless').exists() or (path / 'phy80211').exists())
            out[path.name] = (wired, read_text(path / 'carrier') == '1')
    return out


def check_link(sysroot, wired_only):
    name = '유선 랜 링크' if wired_only else '네트워크 링크'
    up = [n for n, (wired, link) in interfaces(sysroot).items()
          if link and (wired or not wired_only)]
    if up:
        return name, OK, f'{", ".join(up)} 연결됨 (상대 장치와의 통신은 따로 확인)'
    why = '상대 Pi 전원과 UTP 랜선(DEC-012)' if wired_only else '무선·유선 연결'
    return name, UNKNOWN, f'연결된 링크가 없음. {why}을 확인한 뒤 다시 실행'


def split_info(sysroot, role, env):
    """판정에 쓰지 않는 참고 정보. 주소가 들어갈 수 있는 값은 싣지 않는다."""
    values = [f'{k}={env.get(k) or "미설정"}' for k in ROS_ENV]
    values.append(f'ROS_STATIC_PEERS={"설정됨" if env.get("ROS_STATIC_PEERS") else "미설정"}')
    local = (env.get('ROS_LOCALHOST_ONLY') == '1'
             or env.get('ROS_AUTOMATIC_DISCOVERY_RANGE') in ('LOCALHOST', 'OFF'))
    nets = [f'{n}={"유선" if wired else "무선"}·{"연결" if link else "끊김"}'
            for n, (wired, link) in interfaces(sysroot).items()]
    return {
        '역할': f'{role} — {ROLES[role]["does"]}. DEC-012 제안을 옮긴 잠정 구분(C 임의, 미합의)',
        'ROS 환경(이 터미널)': ', '.join(values) + (
            ' — 이 장치 안으로 제한됨: 다른 장치와 통신할 수 없음' if local else
            ' — 모든 장치가 같은 ROS_DOMAIN_ID 여야 함'),
        '네트워크 장치': ', '.join(nets) or '없음'}


def card_info(sysroot, block):
    """판정에 쓰지 않는 참고 정보. 카드 일련번호는 읽지 않는다."""
    read = read_text
    info = {'기종': read(sysroot / 'proc/device-tree/model')}
    if block is not None and '/mmc_host/' in str(block):
        disk = block.parent if (block / 'partition').exists() else block
        info['SD 카드'] = ', '.join(f'{k}={read(disk / "device" / k)}'
                                  for k in ('manfid', 'name', 'date'))
        info['비교'] = '손상됐던 카드는 manfid 0xfe, name SD, date 2001년 1월 (B 진행기록 12-24)'
    return info


def report(*, post_install=False, ws=None, sysroot=Path('/'), run=run_command,
           machine=None, device=None, flags=None, role=None, env=None, now=None):
    """점검 결과 dict. role 이 None 이면 Pi 5 한 대 구성. 뒤쪽 인자는 시험에서 가짜 Pi 를 넣는다."""
    sysroot = Path(sysroot)
    device = os.stat('/').st_dev if device is None else device
    flags = os.statvfs('/').f_flag if flags is None else flags
    block = root_block(sysroot, device)
    read_only = bool(flags & os.ST_RDONLY)
    journal = read_journal(run)
    spec = ROLES.get(role) or {'ros': tuple(ROS_NEEDS), 'ws': WS_FILES, 'lib': True,
                               'devices': DEVICES}
    items = check_os(sysroot, machine or platform.machine())
    items += [
        ('루트 파일시스템', FAIL if read_only else OK,
         '읽기 전용 (카드 오류로 바뀌었을 수 있음)' if read_only else '쓰기 가능으로 마운트됨'),
        check_ext4_count(sysroot, block),
        check_kernel_log(block, journal)]
    if role:
        items += [check_model(sysroot, spec['model']), check_undervoltage(sysroot, journal),
                  check_clock(sysroot, time.time() if now is None else now),
                  check_link(sysroot, spec['wired'])]
    if post_install:
        index = {p: f'share/ament_index/resource_index/packages/{p}' for p in spec['ros']}
        exes = [f'lib/{p}/{ROS_NEEDS[p]}' for p in spec['ros'] if ROS_NEEDS.get(p)]
        items.append(check_paths('ROS 패키지', sysroot / ROS, [*index.values(), *exes],
                                 empty_ok=index.values()))
        if spec['ws']:
            items.append(check_paths('작업공간 빌드', Path(ws), spec['ws']))
        if spec['lib']:
            items.append(check_raspbot_lib(sysroot))
        items += [check_device(sysroot, path, label) for path, label in spec['devices'].items()]
        if spec.get('csi_camera'):
            items.append(check_csi_camera(sysroot, journal))
    states = {status for _, status, _ in items}
    result = {
        'mode': 'post-install' if post_install else 'pre-install',
        'verdict': FAIL if FAIL in states else UNKNOWN if UNKNOWN in states else OK,
        'checks': [{'name': n, 'status': s, 'detail': d} for n, s, d in items],
        'info': card_info(sysroot, block),
        'manual': list(MANUAL) if post_install else [],
        'note': 'OK 여도 카드가 앞으로 정상이라는 보증이나 실물 구동 허가가 아니다. '
                'C 임의, 다른 파트 미합의.'}
    if role:
        result['role'] = role
        result['info'] |= split_info(sysroot, role, os.environ if env is None else env)
        result['manual'] = [*ROLE_MANUAL[role], *SPLIT_MANUAL] if post_install else []
        result['note'] += (' 역할별 기준은 DEC-012 제안을 옮긴 잠정 값이다(토픽 분담·적용 시점 미정, '
                           'sub-pi 의 Nav2 와 cctv-pi 의 발행 방식도 미정).')
    return result


def inventory(root=Path('/')):
    """Device.board_id와 같은 식별값. 명령 인자·일련번호 원문은 저장하지 않는다."""
    board = None
    for path in ('proc/device-tree/serial-number', 'sys/firmware/devicetree/base/serial-number'):
        serial = read_text(root / path)
        if re.fullmatch('[0-9a-fA-F]+', serial) and int(serial, 16):
            board = hashlib.sha256(('robot_mission:board:' + serial.lower()).encode()).hexdigest()[:32]
            break
    watch = {'raspbot_driver', 'safety_monitor', 'mission_node', 'mission_watchdog',
             'controller_server', 'bt_navigator', 'usb_cam_node_exe', 'device_agent'}
    active = []
    for proc in (root / 'proc').glob('[0-9]*'):
        try:
            argv = (proc / 'cmdline').read_bytes().split(b'\0')
        except FileNotFoundError:
            continue
        except OSError:
            active.append('unreadable')
            continue
        for arg in argv[:3]:
            name = Path(os.fsdecode(arg)).stem
            if name in watch:
                active.append(name)
                break
    return {'board_id': board, 'processes': sorted(active)}


def default_ws():
    """이 파일이 저장소 안에 있으면 그 저장소, 아니면 두 설치 안내의 위치 ~/project_robot."""
    here = Path(__file__).resolve().parents
    if len(here) > 2 and (here[2] / 'src/raspbot_bringup').is_dir():
        return here[2]
    return Path.home() / 'project_robot'


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[1])
    ap.add_argument('--inventory', action='store_true', help='JSON에 보드 식별값 및 주요 실행 프로세스 포함')
    ap.add_argument('--post-install', action='store_true', help='ROS·빌드·장치 파일도 점검')
    ap.add_argument('--ws', type=Path, default=default_ws(), help='저장소 경로 (기본: %(default)s)')
    ap.add_argument('--json', action='store_true')
    ap.add_argument('--role', choices=sorted(ROLES),
                    help='나눠 쓰는 장치의 역할 (DEC-012 제안, 잠정). 없으면 Pi 5 한 대 구성')
    args = ap.parse_args(argv)
    result = report(post_install=args.post_install, ws=args.ws, role=args.role)
    if args.inventory:
        result['inventory'] = inventory()
    if args.json:
        print(json.dumps(result, ensure_ascii=False, indent=1))
    else:
        print(f"[{result['verdict']}] {result['mode']}" + (f' role={args.role}' * bool(args.role)))
        for c in result['checks']:
            print(f"  {c['status']:<4} {c['name']}: {c['detail']}")
        for key, value in result['info'].items():
            print(f'  참고 {key}: {value}')
        for text in result['manual']:
            print(f'  직접 확인할 것: {text}')
        print(result['note'])
    return {OK: 0, FAIL: 1, UNKNOWN: 2}[result['verdict']]


if __name__ == '__main__':
    sys.exit(main())
