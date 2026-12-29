"""pi_host_check 시험. 임시 폴더에 만든 가짜 Pi 만 쓴다 (sudo·실제 장치·로그 없음)."""

import json
import os
from pathlib import Path
import re
import shutil
import subprocess
import sys

import pytest

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
sys.path.insert(0, str(HERE))

import pi_host_check as hc  # noqa: E402,I100

DEVICE = os.makedev(179, 2)
BOOT = '2026-12-28T10:00:00+09:00 pi kernel: Linux version 6.8.0-raspi (buildd@x)\n'
LINE = '2026-12-28T10:00:01+09:00 pi kernel: '
NOW = hc.CLOCK_FLOOR + 86400
MODELS = {'robot-pi': 'Raspberry Pi 5 Model B Rev 1.0', 'sub-pi': 'Raspberry Pi 4 Model B Rev 1.5',
          'cctv-pi': 'Raspberry Pi 4 Model B Rev 1.4'}


def write(path, text='x'):
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(text, encoding='utf-8')


class Pi:
    """SD 카드로 부팅하고 설치까지 끝난 정상 Pi. 시험마다 하나씩 망가뜨린다."""

    def __init__(self, base):
        self.root, self.ws = base / 'root', base / 'ws'
        self.log, self.code, self.commands = BOOT, 0, []
        self.args = {'machine': 'aarch64', 'device': DEVICE, 'flags': 0}
        write(self.root / 'etc/os-release',
              'PRETTY_NAME="Ubuntu 24.04.5 LTS"\nVERSION_ID="24.04"\nID=ubuntu\n')
        disk = self.root / 'sys/devices/mmc_host/mmc0/mmc0:0001/block/mmcblk0'
        write(disk / 'mmcblk0p2/partition', '2\n')
        write(disk / 'device/manfid', '0x000003\n')
        write(disk / 'device/serial', '0xdeadbeef\n')
        link = self.root / 'sys/dev/block/179:2'
        link.parent.mkdir(parents=True)
        link.symlink_to(disk / 'mmcblk0p2')
        self.errors = self.root / 'sys/fs/ext4/mmcblk0p2/errors_count'
        write(self.errors, '0\n')
        for package, exe in hc.ROS_NEEDS.items():
            write(self.root / hc.ROS / 'share/ament_index/resource_index/packages' / package, '')
            if exe:
                write(self.root / hc.ROS / 'lib' / package / exe)
        for path in hc.WS_FILES:
            write(self.ws / path)
        for file in hc.LIB_SHA:
            write(self.root / hc.LIB_DIR / file, file)
        for path in hc.DEVICES:         # 진짜 문자 장치이면서 하드웨어가 아닌 것
            (self.root / path).parent.mkdir(exist_ok=True)
            (self.root / path).symlink_to('/dev/null')
        # --role 이 더 보는 것: 기종, 저전압 경보, 시계 동기 표시, 네트워크 장치
        self.role, self.env = None, {'ROS_DOMAIN_ID': '7', 'ROS_STATIC_PEERS': '192.0.2.1'}
        self.model = self.root / 'proc/device-tree/model'
        write(self.model, MODELS['robot-pi'] + '\0')
        write(self.root / 'sys/class/hwmon/hwmon0/name', 'cpu_thermal\n')
        self.alarm = self.root / 'sys/class/hwmon/hwmon1/in0_lcrit_alarm'
        write(self.alarm.parent / 'name', 'rpi_volt\n')
        write(self.alarm, '0\n')
        write(self.root / hc.SYNCED, '')
        write(self.root / hc.ROS / 'share/ament_index/resource_index/packages/sensor_msgs', '')
        net = self.root / 'sys/class/net'
        for name, carrier, extra in (('lo', '1', None), ('eth0', '1', 'device/x'),
                                     ('wlan0', '0', 'wireless/x'), ('docker0', '1', None)):
            write(net / name / 'carrier', carrier + '\n')
            if extra:
                write(net / name / 'device/x')
                write(net / name / extra)

    def as_role(self, role):
        self.role = role
        write(self.model, MODELS[role] + '\0')
        return self

    def run(self, argv):
        self.commands.append(argv)
        if isinstance(self.log, Exception):
            raise self.log
        return self.code, self.log

    def report(self, post=False):
        role = {'role': self.role, 'env': self.env, 'now': NOW} if self.role else {}
        return hc.report(post_install=post, ws=self.ws, sysroot=self.root, run=self.run,
                         **self.args, **role)

    def bad(self, post=False):
        return {c['name']: c['status'] for c in self.report(post)['checks']
                if c['status'] != hc.OK}


@pytest.fixture
def pi(tmp_path, monkeypatch):
    monkeypatch.setattr(hc, 'LIB_SHA', {
        f: hc.hashlib.sha256(f.encode()).hexdigest() for f in hc.LIB_SHA})
    return Pi(tmp_path)


def test_a_healthy_pi_passes_before_and_after_the_install(pi):
    before, after = pi.report(), pi.report(post=True)
    assert before['verdict'] == after['verdict'] == hc.OK
    assert len(before['checks']) == 5 and before['manual'] == []
    assert any('0x2b' in text for text in after['manual'])


def test_a_bare_image_is_only_judged_on_the_install_when_asked(pi, tmp_path):
    for path in ('opt', 'dev', 'usr'):
        (pi.root / path).rename(tmp_path / path)
    pi.ws = tmp_path / 'none'
    assert pi.bad() == {}
    assert pi.bad(post=True) == dict.fromkeys(
        ['ROS 패키지', '작업공간 빌드', 'Raspbot_Lib', '모터 보드 I2C /dev/i2c-1',
         '카메라 /dev/video0'], hc.FAIL)


@pytest.mark.parametrize('release', ['ID=ubuntu\nVERSION_ID="22.04"\n', 'ID=debian\n', ''])
def test_another_os(pi, release):
    write(pi.root / 'etc/os-release', release)
    assert pi.bad() == {'OS': hc.FAIL}


def test_another_architecture_and_a_read_only_root(pi):
    pi.args |= {'machine': 'x86_64', 'flags': os.ST_RDONLY | os.ST_NOSUID}
    assert pi.bad() == {'아키텍처': hc.FAIL, '루트 파일시스템': hc.FAIL}


def test_ext4_count_is_that_of_the_root_only(pi):
    write(pi.root / 'sys/fs/ext4/sda1/errors_count', '9\n')
    assert pi.bad() == {}
    write(pi.errors, '75\n')
    assert pi.bad() == {'ext4 누적 오류': hc.FAIL}


@pytest.mark.parametrize('case', ['missing', 'garbage', 'no_block_device'])
def test_an_unknown_ext4_count_is_not_a_pass(pi, case):
    if case == 'missing':
        pi.errors.unlink()
    elif case == 'garbage':
        write(pi.errors, '?')
    else:
        pi.args['device'] = os.makedev(0, 30)       # overlay 등
    assert pi.bad() == {'ext4 누적 오류': hc.UNKNOWN}
    assert pi.report()['verdict'] == hc.UNKNOWN


@pytest.mark.parametrize('line', [      # 앞의 넷은 A·B 문서에 적힌 12-22~12-24 증상
    'mmc0: Tuning failed, falling back to fixed sampling clock',
    'EXT4-fs error (device mmcblk0p2): ext4_readdir:1: inode #1691: comm logrotate: bad',
    'SQUASHFS error: Unable to read page, block 1, size 2',
    'EXT4-fs (mmcblk0p2): error count since last fsck: 75',
    'I/O error, dev mmcblk0, sector 1 op 0x0:(READ)',
    'EXT4-fs (mmcblk0p2): Remounting filesystem read-only'])
def test_card_errors_of_any_recorded_boot_fail(pi, line):
    pi.log = BOOT + LINE + line + '\n' + BOOT
    assert pi.bad() == {'커널 로그 저장장치 오류': hc.FAIL}
    pi.code, pi.log = 1, LINE + line        # 로그가 불완전해도 본 오류는 오류다
    assert pi.bad() == {'커널 로그 저장장치 오류': hc.FAIL}


@pytest.mark.parametrize('line', [
    'Kernel command line: root=/dev/mmcblk0p2 rootflags=errors=remount-ro',
    'EXT4-fs (mmcblk0p2): mounted filesystem 1-2 ro with ordered data mode.',
    'EXT4-fs (mmcblk0p2): re-mounted 1-2 r/w. Quota mode: none.',
    'mmc0: new ultra high speed SDR104 SDXC card at address 0001',
    'mmc1: Tuning failed, falling back to fixed sampling clock'])     # Wi-Fi 쪽, 카드가 아님
def test_normal_boot_lines_pass(pi, line):
    pi.log += LINE + line + '\n'
    assert pi.bad() == {}


def test_every_mmc_counts_when_the_card_is_unknown(pi):
    pi.args['device'] = os.makedev(0, 30)
    pi.log += LINE + 'mmc1: Tuning failed\n'
    assert pi.bad()['커널 로그 저장장치 오류'] == hc.FAIL


@pytest.mark.parametrize('log,code', [
    ('', 0), ('-- No entries --\n', 0), ('', 1), (BOOT, 1), (LINE + 'usb 1-1: new\n', 0),
    (FileNotFoundError(2, 'journalctl'), 0), (subprocess.TimeoutExpired('journalctl', 60), 0)])
def test_a_log_that_could_not_be_read_is_unknown(pi, log, code):
    pi.log, pi.code = log, code
    assert pi.bad() == {'커널 로그 저장장치 오류': hc.UNKNOWN}


@pytest.mark.parametrize('path,name', [
    ('root/opt/ros/jazzy/lib/usb_cam/usb_cam_node_exe', 'ROS 패키지'),
    ('ws/simulation/models/raspbot/make_raspbot.py', '작업공간 빌드'),
    (f'root/{hc.LIB_DIR}/__init__.py', 'Raspbot_Lib')])
def test_a_missing_or_emptied_file_fails(pi, tmp_path, path, name):
    write(tmp_path / path, '')
    assert pi.bad(post=True) == {name: hc.FAIL}
    (tmp_path / path).unlink()
    assert pi.bad(post=True) == {name: hc.FAIL}


@pytest.mark.parametrize('error,status', [
    (OSError(5, 'Input/output error'), hc.FAIL),
    (OSError(117, 'Structure needs cleaning'), hc.FAIL),
    (PermissionError(13, 'Permission denied'), hc.UNKNOWN)])
def test_unreadable_files(pi, monkeypatch, error, status):
    def read_bytes(path):
        raise error
    monkeypatch.setattr(Path, 'read_bytes', read_bytes)
    assert pi.bad(post=True) == {'Raspbot_Lib': status}


def test_devices_need_a_char_device_and_permission_and_are_never_opened(pi, monkeypatch):
    (pi.root / 'dev/video0').unlink()
    write(pi.root / 'dev/video0')
    monkeypatch.setattr(hc.os, 'access', lambda path, mode: 'i2c' not in str(path))
    opened = []
    real = Path.open

    def spy(self, *args, **kwargs):
        opened.append(str(self))
        return real(self, *args, **kwargs)
    monkeypatch.setattr(Path, 'open', spy)
    assert pi.bad(post=True) == {'모터 보드 I2C /dev/i2c-1': hc.FAIL,
                                 '카메라 /dev/video0': hc.FAIL}
    assert opened and not [p for p in opened if '/dev/' in p and '/sys/' not in p]


def test_the_only_command_reads_the_journal_without_sudo(pi):
    pi.report(post=True)
    assert pi.commands == [hc.JOURNAL]
    assert hc.JOURNAL[0] == 'journalctl'
    assert not [a for a in hc.JOURNAL if 'vacuum' in a or 'rotate' in a or 'flush' in a]


def test_card_identity_without_its_serial(pi):
    result = pi.report()
    assert 'manfid=0x000003' in result['info']['SD 카드']
    assert 'deadbeef' not in json.dumps(result)


@pytest.mark.parametrize('verdict,code', [(hc.OK, 0), (hc.FAIL, 1), (hc.UNKNOWN, 2)])
def test_json_and_exit_code(pi, monkeypatch, capsys, verdict, code):
    pi.log = {hc.OK: BOOT, hc.FAIL: BOOT + LINE + 'EXT4-fs error', hc.UNKNOWN: ''}[verdict]
    real = hc.report
    monkeypatch.setattr(hc, 'report', lambda **kw: real(**{
        **kw, 'ws': pi.ws, 'sysroot': pi.root, 'run': pi.run, **pi.args}))
    assert hc.main(['--json', '--post-install']) == code
    out = json.loads(capsys.readouterr().out)
    assert (out['verdict'], out['mode']) == (verdict, 'post-install')
    assert hc.main([]) == code
    assert capsys.readouterr().out.startswith(f'[{verdict}] pre-install')


# --role (DEC-012 제안을 옮긴 잠정 구분) ---------------------------------------

BASE = ['OS', '아키텍처', '루트 파일시스템', 'ext4 누적 오류', '커널 로그 저장장치 오류']
SPLIT = ['Pi 기종', '저전압', '시계']
INSTALL = {
    None: ['ROS 패키지', '작업공간 빌드', 'Raspbot_Lib', '모터 보드 I2C /dev/i2c-1',
           '카메라 /dev/video0'],
    'robot-pi': ['ROS 패키지', '작업공간 빌드', 'Raspbot_Lib', '모터 보드 I2C /dev/i2c-1',
                 '카메라 /dev/video0'],
    'sub-pi': ['ROS 패키지', '작업공간 빌드'],
    'cctv-pi': ['ROS 패키지', '카메라 (CSI, 직접 확인)'],
}
CSI = {'카메라 (CSI, 직접 확인)': hc.UNKNOWN}       # cctv-pi 설치 후 점검에 늘 남는 미확인
LINK = {'robot-pi': '유선 랜 링크', 'sub-pi': '유선 랜 링크', 'cctv-pi': '네트워크 링크'}


def names(result):
    return [c['name'] for c in result['checks']]


def test_without_a_role_nothing_changed(pi):
    before, after = pi.report(), pi.report(post=True)
    assert names(before) == BASE and names(after) == BASE + INSTALL[None]
    for result in (before, after):
        assert set(result) == {'mode', 'verdict', 'checks', 'info', 'manual', 'note'}
        assert set(result['info']) == {'기종', 'SD 카드', '비교'}
        assert 'DEC-012' not in json.dumps(result, ensure_ascii=False)
    assert after['manual'] == list(hc.MANUAL)


@pytest.mark.parametrize('role', sorted(hc.ROLES))
def test_a_healthy_device_passes_in_its_role(pi, role):
    before, after = pi.as_role(role).report(), pi.report(post=True)
    assert before['verdict'] == hc.OK, before
    assert pi.bad(post=True) == (CSI if role == 'cctv-pi' else {})
    assert names(before) == BASE + SPLIT + [LINK[role]]
    assert names(after) == names(before) + INSTALL[role]
    assert after['role'] == role and before['manual'] == []
    assert after['manual'][-3:] == list(hc.SPLIT_MANUAL)
    assert 'DEC-012' in after['note'] and '잠정' in after['info']['역할']


def remove(pi, *paths):
    for path in paths:
        for found in sorted(pi.root.parent.glob(path), reverse=True):
            if found.is_dir() and not found.is_symlink():
                shutil.rmtree(found)
            else:
                found.unlink()


OTHERS = {      # 그 역할이 쓰지 않는, 다른 장치의 것
    'robot-pi': ['root/opt/ros/jazzy/lib/nav2_*', 'root/opt/ros/jazzy/share/ament_index/'
                 'resource_index/packages/nav2_[!c]*', 'ws/install/raspbot_bringup/share/'
                 'raspbot_bringup/launch/nav.launch.py'],
    'sub-pi': ['root/usr', 'root/dev', 'root/opt/ros/jazzy/lib/usb_cam',
               'root/opt/ros/jazzy/share/ament_index/resource_index/packages/usb_cam',
               'root/opt/ros/jazzy/share/ament_index/resource_index/packages/compressed*',
               'ws/install/raspbot_bringup/lib', 'ws/simulation',
               'ws/install/raspbot_bringup/share/raspbot_bringup/launch/real.launch.py'],
    'cctv-pi': ['root/usr', 'root/dev/i2c-1', 'root/opt/ros/jazzy/lib', 'ws',
                'root/opt/ros/jazzy/share/ament_index/resource_index/packages/[!rs]*'],
}
OWN = {         # 그 역할이 쓰는 것 하나씩
    'robot-pi': [(f'root/{hc.LIB_DIR}/Raspbot_Lib.py', 'Raspbot_Lib'),
                 ('root/dev/i2c-1', '모터 보드 I2C /dev/i2c-1'),
                 ('root/opt/ros/jazzy/lib/usb_cam/usb_cam_node_exe', 'ROS 패키지'),
                 ('ws/install/raspbot_bringup/lib/raspbot_bringup/raspbot_driver', '작업공간 빌드')],
    'sub-pi': [('root/opt/ros/jazzy/lib/nav2_planner/planner_server', 'ROS 패키지'),
               ('ws/install/raspbot_bringup/share/raspbot_bringup/launch/nav.launch.py',
                '작업공간 빌드')],
    'cctv-pi': [('root/opt/ros/jazzy/share/ament_index/resource_index/packages/sensor_msgs',
                 'ROS 패키지')],
}


@pytest.mark.parametrize('role', sorted(hc.ROLES))
def test_a_role_does_not_need_what_another_device_runs(pi, role):
    remove(pi, *OTHERS[role])
    assert pi.as_role(role).bad(post=True) == (CSI if role == 'cctv-pi' else {})
    assert pi.bad() == {}
    pi.role = None                      # 한 대 구성이면 같은 Pi 가 통과하지 못한다
    assert pi.report(post=True)['verdict'] == hc.FAIL


@pytest.mark.parametrize('role,path,name', [(r, *own) for r, owns in OWN.items() for own in owns])
def test_a_role_needs_its_own_part(pi, role, path, name):
    remove(pi, path)
    assert pi.as_role(role).bad(post=True) == {name: hc.FAIL} | (CSI if role == 'cctv-pi' else {})
    assert pi.bad() == {}               # 설치 전 점검은 설치를 보지 않는다


@pytest.mark.parametrize('video0', [True, False])
@pytest.mark.parametrize('log', [
    BOOT, BOOT + LINE + 'ov5647 10-0036: Consider updating driver ov5647\n'
    + LINE + 'unicam fe801000.csi: Registered sensor subdevice\n',
    '', FileNotFoundError(2, 'journalctl')])
def test_the_csi_camera_of_the_cctv_pi_is_never_judged(pi, video0, log):
    """B 12-22: CSI ov5647 + rpicam-vid. /dev/video0 이 있든 없든 OK 도 FAIL 도 아니다."""
    pi.as_role('cctv-pi').log = log
    if not video0:
        (pi.root / 'dev/video0').unlink()
    result = pi.report(post=True)
    found = {c['name']: c for c in result['checks']}['카메라 (CSI, 직접 확인)']
    assert found['status'] == hc.UNKNOWN and result['verdict'] == hc.UNKNOWN
    assert 'rpicam-hello --list-cameras' in found['detail'] and 'rpicam-vid' in found['detail']
    assert f"/dev/video0 {'있음' if video0 else '없음'}" in found['detail']
    assert ('ov5647·unicam 2줄' in found['detail']) is (isinstance(log, str) and 'ov5647' in log)
    assert '카메라 /dev/video0' not in names(result)
    assert any('rpicam-hello' in text and '미확인' in text for text in result['manual'])
    assert '카메라 (CSI, 직접 확인)' not in names(pi.report())        # 설치 전에는 보지 않는다


def test_the_usb_camera_of_the_robot_is_still_judged(pi):
    (pi.root / 'dev/video0').unlink()
    for role in (None, 'robot-pi'):
        pi.role = role
        assert pi.bad(post=True) == {'카메라 /dev/video0': hc.FAIL}
        assert not [n for n in names(pi.report(post=True)) if 'CSI' in n]


def test_the_sub_pi_undervoltage_of_12_28_fails(pi):
    """B 진행기록 12-28: sub-pi 커널 로그에 현재 부팅 9건, 이전 두 부팅 11건·47건. ROS 미설치."""
    under = LINE + 'hwmon hwmon1: Undervoltage detected!\n'
    normal = LINE + 'hwmon hwmon1: Voltage normalised\n'
    pi.as_role('sub-pi').log = (BOOT + under * 47 + BOOT + under * 11 + normal
                                + BOOT + (under + normal) * 9)
    remove(pi, 'root/opt', 'ws')
    assert pi.bad() == {'저전압': hc.FAIL}      # 경보가 지금 0 이고 마지막 줄이 정상이어도
    found = {c['name']: c for c in pi.report()['checks']}['저전압']
    assert '커널 로그 67줄' in found['detail'] and 'Undervoltage detected!' in found['detail']
    assert 'DEC-012' in found['detail']
    assert pi.report()['verdict'] == hc.FAIL
    pi.alarm.unlink()                           # hwmon 파일이 없는 커널이어도 로그로 잡는다
    assert pi.bad() == {'저전압': hc.FAIL}
    pi.log = pi.log.replace('Undervoltage detected!', 'Under-voltage detected! (0x00050005)')
    assert pi.bad() == {'저전압': hc.FAIL}


@pytest.mark.parametrize('role', sorted(hc.ROLES))
def test_the_wrong_board_for_the_role_fails(pi, role):
    pi.as_role(role)
    other = 'Raspberry Pi 4 Model B' if '5' in hc.ROLES[role]['model'] else MODELS['robot-pi']
    write(pi.model, other + '\0')
    assert pi.bad() == {'Pi 기종': hc.FAIL}
    assert other in pi.report()['checks'][5]['detail']
    pi.model.unlink()
    assert pi.bad() == {'Pi 기종': hc.UNKNOWN}


def test_undervoltage_now_or_in_any_recorded_boot_fails(pi):
    pi.as_role('sub-pi')
    write(pi.alarm, '1\n')
    assert pi.bad() == {'저전압': hc.FAIL}
    write(pi.alarm, '0\n')
    pi.log = BOOT + LINE + 'hwmon hwmon1: Undervoltage detected!\n' + BOOT
    assert pi.bad() == {'저전압': hc.FAIL}
    pi.log = BOOT + LINE + 'hwmon hwmon1: Voltage normalised\n'
    assert pi.bad() == {}
    pi.role = None
    pi.log = BOOT + LINE + 'hwmon hwmon1: Undervoltage detected!\n'
    assert pi.bad() == {}               # 한 대 구성의 기존 판정은 그대로


@pytest.mark.parametrize('alarm,log,status', [
    ('0', '', hc.OK), (None, BOOT, hc.OK), (None, '', hc.UNKNOWN), ('?', '', hc.UNKNOWN),
    (None, FileNotFoundError(2, 'journalctl'), hc.UNKNOWN), ('1', '', hc.FAIL)])
def test_undervoltage_is_unknown_only_when_nothing_could_be_read(pi, alarm, log, status):
    pi.as_role('robot-pi').log = log
    if alarm is None:
        pi.alarm.unlink()
    else:
        write(pi.alarm, alarm + '\n')
    found = {c['name']: c for c in pi.report()['checks']}['저전압']
    assert found['status'] == status
    assert status != hc.UNKNOWN or 'vcgencmd get_throttled' in found['detail']


def test_clock(pi, monkeypatch):
    pi.as_role('sub-pi')
    (pi.root / hc.SYNCED).unlink()
    assert pi.bad() == {'시계': hc.UNKNOWN}
    assert pi.report()['verdict'] == hc.UNKNOWN
    write(pi.root / hc.SYNCED, '')
    monkeypatch.setattr(sys.modules[__name__], 'NOW', hc.CLOCK_FLOOR - 1)
    assert pi.bad() == {'시계': hc.FAIL}    # 동기 표시가 있어도 과거 시각은 틀린 것이다


@pytest.mark.parametrize('role,eth,wlan,status', [
    ('robot-pi', '1', '0', hc.OK), ('robot-pi', '0', '1', hc.UNKNOWN),
    ('sub-pi', '0', '1', hc.UNKNOWN), ('sub-pi', '?', '0', hc.UNKNOWN),
    ('cctv-pi', '0', '1', hc.OK), ('cctv-pi', '1', '0', hc.OK), ('cctv-pi', '0', '0', hc.UNKNOWN)])
def test_link(pi, role, eth, wlan, status):
    write(pi.root / 'sys/class/net/eth0/carrier', eth + '\n')
    write(pi.root / 'sys/class/net/wlan0/carrier', wlan + '\n')
    result = pi.as_role(role).report()
    assert {c['name']: c['status'] for c in result['checks']}[LINK[role]] == status
    assert 'docker0' not in json.dumps(result) and '"lo' not in json.dumps(result)
    assert result['info']['네트워크 장치'] == (
        f"eth0=유선·{'연결' if eth == '1' else '끊김'}, "
        f"wlan0=무선·{'연결' if wlan == '1' else '끊김'}")


def test_role_info_has_no_address_and_warns_about_a_local_only_shell(pi):
    text = pi.as_role('robot-pi').report()['info']['ROS 환경(이 터미널)']
    assert 'ROS_DOMAIN_ID=7' in text and 'ROS_STATIC_PEERS=설정됨' in text
    assert '192.0.2.1' not in json.dumps(pi.report(post=True))
    assert '통신할 수 없음' not in text
    pi.env = {'ROS_AUTOMATIC_DISCOVERY_RANGE': 'LOCALHOST'}
    assert '통신할 수 없음' in pi.report()['info']['ROS 환경(이 터미널)']


@pytest.mark.parametrize('role', sorted(hc.ROLES))
def test_a_role_runs_no_other_command_and_opens_no_device(pi, role, monkeypatch):
    opened = []
    real = Path.open

    def spy(self, *args, **kwargs):
        opened.append(str(self))
        return real(self, *args, **kwargs)
    monkeypatch.setattr(Path, 'open', spy)
    pi.as_role(role).report(post=True)
    assert pi.commands == [hc.JOURNAL]
    assert opened and not [p for p in opened if '/dev/' in p and '/sys/' not in p]


def test_role_argument(pi, monkeypatch, capsys):
    real = hc.report
    pi.as_role('sub-pi')
    monkeypatch.setattr(hc, 'report', lambda **kw: real(**{
        **kw, 'ws': pi.ws, 'sysroot': pi.root, 'run': pi.run, **pi.args, 'env': {}, 'now': NOW}))
    assert hc.main(['--role', 'sub-pi', '--post-install', '--json']) == 0
    out = json.loads(capsys.readouterr().out)
    assert (out['role'], out['mode'], out['verdict']) == ('sub-pi', 'post-install', hc.OK)
    assert hc.main(['--role', 'robot-pi']) == 1             # 이 보드는 Pi 4 다
    text = capsys.readouterr().out
    assert text.startswith('[FAIL] pre-install role=robot-pi') and '참고 역할: robot-pi' in text
    with pytest.raises(SystemExit) as error:
        hc.main(['--role', 'pi'])
    assert error.value.code == 2


# 저장소와 맞는지 ------------------------------------------------------------

def launch_nodes(name):
    text = (ROOT / 'src/raspbot_bringup/launch' / f'{name}.launch.py').read_text()
    nodes = set(re.findall(r"package='(\w+)',\s*executable='(\w+)'", text))
    nodes |= set(re.findall(r"nav2\('(\w+)', '(\w+)'", text))
    return {(p, e) for p, e in nodes if p != 'raspbot_bringup'}, text


def test_roles_split_what_the_one_pi_setup_needs():
    robot, sub = hc.ROLES['robot-pi'], hc.ROLES['sub-pi']
    assert set(robot['ros']) | set(sub['ros']) == set(hc.ROS_NEEDS)
    assert set(robot['ws']) | set(sub['ws']) == set(hc.WS_FILES)
    for spec, name in ((robot, 'real'), (sub, 'nav')):
        nodes, text = launch_nodes(name)
        assert nodes == {(p, hc.ROS_NEEDS[p]) for p in spec['ros'] if hc.ROS_NEEDS.get(p)}
        assert ('nav2_common' in text) and 'nav2_common' in spec['ros']
        assert any(f'{name}.launch.py' in f for f in spec['ws'])
    plugins = set(re.findall(
        r'plugin: "(\w+)::', (ROOT / 'src/raspbot_bringup/config/nav2.yaml').read_text()))
    assert plugins <= set(sub['ros']) and not plugins & set(robot['ros'])
    assert not [p for p in robot['ros'] if p.startswith('nav2_') and p != 'nav2_common']
    assert 'usb_cam' not in sub['ros'] and not sub['lib'] and not sub['devices']
    cctv = hc.ROLES['cctv-pi']
    assert not cctv['ws'] and not cctv['lib'] and not cctv['devices'] and cctv['csi_camera']
    assert not [r for r, spec in hc.ROLES.items() if spec.get('csi_camera') and r != 'cctv-pi']
    assert not [p for p in cctv['ros'] if p.startswith('nav2_')]


def test_ros_needs_cover_the_real_launch_files():
    bringup = ROOT / 'src/raspbot_bringup'
    text = ''.join((bringup / 'launch' / f'{n}.launch.py').read_text() for n in ('real', 'nav'))
    nodes = set(re.findall(r"package='(\w+)',\s*executable='(\w+)'", text))
    nodes |= set(re.findall(r"nav2\('(\w+)', '(\w+)'", text))
    ours = {(p, e) for p, e in nodes if p != 'raspbot_bringup'}
    assert ours == {(p, e) for p, e in hc.ROS_NEEDS.items() if e}
    plugins = set(re.findall(r'plugin: "(\w+)::', (bringup / 'config/nav2.yaml').read_text()))
    assert plugins and plugins <= set(hc.ROS_NEEDS)


def test_both_install_scripts_provide_what_is_required():
    one = (ROOT / 'tools/pi_setup.sh').read_text()
    two = (ROOT / 'tools/pi_setup/pi_setup.sh').read_text()
    assert dict(re.findall(r'\[([\w.]+)\]=([0-9a-f]{64})', two)) == hc.LIB_SHA
    commits = [re.search(r'LIB_COMMIT=([0-9a-f]{40})', s).group(1) for s in (one, two)]
    assert commits[0] == commits[1]
    for script in (one, two):
        assert '/' + hc.LIB_DIR in script
    assert 'colcon build --packages-select project_robot_interfaces raspbot_bringup' in two
    assert '(cd "$WS" && colcon build --packages-up-to raspbot_bringup robot_perception)' in one
    # --packages-up-to pulls the interface via the bringup package dependency.
    import xml.etree.ElementTree as ET
    manifest = ET.parse(ROOT / 'src/raspbot_bringup/package.xml')
    assert 'project_robot_interfaces' in [dep.text for dep in manifest.findall('depend')]
    # 나머지는 의존성으로 들어온다: ros-base, nav2 노드 패키지(nav2_common), image-transport-plugins
    indirect = {'rclpy', 'launch_ros', 'nav2_common', 'compressed_image_transport'}
    for package in set(hc.ROS_NEEDS) - indirect:
        assert 'ros-jazzy-' + package.replace('_', '-') in one
        assert (package.startswith('nav2_') and 'ros-jazzy-navigation2' in two
                or package == 'tf2_ros' or 'ros-jazzy-' + package.replace('_', '-') in two)
