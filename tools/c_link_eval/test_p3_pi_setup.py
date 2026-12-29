"""
P3-2: tools/c_deploy/pi_deps.sh(C 임무 apt 의존 준비)와 robot_mission package.xml 시험.

설치·네트워크·장비 접근은 없다. --install 경로는 /etc/os-release 와 /opt/ros 를 임시 파일로
바꾼 사본을, PATH 에 가짜 sudo·uname 만 두고 돌린다.
"""

import ast
from pathlib import Path
import re
import shutil
import subprocess
import sys
import xml.etree.ElementTree as ET

import pytest

ROOT = Path(__file__).resolve().parents[2]
SCRIPT = ROOT / 'tools/c_deploy/pi_deps.sh'
MISSION = ROOT / 'src/robot_mission'
BUILT = ('project_robot_interfaces', 'robot_perception', 'robot_mission')
BASH = shutil.which('bash')
NOBLE = 'ID=ubuntu\nVERSION_ID="24.04"\nPRETTY_NAME="Ubuntu 24.04"\n'
APT = 'apt-get -o DPkg::Lock::Timeout=600'
PREFIX = f'+ sudo {APT} install -y --no-upgrade --no-remove '


def stub(folder, name, body):
    path = folder / name
    path.write_text(f'#!{BASH}\n{body}\n')
    path.chmod(0o755)


def run(tmp_path, *args, script=SCRIPT, machine='aarch64', sudo_status=0):
    fake, log = tmp_path / 'bin', tmp_path / 'sudo.log'
    fake.mkdir(exist_ok=True)
    stub(fake, 'sudo', f'echo "$*" >> "{log}"; exit {sudo_status}')
    stub(fake, 'uname', f'echo {machine}')
    sed = fake / 'sed'
    if not sed.exists():
        sed.symlink_to(shutil.which('sed'))
    done = subprocess.run([BASH, str(script), *args], capture_output=True, text=True, timeout=20,
                          cwd=tmp_path, stdin=subprocess.DEVNULL, env={'PATH': str(fake)})
    return done, log.read_text().splitlines() if log.exists() else []


def listed(tmp_path, *args):
    done, calls = run(tmp_path, *args)
    assert done.returncode == 0, done.stderr
    assert not calls, 'dry-run 이 sudo 를 부름'
    lines = [line for line in done.stdout.splitlines() if line.startswith(PREFIX)]
    assert len(lines) == 1
    return lines[0][len(PREFIX):].split()


def prepared(tmp_path, release=NOBLE, ros=True):
    """(--install 을 시험할 사본). 시스템 경로만 임시 파일로 바꾼다."""
    os_release, setup = tmp_path / 'os-release', tmp_path / 'setup.bash'
    os_release.write_text(release)
    if ros:
        setup.write_text('')
    text = SCRIPT.read_text()
    assert text.count('. /etc/os-release') == 1
    assert text.count('-f /opt/ros/jazzy/setup.bash') == 1
    copy = tmp_path / 'pi_deps.sh'
    copy.write_text(text.replace('. /etc/os-release', f'. "{os_release}"')
                    .replace('-f /opt/ros/jazzy/setup.bash', f'-f "{setup}"'))
    return copy


def test_syntax():
    subprocess.run([BASH, '-n', str(SCRIPT)], check=True, timeout=20)


@pytest.mark.parametrize('args', [(), ('--device-only',)])
def test_default_is_a_dry_run(tmp_path, args):
    packages = listed(tmp_path, *args)
    assert len(packages) == len(set(packages))


def test_device_profile_is_a_smaller_subset(tmp_path):
    full, device = listed(tmp_path), listed(tmp_path, '--device-only')
    assert set(device) < set(full)
    for package in ('ros-dev-tools', 'build-essential', 'python3-opencv',
                    'ros-jazzy-nav2-msgs', 'ros-jazzy-rosidl-default-generators'):
        assert package in full and package not in device
    for package in ('python3-psutil', 'ros-jazzy-rclpy', 'ros-jazzy-rosidl-runtime-py',
                    'ros-jazzy-ament-index-python'):
        assert package in device


@pytest.mark.parametrize('args,status', [(('--help',), 0), (('-h',), 0),
                                         (('--dry-run',), 2), (('--install', 'x'), 2)])
def test_help_and_unknown_options_change_nothing(tmp_path, args, status):
    done, calls = run(tmp_path, *args)
    assert done.returncode == status and not calls
    if status == 0:
        for word in ('--install', '--device-only'):
            assert word in done.stdout
        assert 'set -euo' not in done.stdout


@pytest.mark.parametrize('args', [('--install',), ('--install', '--device-only')])
def test_install_runs_exactly_the_listed_apt_commands(tmp_path, args):
    wanted = listed(tmp_path, *args[1:])
    done, calls = run(tmp_path, *args, script=prepared(tmp_path))
    assert done.returncode == 0, done.stderr
    assert calls == [f'{APT} update',
                     f'{APT} install -y --no-upgrade --no-remove ' + ' '.join(wanted)]


@pytest.mark.parametrize('case', [
    {'release': NOBLE.replace('24.04', '22.04')},
    {'release': 'ID=debian\nVERSION_ID="24.04"\n'},
    {'machine': 'x86_64'},
    {'ros': False},
])
def test_install_refuses_other_hosts_before_sudo(tmp_path, case):
    options = dict(case)
    machine = options.pop('machine', 'aarch64')
    done, calls = run(tmp_path, '--install', script=prepared(tmp_path, **options), machine=machine)
    assert done.returncode == 1 and not calls
    assert '중단' in done.stderr


def test_install_as_root_is_refused(tmp_path):
    copy = prepared(tmp_path)
    text = copy.read_text()
    assert text.count('((EUID != 0))') == 1        # EUID 는 읽기 전용이라 조건을 바꿔 root 를 흉내 냄
    copy.write_text(text.replace('((EUID != 0))', '((0 != 0))'))
    done, calls = run(tmp_path, '--install', script=copy)
    assert done.returncode == 1 and not calls
    assert 'sudo 없이' in done.stderr


def test_a_failed_apt_update_stops_the_install(tmp_path):
    done, calls = run(tmp_path, '--install', script=prepared(tmp_path), sudo_status=100)
    assert done.returncode != 0 and len(calls) == 1
    assert '준비 끝' not in done.stdout


def apt_name(dependency):
    if dependency.startswith('python3-'):
        return dependency
    return 'ros-jazzy-' + dependency.replace('_', '-')


def test_every_dependency_of_the_built_packages_is_listed(tmp_path):
    packages = set(listed(tmp_path))
    for name in BUILT:
        for dep in ET.parse(ROOT / 'src' / name / 'package.xml').getroot():
            if dep.tag in ('depend', 'exec_depend', 'buildtool_depend', 'build_depend'):
                if dep.text not in BUILT:
                    assert apt_name(dep.text) in packages, f'{name}: {dep.text}'


def test_device_profile_covers_every_watched_message_type(tmp_path):
    packages = set(listed(tmp_path, '--device-only'))
    tree = ast.parse((MISSION / 'robot_mission/device_identity.py').read_text())
    signals = next(ast.literal_eval(node.value) for node in tree.body
                   if isinstance(node, ast.Assign)
                   and getattr(node.targets[0], 'id', '') == 'SIGNALS')
    for kind in signals.values():
        assert apt_name(kind.split('/')[0]) in packages, kind


def test_nothing_is_built_or_started():
    code = [line.strip() for line in SCRIPT.read_text().splitlines()]
    code = [line for line in code if line and not line.startswith(('#', 'echo'))]
    assert not [line for line in code
                if re.search(r'\b(colcon|ros2|systemctl|git|pip|curl)\b', line)]


def imports():
    found = set()
    files = [*MISSION.glob('robot_mission/*.py'), *MISSION.glob('launch/*.py')]
    for path in files:
        for node in ast.walk(ast.parse(path.read_text())):
            if isinstance(node, ast.Import):
                found |= {alias.name.split('.')[0] for alias in node.names}
            elif isinstance(node, ast.ImportFrom) and not node.level:
                found.add(node.module.split('.')[0])
    return found - set(sys.stdlib_module_names) - {'robot_mission'}


def test_package_xml_declares_what_is_imported():
    declared = {dep.text for dep in ET.parse(MISSION / 'package.xml').getroot()
                if dep.tag in ('depend', 'exec_depend')}
    keys = {'cv2': 'python3-opencv', 'numpy': 'python3-numpy',
            'psutil': 'python3-psutil', 'yaml': 'python3-yaml'}
    # D 패키지는 telemetry_console·pi_monitor 를 쓸 때만 필요해 일부러 뺐다 (package.xml 주석)
    needed = {keys.get(name, name) for name in imports() - {'robot_console'}}
    assert not needed - declared
    assert 'robot_console' not in declared
