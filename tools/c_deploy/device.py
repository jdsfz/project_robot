#!/usr/bin/env python3
"""C 장비 응답기 최소 설치. C 패키지 전체를 colcon으로 빌드하지 않는다. sudo, apt, 부팅 서비스 등록 없음.

저장소나 묶음에서   python3 tools/c_deploy/device.py install --prefix 새폴더 --device-id sub-pi ...
설치한 폴더에서     ./device check [--ros] | ./device run

install과 check는 ROS 없이 된다(python3-psutil 필요). 기존 통신이 ROS 토픽이라 run과 check --ros에는
ROS 2 Jazzy가 필요하다. 응답기는 조회를 받을 때만 상태를 보고하며 제어 토픽은 발행하지 않는다.
도메인 범위, 허용하는 탐색 범위, 환경 정리 방식은 C 임의, 다른 파트 미합의.
"""
import argparse
import hashlib
import importlib
import json
import os
import re
import shutil
import sys
import tempfile
from pathlib import Path

ROS_SETUP = '/opt/ros/jazzy/setup.bash'
MODULES = ('__init__.py', 'device_identity.py', 'device_registry.py', 'device_monitor.py')
MODULE_DIR = 'lib/robot_mission'
INVENTORY = 'share/robot_mission/config/devices.json'
MARKER = 'share/ament_index/resource_index/packages/robot_mission'
SETTINGS = 'install.json'
SETTING_KEYS = {'device_id', 'domain_id', 'discovery', 'peers', 'rmw', 'files'}
DISCOVERY = ('SUBNET', 'LOCALHOST')
KEEP = ('HOME', 'USER', 'LOGNAME', 'LANG', 'LC_ALL', 'TERM')


def sha256(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def identity(folder):
    """Load device_identity from exactly this folder."""
    sys.path.insert(0, str(folder))
    try:
        module = importlib.import_module('robot_mission.device_identity')
    except ModuleNotFoundError as exc:
        if exc.name == 'psutil':
            raise ValueError('python3-psutil이 없습니다. 관리자가 설치한 뒤 다시 실행하세요') from exc
        raise
    finally:
        sys.path.remove(str(folder))
    return module


def network(settings):
    """Refuse missing or malformed values. Nothing here has a default."""
    domain, peers, rmw = settings['domain_id'], settings['peers'], settings['rmw']
    if type(domain) is not int or not 0 <= domain <= 101:
        raise ValueError('domain_id는 0~101 정수여야 합니다')
    if settings['discovery'] not in DISCOVERY:
        raise ValueError(f'discovery는 {", ".join(DISCOVERY)} 중 하나여야 합니다')
    if not isinstance(peers, str) or (peers and not all(
            re.fullmatch(r'[A-Za-z0-9][A-Za-z0-9.:-]*', p) for p in peers.split(';'))):
        raise ValueError("peers는 'IP;IP' 형식이어야 합니다")
    if peers and settings['discovery'] == 'LOCALHOST':
        raise ValueError('LOCALHOST에서는 peers를 지정할 수 없습니다. SUBNET을 쓰거나 peers를 비우세요')
    if not isinstance(rmw, str) or not re.fullmatch(r'(rmw_[a-z0-9_]+)?', rmw):
        raise ValueError('rmw 이름이 올바르지 않습니다')
    env = {'ROS_DOMAIN_ID': str(domain), 'ROS_AUTOMATIC_DISCOVERY_RANGE': settings['discovery']}
    if peers:
        env['ROS_STATIC_PEERS'] = peers
    if rmw:
        env['RMW_IMPLEMENTATION'] = rmw
    return env


def install(source, target, settings, devices=None):
    """Build next to the target and rename, so a failed install leaves no usable folder."""
    target = Path(os.path.abspath(target))
    if ':' in str(target) or not str(target).isprintable():
        raise ValueError('설치 경로에 : 나 제어 문자를 쓸 수 없습니다')
    if target.exists() or target.is_symlink():
        raise ValueError(f'이미 있는 경로입니다. 새 폴더를 지정하세요: {target}')
    if target.resolve().is_relative_to(source.resolve()):
        raise ValueError('배포 묶음이나 저장소 밖의 폴더를 지정하세요. 장비 설정은 묶음에 두지 않습니다')
    network(settings)
    package = source / 'src/robot_mission'
    devices = devices or package / 'config/devices.json'
    inventory = identity(package).load_inventory(devices)
    if settings['device_id'] not in inventory:
        raise ValueError(f'등록되지 않은 장비입니다. 가능한 ID: {", ".join(inventory)}')
    target.parent.mkdir(parents=True, exist_ok=True)
    work = Path(tempfile.mkdtemp(prefix='.device-', dir=target.parent))
    try:
        copies = {f'{MODULE_DIR}/{name}': package / 'robot_mission' / name for name in MODULES}
        copies[INVENTORY] = devices
        copies['device'] = Path(__file__).resolve()
        for name, origin in copies.items():
            (work / name).parent.mkdir(parents=True, exist_ok=True)
            shutil.copyfile(origin, work / name)
        (work / MARKER).parent.mkdir(parents=True)
        (work / MARKER).touch()
        (work / 'device').chmod(0o755)
        files = {name: sha256(work / name) for name in (*copies, MARKER)}
        (work / SETTINGS).write_text(
            json.dumps(dict(settings, files=files), indent=2, sort_keys=True) + '\n')
        os.rename(work, target)
    except BaseException:
        shutil.rmtree(work, ignore_errors=True)
        raise
    return target


def load(prefix):
    """Return settings, network env and the device inventory of an intact installation."""
    settings = json.loads((prefix / SETTINGS).read_text())
    if not isinstance(settings, dict) or set(settings) != SETTING_KEYS:
        raise ValueError(f'{SETTINGS} 항목이 올바르지 않습니다')
    expected = {f'{MODULE_DIR}/{name}' for name in MODULES} | {INVENTORY, MARKER, 'device'}
    if not isinstance(settings['files'], dict) or set(settings['files']) != expected:
        raise ValueError(f'{SETTINGS} 파일 목록이 올바르지 않습니다')
    changed = [name for name, value in sorted(settings['files'].items())
               if not (prefix / name).is_file() or sha256(prefix / name) != value]
    if changed:
        raise ValueError(f'설치 후 바뀌거나 없어진 파일: {", ".join(changed)}')
    env = network(settings)
    module = identity(prefix / 'lib')
    inventory = module.load_inventory(prefix / INVENTORY)
    if settings['device_id'] not in inventory:
        raise ValueError(f'등록되지 않은 장비 {settings["device_id"]!r}')
    return settings, env, module, inventory


def inspect(prefix, root=Path('/')):
    """Local facts plus problems. A pinned board that differs is refused outright."""
    settings, env, module, inventory = load(prefix)
    device = module.Device(inventory, settings['device_id'], root)
    item = inventory[device.name]
    pin = item.get('board_id')
    if pin and pin != device.board_id:
        raise ValueError(f'{device.name}에 등록한 보드가 아닙니다 (현재 {device.board_id or "ID 없음"})')
    problems = []
    if not device.model:
        problems.append('기기 모델을 읽을 수 없습니다. Raspberry Pi가 아닐 수 있습니다')
    elif not module.matches(device.model, item['model_prefix']):
        problems.append(f'기기 모델 {device.model!r}이 등록값 {item["model_prefix"]!r}과 다릅니다')
    notes = [] if pin else ['보드 미등록: 같은 모델끼리 바뀌어도 감지할 수 없습니다']
    return {'device_id': device.name, 'role': item['role'], 'robot_id': item['robot_id'],
            'camera_id': item['camera_id'], 'model': device.model, 'board_id': device.board_id,
            'board_registered': bool(pin), 'watch': item.get('watch', []), 'environment': env,
            'devices_sha256': settings['files'][INVENTORY], 'notes': notes, 'problems': problems}


def ros_command(prefix, action):
    """Bash replaces itself with Python, so signals and the exit code are direct."""
    script = ('source "$1" && export AMENT_PREFIX_PATH="$2:$AMENT_PREFIX_PATH" '
              'PYTHONPATH="$2/lib:$PYTHONPATH" && exec /usr/bin/python3 "$2/device" "$3"')
    return ['/bin/bash', '--noprofile', '--norc', '-c', script, 'device', ROS_SETUP,
            str(prefix), action]


def enter_ros(prefix, env, action):
    """Drop inherited ROS, DDS and workspace settings. Only the installed values apply."""
    if not Path(ROS_SETUP).is_file():
        raise ValueError(f'ROS 2 Jazzy가 없습니다 ({ROS_SETUP})')
    clean = {k: os.environ[k] for k in KEEP if k in os.environ}
    clean.update(env, PATH='/usr/bin:/bin', PYTHONDONTWRITEBYTECODE='1', PYTHONUNBUFFERED='1')
    command = ros_command(prefix, action)
    sys.stdout.flush()
    os.execve(command[0], command, clean)


def inside_ros(prefix, action):
    """Repeat the board check, then resolve the types the agent needs on its first poll."""
    report = inspect(prefix)
    name = report['device_id']
    signals = identity(prefix / 'lib').SIGNALS
    import robot_mission.device_monitor as monitor
    if not Path(monitor.__file__).is_relative_to(prefix):
        raise ValueError(f'다른 robot_mission을 불러왔습니다: {monitor.__file__}')
    for topic in report['watch']:
        monitor.get_message(signals[topic])
    if action == '_check':
        print(f'ROS 모듈과 메시지 형식 {len(report["watch"])}개 확인')
        return int(bool(report['problems']))
    # Quoted for the ROS parameter parser: an ID such as 0123 must stay a string.
    return monitor.agent_main(['--ros-args', '-p', f'device_id:="{name}"',
                               '-p', f'devices_file:="{prefix / INVENTORY}"'])


def arguments():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    commands = parser.add_subparsers(dest='action', required=True)
    if (Path(__file__).resolve().parent / SETTINGS).is_file():
        check = commands.add_parser('check', help='설치 파일, 환경, 장비 ID, 보드 점검')
        check.add_argument('--ros', action='store_true', help='ROS 모듈과 메시지 형식도 점검')
        commands.add_parser('run', help='응답기 실행. Ctrl+C로 종료')
        commands.add_parser('_check')
        commands.add_parser('_run')
        return parser.parse_args()
    new = commands.add_parser('install', help='새 폴더에 설치')
    new.add_argument('--prefix', type=Path, required=True)
    new.add_argument('--device-id', required=True)
    new.add_argument('--domain-id', type=int, required=True)
    new.add_argument('--discovery', choices=DISCOVERY, required=True)
    new.add_argument('--peers', default='', help="ROS_STATIC_PEERS, 'IP;IP'. SUBNET에서만")
    new.add_argument('--rmw', default='', help='RMW_IMPLEMENTATION')
    new.add_argument('--devices-file', type=Path, help='기본값은 묶음의 config/devices.json')
    return parser.parse_args()


def main():
    args = arguments()
    here = Path(__file__).resolve().parent
    try:
        if args.action in ('_check', '_run'):
            return inside_ros(here, args.action)
        if os.geteuid() == 0:
            raise ValueError('root가 아닌 일반 계정으로 실행하세요')
        if args.action == 'install':
            settings = {k: getattr(args, k) for k in ('device_id', 'domain_id', 'discovery',
                                                      'peers', 'rmw')}
            target = install(here.parents[1], args.prefix, settings, args.devices_file)
            print(f'설치 완료: {target}\n다음: {target}/device check')
            return 0
        report = inspect(here)
        if args.action == 'run':
            # The monitor shows a wrong or unknown model, so it is a warning here.
            for line in report['notes'] + report['problems']:
                print(f'주의: {line}', file=sys.stderr)
            enter_ros(here, report['environment'], '_run')
        print(json.dumps(report, ensure_ascii=False, indent=2))
        if args.ros:
            enter_ros(here, report['environment'], '_check')
        return int(bool(report['problems']))
    except (OSError, ValueError, KeyError, ImportError, AttributeError) as exc:
        print(f'중단: {exc}', file=sys.stderr)
        return 2


if __name__ == '__main__':
    sys.dont_write_bytecode = True
    sys.exit(main())
