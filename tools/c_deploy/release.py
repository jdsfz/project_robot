"""Install/inspect a versioned C ROS overlay. No root, ROS graph or robot startup."""
import argparse
import fcntl
import hashlib
import json
import os
from pathlib import Path
import platform
import re
import subprocess
import sys
import tempfile

SOURCE = Path(__file__).resolve().parents[2]
DEFAULT = Path.home() / '.local/share/robot-c'
REQUIRED = {'tools/c_deploy/check_install.py', 'tools/c_link_eval/real_preflight.py',
            'tools/c_deploy/device.py', 'tools/c_deploy/pi_deps.sh', 'tools/c_deploy/field.py',
            'src/robot_mission/robot_mission/real_guard.py',
            'src/robot_mission/launch/device_agent.launch.py',
            'src/robot_mission/config/mission.real.yaml',
            'src/robot_mission/robot_mission/mission_node.py',
            'src/project_robot_interfaces/msg/RobotStatus.msg'}


def verify(source):
    manifest = source / 'manifest.json'
    if manifest.is_symlink():
        raise ValueError('Unexpected manifest symlink')
    hashes = json.loads(manifest.read_bytes())
    if not isinstance(hashes, dict) or not REQUIRED <= hashes.keys():
        raise ValueError('Incomplete release')
    for name, expected in hashes.items():
        path = source / name
        if (Path(name).is_absolute() or '..' in Path(name).parts
                or path.resolve() != path or not path.is_file()
                or hashlib.sha256(path.read_bytes()).hexdigest() != expected):
            raise ValueError(f'Missing or modified file: {name}')
    return hashlib.sha256(manifest.read_bytes()).hexdigest()


def environment():
    # No inherited developer workspace, venv, user site packages or API keys.
    return dict(HOME=str(Path.home()), PATH='/usr/bin:/bin', LANG='C.UTF-8',
                PYTHONNOUSERSITE='1',
                ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST')


def ros(release, command):
    subprocess.run(['/bin/bash', '-ec', 'source /opt/ros/jazzy/setup.bash\n' + command],
                   cwd=release, env=environment(), check=True)


def check(release):
    source = release / 'source'
    digest = verify(source)
    if not release.name.startswith(digest[:16] + '-'):
        raise ValueError('Release ID and manifest disagree')
    ros(release, 'source install/local_setup.bash\n'
        'exec /usr/bin/python3 -sB source/tools/c_deploy/check_install.py')


def select(root, name):
    if not re.fullmatch(r'[0-9a-f]{16}-[a-z0-9_]+', name):
        raise ValueError('Invalid release ID')
    release = root / 'releases' / name
    if release.resolve() != release or not release.is_dir():
        raise ValueError('Unknown release')
    return release


def current(root):
    link = root / 'current'
    if not link.is_symlink():
        raise ValueError('No current release')
    release = select(root, link.resolve().name)
    if link.resolve() != release:
        raise ValueError('Foreign current release')
    return release


def activate(root, release):
    check(release)
    link = root / 'current'
    if link.is_symlink():
        print('Previous release:', current(root).name, flush=True)
    elif link.exists():
        raise ValueError('Refusing to overwrite a non-link current')
    with tempfile.TemporaryDirectory(dir=root) as scratch:
        pointer = Path(scratch) / 'current'
        pointer.symlink_to(release)
        os.replace(pointer, link)
    print('Current release:', release.name, flush=True)


def install(root):
    digest = verify(SOURCE)
    folder = root / 'releases'
    folder.mkdir(exist_ok=True)
    if folder.is_symlink():
        raise ValueError('Unexpected releases symlink')
    # Build in the final directory: colcon-generated files can contain absolute paths.
    release = Path(tempfile.mkdtemp(prefix=digest[:16] + '-', dir=folder))
    print('Building:', release, flush=True)
    source = release / 'source'
    for name in ['manifest.json', *json.loads((SOURCE / 'manifest.json').read_bytes())]:
        target = source / name
        target.parent.mkdir(parents=True, exist_ok=True)
        target.write_bytes((SOURCE / name).read_bytes())
    if verify(source) != digest:
        raise ValueError('Source changed while copying')
    ros(release, 'colcon build --base-paths source/src --executor sequential '
        '--packages-up-to robot_mission --cmake-args -DBUILD_TESTING=OFF')
    activate(root, release)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--root', type=Path)
    parser.add_argument('--host-test', action='store_true', help='isolated PC build, requires --root')
    actions = parser.add_subparsers(dest='action', required=True)
    for action in ('verify', 'install', 'check'):
        actions.add_parser(action)
    actions.add_parser('rollback').add_argument('release_id')
    args = parser.parse_args(argv)
    if args.action == 'verify':
        print('Source SHA256:', verify(SOURCE))
        return
    root = (args.root or DEFAULT).expanduser().resolve()
    if args.host_test:
        if not args.root or root == DEFAULT.resolve():
            parser.error('Use --root with a separate host test directory')
        root = root / 'host-test'
    else:
        os_info = platform.freedesktop_os_release()
        if (platform.machine() != 'aarch64' or os_info.get('ID') != 'ubuntu'
                or os_info.get('VERSION_CODENAME') != 'noble'):
            parser.error('Target requires Ubuntu noble ARM64. Use --host-test --root DIR on a PC.')
    if os.geteuid() == 0 or re.search(r'[^a-zA-Z0-9_./-]', str(root)):
        parser.error('Use a non-root account and a simple path for colcon')
    os.umask(0o077)
    root.mkdir(parents=True, exist_ok=True)
    if root.resolve() != root:
        parser.error('Refusing a redirected deployment directory')
    with (root / '.lock').open('a') as lock:
        fcntl.flock(lock, fcntl.LOCK_EX)
        if args.action == 'install':
            install(root)
        elif args.action == 'rollback':
            activate(root, select(root, args.release_id))
        else:
            check(current(root))


if __name__ == '__main__':
    try:
        main()
    except (ValueError, OSError, subprocess.CalledProcessError) as error:
        sys.exit(f'Release failed: {error}')
