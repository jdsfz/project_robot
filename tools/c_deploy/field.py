"""Offline field readiness checks. Prints a command for review, never runs ROS."""
import argparse
import hashlib
import json
import os
from pathlib import Path
import shlex
import sys

SOURCE = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(SOURCE / 'tools/c_link_eval'))
import real_preflight
from robot_mission.device_identity import Device, load_inventory, matches
from robot_mission.real_guard import problems


def external(path, *, database=False):
    if (not path.is_absolute() or path.resolve() != path or path.is_relative_to(SOURCE)
            or (SOURCE.name == 'source' and path.is_relative_to(SOURCE.parent.parent))):
        raise ValueError(f'Use a canonical absolute path outside the release: {path}')
    if database:
        if not path.parent.is_dir() or not os.access(path.parent, os.W_OK):
            raise ValueError('DB directory must already exist and be writable')
        if not path.exists():
            return
    if not path.is_file() or not os.access(path, os.R_OK) or (database and not os.access(path, os.W_OK)):
        raise ValueError(f'Check file and permissions: {path}')


def fingerprint(share):
    names = sorted((share / 'msg').glob('*.msg'))
    if not names:
        raise ValueError(f'No .msg definitions in {share}')
    digest = hashlib.sha256()
    for path in names:
        digest.update(f'{path.name} {hashlib.sha256(path.read_bytes()).hexdigest()}\n'.encode())
    return digest.hexdigest()


def plan(args):
    external(args.yaml)
    external(args.db, database=True)
    external(args.devices)
    if len({args.yaml, args.db, args.devices}) != 3:
        raise ValueError('Use distinct config and DB files')
    inventory = load_inventory(args.devices)
    if args.device not in inventory or not inventory[args.device]['robot_id']:
        raise ValueError('Select a registered robot, not a CCTV')
    if not inventory[args.device].get('board_id'):
        raise ValueError('Register this board in the external inventory first')
    device = Device(inventory, args.device)
    entry = inventory[args.device]
    if device.board_id != entry['board_id'] or not matches(device.model, entry['model_prefix']):
        raise ValueError('Board identity or model does not match inventory')
    share = args.interface_share.resolve()
    own = SOURCE.parent if SOURCE.name == 'source' else SOURCE
    if share.is_relative_to(own):
        raise ValueError('Select the separate A installation, not the C release')
    if SOURCE.name == 'source':
        from ament_index_python.packages import get_package_prefix
        for package in ('robot_mission', 'project_robot_interfaces', 'robot_perception'):
            if Path(get_package_prefix(package)).resolve() != own / 'install' / package:
                raise ValueError(f'Wrong overlay for {package}')
    expected = fingerprint(SOURCE / 'src/project_robot_interfaces')
    if fingerprint(args.interface_share) != expected:
        raise ValueError('A/C message definitions differ')
    domain = os.environ.get('ROS_DOMAIN_ID', '')
    if not domain.isascii() or not domain.isdigit() or len(domain) > 3 or int(domain) > 101:
        raise ValueError('Set an explicit ROS_DOMAIN_ID (0..101)')
    if (not real_preflight.onboard_control.ros_local_only(os.environ)
            or os.environ.get('ROS_LOCALHOST_ONLY') or os.environ.get('FASTDDS_BUILTIN_TRANSPORTS')):
        raise ValueError('Use LOCALHOST discovery without DDS overrides for local control')
    params, _ = real_preflight.load_parameters(args.yaml)
    if params.get('env') != 'real' or problems('real', params, os.environ):
        raise ValueError('Require real YAML and no simulation inputs or environment')
    if params.get('d_tcp_enable') and (
            not real_preflight.onboard_control.loopback(params.get('d_tcp_host', '127.0.0.1'))
            or not params.get('d_tcp_port', 8765)):
        raise ValueError('Use a loopback address and a fixed port for local control')
    if 'db_path' in params and params['db_path'] != str(args.db):
        raise ValueError('Conflicting DB path')
    report = real_preflight.report(args.yaml, verified_points=args.verified_points)
    print(json.dumps(report, ensure_ascii=False, indent=2))
    if report['verdict'] != 'OFFLINE_OK':
        raise ValueError('Real preflight failed')
    return ['ros2', 'launch', 'robot_mission', 'mission.launch.py', 'env:=real',
            f'params_file:={args.yaml}', f'db_path:={args.db}', 'demo_approve_once:=false',
            'use_fake_b:=false', 'use_sim_time:=false']


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for key in ('yaml', 'db', 'devices', 'interface-share'):
        parser.add_argument('--' + key, type=Path, required=True)
    parser.add_argument('--device', required=True)
    parser.add_argument('--verified-points', type=Path)
    try:
        print('Review only, no motion authorized:', shlex.join(plan(parser.parse_args())))
    except (ValueError, OSError) as error:
        sys.exit(f'Field check failed: {error}')


if __name__ == '__main__':
    main()
