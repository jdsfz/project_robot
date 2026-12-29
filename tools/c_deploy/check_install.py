"""Read-only smoke check, called inside the selected ROS overlay. Never spin a node."""
import hashlib
from importlib import import_module, metadata
import json
import os
from pathlib import Path
import sys
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_prefix

SOURCE = Path(__file__).resolve().parents[2]
INSTALL = SOURCE.parent / 'install'


def require(valid, detail):
    if not valid:
        raise ValueError(detail)


def main():
    versions = {}
    fingerprint = hashlib.sha256()
    paths = json.loads((SOURCE / 'manifest.json').read_bytes())
    for package in ('project_robot_interfaces', 'robot_perception', 'robot_mission'):
        prefix = INSTALL / package
        require(Path(get_package_prefix(package)).resolve() == prefix, f'Wrong overlay for {package}')
        module = import_module(package)
        location = Path(module.__file__).resolve().parent
        require(location.is_relative_to(prefix), f'Wrong Python package: {location}')
        share = prefix / 'share' / package
        versions[package] = ET.parse(share / 'package.xml').findtext('version')
        for name, expected in sorted(paths.items()):
            if not name.startswith(f'src/{package}/'):
                continue
            rel = Path(name).relative_to(Path('src') / package)
            if rel.parts[0] == package:
                file = location / rel.name
            elif rel.parts[0] in ('msg', 'config', 'launch', 'package.xml'):
                file = share / rel
            else:
                continue
            require(file.resolve().is_relative_to(prefix), f'Outside prefix: {file}')
            require(hashlib.sha256(file.read_bytes()).hexdigest() == expected, f'Mismatch: {file}')
            if rel.suffix == '.msg':
                fingerprint.update(f'{rel.name} {expected}\n'.encode())
                msg = getattr(import_module('project_robot_interfaces.msg'), rel.stem)
                from rclpy.type_support import check_for_type_support
                check_for_type_support(msg)
    scripts = {ep.name: ep for ep in metadata.distribution('robot_mission').entry_points
               if ep.group == 'console_scripts'}
    require({'mission_node', 'device_agent', 'device_monitor'} <= scripts.keys(), 'Missing C scripts')
    for name, ep in scripts.items():
        require(os.access(INSTALL / 'robot_mission/lib/robot_mission' / name, os.X_OK)
                and callable(ep.load()), f'Bad C entry point: {name}')
    from robot_mission.device_identity import load_inventory
    load_inventory(INSTALL / 'robot_mission/share/robot_mission/config/devices.json')
    print(json.dumps(dict(versions=versions, interface_sha256=fingerprint.hexdigest(),
                          scripts=sorted(scripts), mission_node=sys.modules['robot_mission.mission_node'].__file__,
                          status='INSTALL_OK', field_config='NOT_CHECKED'), indent=2))


if __name__ == '__main__':
    main()
