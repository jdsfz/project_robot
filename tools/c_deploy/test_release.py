"""No ROS graph or system writes. Integration checks run on the extracted archive."""
import hashlib
import json
from pathlib import Path
import sys

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parent))
import release  # noqa: E402


def fixture_tree(root):
    source = root / 'source'
    files = {}
    for name in release.REQUIRED:
        file = source / name
        file.parent.mkdir(parents=True, exist_ok=True)
        file.write_text(name)
        files[name] = hashlib.sha256(file.read_bytes()).hexdigest()
    (source / 'manifest.json').write_text(json.dumps(files))
    return source


@pytest.mark.parametrize('failure', ['missing', 'changed', 'symlink', 'traversal'])
def test_verify_input(tmp_path, failure):
    source = fixture_tree(tmp_path)
    assert len(release.verify(source)) == 64
    file = source / 'tools/c_deploy/check_install.py'
    if failure == 'missing':
        file.unlink()
    elif failure == 'changed':
        file.write_text('modified')
    elif failure == 'symlink':
        file.rename(tmp_path / 'other')
        file.symlink_to(tmp_path / 'other')
    else:
        manifest = source / 'manifest.json'
        files = json.loads(manifest.read_bytes())
        files['../other'] = 'x'
        manifest.write_text(json.dumps(files))
    with pytest.raises(ValueError):
        release.verify(source)


def test_install_failure_and_rollback(tmp_path, monkeypatch):
    root = tmp_path / 'store'
    root.mkdir()
    monkeypatch.setattr(release, 'SOURCE', fixture_tree(tmp_path))
    monkeypatch.setattr(release, 'ros', lambda *args: None)
    release.install(root)
    old = release.current(root)
    release.install(root)
    new = release.current(root)
    assert old != new
    release.activate(root, release.select(root, old.name))
    assert release.current(root) == old
    (new / 'source/tools/c_deploy/check_install.py').write_text('changed')
    with pytest.raises(ValueError):
        release.activate(root, new)
    assert release.current(root) == old
    with pytest.raises(ValueError):
        release.select(root, '../other')


def test_host_requires_explicit_root():
    with pytest.raises(SystemExit):
        release.main(['--host-test', 'install'])


def test_environment(monkeypatch):
    monkeypatch.setenv('PYTHONPATH', '/old/install')
    monkeypatch.setenv('P2_GAZEBO', '1')
    assert not {'PYTHONPATH', 'P2_GAZEBO'} & release.environment().keys()


def test_field_refuses_embedded_paths(tmp_path):
    import field
    with pytest.raises(ValueError):
        field.external(Path(':memory:'), database=True)
    with pytest.raises(ValueError):
        field.external(field.SOURCE / 'src/robot_mission/config/mission.real.yaml')
    field.external(tmp_path / 'mission.db', database=True)
    assert not (tmp_path / 'mission.db').exists()


def test_field_review_only(tmp_path, monkeypatch):
    from types import SimpleNamespace
    import field
    from test_real_preflight import FILLED

    args = SimpleNamespace(yaml=tmp_path / 'mission.yaml', db=tmp_path / 'mission.db',
                           devices=tmp_path / 'devices.json', device='robot-pi',
                           interface_share=tmp_path, verified_points=None)
    args.yaml.write_text(FILLED)
    inventory = json.loads((field.SOURCE / 'src/robot_mission/config/devices.json').read_text())
    inventory[args.device]['board_id'] = '1' * 32
    args.devices.write_text(json.dumps(inventory))
    monkeypatch.setattr(field, 'Device', lambda *_: SimpleNamespace(
        board_id='1' * 32, model='Raspberry Pi 5 Model B'))
    monkeypatch.setenv('ROS_DOMAIN_ID', '71')
    monkeypatch.setenv('ROS_AUTOMATIC_DISCOVERY_RANGE', 'LOCALHOST')
    for name in (*field.real_preflight.onboard_control.DDS_OVERRIDES, 'ROS_LOCALHOST_ONLY',
                 'FASTDDS_BUILTIN_TRANSPORTS'):
        monkeypatch.delenv(name, raising=False)
    import shutil
    shutil.copytree(field.SOURCE / 'src/project_robot_interfaces/msg', tmp_path / 'msg')
    args.interface_share = field.SOURCE / 'src/project_robot_interfaces'
    with pytest.raises(ValueError, match='separate A'):
        field.plan(args)
    args.interface_share = tmp_path
    command = field.plan(args)
    assert f'db_path:={args.db}' in command and 'env:=real' in command
    assert not args.db.exists()
    for name, value in (('P2_GAZEBO', '1'), ('ROS_DOMAIN_ID', '102'),
                        ('FASTDDS_BUILTIN_TRANSPORTS', 'UDPv4'), ('ROS_STATIC_PEERS', 'peer')):
        with monkeypatch.context() as ctx:
            ctx.setenv(name, value)
            with pytest.raises(ValueError):
                field.plan(args)
    for setting in ('d_tcp_port: 0', 'd_tcp_host: 0.0.0.0'):
        args.yaml.write_text(FILLED + '    d_tcp_enable: true\n    ' + setting + '\n')
        with pytest.raises(ValueError, match='loopback'):
            field.plan(args)
    args.yaml.write_text(FILLED)
    (tmp_path / 'msg/RobotStatus.msg').write_text('int32 other')
    with pytest.raises(ValueError, match='definitions differ'):
        field.plan(args)


def test_pack_excludes_local_state_and_rejects_config_edits(tmp_path, monkeypatch):
    import pack
    import tarfile
    root = tmp_path / 'checkout'
    root.mkdir()
    name = 'src/robot_mission/config/devices.json'
    template = b'{"robot-pi": {}}'

    def git(args, **kwargs):
        return {'ls-files': name.encode() + b'\0', 'show': template,
                'rev-parse': 'a' * 40, 'status': b'M'}[args[1]]

    monkeypatch.setattr(pack.subprocess, 'check_output', git)
    for path in (name, 'tools/c_link_eval/real_preflight.py', 'tools/c_deploy/README.md',
                 'tools/c_deploy/release.py', 'tools/c_deploy/check_install.py',
                 'tools/c_deploy/field.py', 'tools/c_deploy/device.py', 'tools/c_deploy/pi_deps.sh',
                 'src/robot_mission/robot_mission/real_guard.py',
                 'src/robot_mission/launch/device_agent.launch.py',
                 'tools/c_deploy/device_private.py', 'src/robot_mission/config/mission.db'):
        file = root / path
        file.parent.mkdir(parents=True, exist_ok=True)
        file.write_bytes(template)
    archive = pack.pack(root, tmp_path)
    original = archive.read_bytes()
    assert pack.pack(root, tmp_path).read_bytes() == original
    with tarfile.open(archive) as tar:
        assert not any(p.endswith(('.db', 'device_private.py')) for p in tar.getnames())
    (root / name).write_text('{"private": {}}')
    with pytest.raises(ValueError, match='local config'):
        pack.pack(root, tmp_path)
