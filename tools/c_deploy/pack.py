"""Build a deterministic, source-only C release. Run in the development checkout."""
import argparse
import gzip
import hashlib
import io
import json
from pathlib import Path
import subprocess
import tarfile

ROOT = Path(__file__).resolve().parents[2]
# Never package a working directory recursively: it may hold a DB, credentials or logs.
PACKAGES = ('project_robot_interfaces', 'robot_perception', 'robot_mission')


def sources(root):
    paths = {'tools/c_link_eval/real_preflight.py', 'tools/c_deploy/README.md',
             'tools/c_deploy/release.py', 'tools/c_deploy/field.py', 'tools/c_deploy/check_install.py'}
    tracked = subprocess.check_output(['git', 'ls-files', '-z', 'src'], cwd=root).decode().split('\0')
    for path in tracked:
        parts = Path(path).parts
        if len(parts) < 3 or parts[1] not in PACKAGES:
            continue
        if (parts[2:] in [('package.xml',), ('setup.py',), ('setup.cfg',), ('CMakeLists.txt',)]
                or (len(parts) == 4 and (parts[2], Path(path).suffix) in {
                    ('msg', '.msg'), ('launch', '.py'), ('config', '.yaml'),
                    ('config', '.json'), ('resource', ''), (parts[1], '.py')})):
            paths.add(path)
    # The same allowlist applies before these new files have been committed.
    paths.update(['src/robot_mission/robot_mission/real_guard.py',
                  'src/robot_mission/launch/device_agent.launch.py'])
    paths.update(['tools/c_deploy/device.py', 'tools/c_deploy/pi_deps.sh'])
    for path in sorted(paths):
        file = root / path
        if file.is_symlink() or not file.resolve().is_relative_to(root):
            raise ValueError(f'Unexpected source path: {path}')
        data = file.read_bytes()
        if '/config/' in path:
            clean = subprocess.check_output(['git', 'show', 'HEAD:' + path], cwd=root)
            # Never distribute uncommitted site data, including comments.
            if data != clean:
                def active(content):
                    return [line for line in content.splitlines() if not line.startswith(b'#')]
                if not path.endswith('/mission.real.yaml') or active(data) != active(clean):
                    raise ValueError(f'Keep local config outside the source tree: {path}')
                data = clean
        if path.endswith('/devices.json') and any('board_id' in d for d in json.loads(data).values()):
            raise ValueError('Do not ship registered device IDs')
        yield path, data


def pack(root, output):
    files = dict(sources(root))
    provenance = {
        'base_commit': subprocess.check_output(['git', 'rev-parse', 'HEAD'], cwd=root, text=True).strip(),
        'dirty': bool(subprocess.check_output(['git', 'status', '--porcelain', '--', 'src',
                                               'tools/c_link_eval/real_preflight.py', 'tools/c_deploy'], cwd=root)),
    }
    files['source.json'] = (json.dumps(provenance, indent=2) + '\n').encode()
    hashes = {name: hashlib.sha256(data).hexdigest() for name, data in files.items()}
    files['manifest.json'] = (json.dumps(hashes, indent=2, sort_keys=True) + '\n').encode()
    output.mkdir(parents=True, exist_ok=True)
    archive = output / 'robot-c.tar.gz'
    with archive.open('wb') as raw, gzip.GzipFile(fileobj=raw, filename='', mode='wb', mtime=0) as gz:
        with tarfile.open(fileobj=gz, mode='w') as tar:
            for name, data in sorted(files.items()):
                info = tarfile.TarInfo('robot-c/' + name)
                info.size = len(data)
                info.mode = 0o755 if name.endswith('.sh') else 0o644
                tar.addfile(info, io.BytesIO(data))
    checksum = hashlib.sha256(archive.read_bytes()).hexdigest()
    archive.with_suffix('.gz.sha256').write_text(f'{checksum}  {archive.name}\n')
    return archive


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, default=ROOT / 'build/c-release')
    print(pack(ROOT, parser.parse_args().output))
