"""headless_server.sh 오프라인 시험. 가짜 gz만 실행하며 실제 Gazebo는 띄우지 않는다."""
import json
import os
from pathlib import Path
import signal
import subprocess
import sys

import pytest

SCRIPT = Path(__file__).with_name('headless_server.sh')
FLAGS = ['sim', '-r', '-s', '--headless-rendering']
RENDER = dict(LIBGL_ALWAYS_SOFTWARE='1', GALLIUM_DRIVER='llvmpipe')
STUB = '''#!{python}
import json, os, signal, sys
keys = ('GZ_IP', 'GZ_PARTITION', 'LIBGL_ALWAYS_SOFTWARE', 'GALLIUM_DRIVER')
with open(os.environ['STUB_LOG'], 'x') as log:
    env = {{k: os.environ.get(k) for k in keys}}
    json.dump(dict(args=sys.argv[1:], pid=os.getpid(), env=env), log)
code = int(os.environ.get('STUB_CODE', '0'))
if code < 0:
    os.kill(os.getpid(), -code)
sys.exit(code)
'''


class Server:
    """가짜 gz를 PATH 맨 앞에 두고 스크립트를 실행한다."""

    def __init__(self, folder):
        self.log = folder/'gz.json'
        self.cwd = folder
        stub = folder/'bin/gz'
        stub.parent.mkdir()
        stub.write_text(STUB.format(python=sys.executable))
        stub.chmod(0o755)
        self.env = {k: v for k, v in os.environ.items() if k not in RENDER}
        self.env.update(PATH=f'{stub.parent}:/usr/bin:/bin', STUB_LOG=str(self.log),
                        GZ_IP='127.0.0.1', GZ_PARTITION='test_partition')

    def run(self, *args, **env):
        for key, value in env.items():
            if value is None:
                self.env.pop(key, None)
            else:
                self.env[key] = value
        proc = subprocess.Popen(['bash', str(SCRIPT), *map(str, args)], cwd=self.cwd, env=self.env,
                                stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True)
        self.pid = proc.pid
        try:
            self.out, self.err = proc.communicate(timeout=20)
        finally:
            if proc.poll() is None:
                proc.kill()
                proc.communicate()
        self.call = json.loads(self.log.read_text()) if self.log.exists() else None
        return proc.returncode


@pytest.fixture
def server(tmp_path):
    return Server(tmp_path)


@pytest.fixture
def world(tmp_path):
    path = tmp_path/'world.sdf'
    path.write_text('<sdf/>')
    return path


def test_flags_and_environment(server, world):
    assert server.run(world) == 0
    assert server.call['args'] == [*FLAGS, str(world)]
    assert server.call['env'] == dict(RENDER, GZ_IP='127.0.0.1', GZ_PARTITION='test_partition')


def test_software_rendering_overrides_inherited_gpu(server, world):
    assert server.run(world, LIBGL_ALWAYS_SOFTWARE='0', GALLIUM_DRIVER='d3d12') == 0
    assert {k: server.call['env'][k] for k in RENDER} == RENDER


def test_gz_replaces_the_shell(server, world):
    """같은 PID여야 run.py의 종료 신호와 RSS 측정이 gz에 바로 적용된다."""
    assert server.run(world) == 0
    assert server.call['pid'] == server.pid


@pytest.mark.parametrize('name', [
    'two words.sdf', '한글 월드.sdf', 'star*[a]?.sdf', 'quote\'"$(touch hacked)`x`;&.sdf',
    '-r.sdf', '--help'])
def test_path_is_one_literal_argument(server, tmp_path, name):
    (tmp_path/name).write_text('<sdf/>')
    assert server.run(name) == 0                        # 상대 경로로 넘긴다
    assert server.call['args'] == [*FLAGS, str(tmp_path/name)]
    assert not (tmp_path/'hacked').exists()


@pytest.mark.parametrize('env', [
    dict(GZ_IP=None), dict(GZ_IP=''), dict(GZ_IP='0.0.0.0'), dict(GZ_IP='192.168.0.2'),
    dict(GZ_IP='127.0.0.10'), dict(GZ_PARTITION=None), dict(GZ_PARTITION='')])
def test_refuses_without_local_isolation(server, world, env):
    assert server.run(world, **env) == 2
    assert server.call is None and 'GZ_IP=127.0.0.1' in server.err


@pytest.mark.parametrize('kind', ['none', 'empty', 'missing', 'folder', 'extra'])
def test_refuses_bad_file_arguments(server, world, tmp_path, kind):
    args = dict(none=[], empty=[''], missing=[tmp_path/'missing.sdf'], folder=[tmp_path],
                extra=[world, world])[kind]
    assert server.run(*args) == 2
    assert server.call is None and 'local SDF file' in server.err


@pytest.mark.parametrize('code', [1, 7, 255, -signal.SIGTERM, -signal.SIGSEGV])
def test_failure_is_propagated(server, world, code):
    assert server.run(world, STUB_CODE=str(int(code))) == code
    assert server.call['args'][:1] == ['sim']


def test_missing_gz_is_a_failure(server, world, tmp_path):
    """gz가 없으면 성공으로 보이면 안 된다. 실제 gz를 찾지 못하도록 PATH를 제한한다."""
    tools = tmp_path/'tools'
    tools.mkdir()
    for name in ('bash', 'realpath'):
        (tools/name).symlink_to(f'/usr/bin/{name}')
    assert server.run(world, PATH=str(tools)) == 127
    assert server.call is None
