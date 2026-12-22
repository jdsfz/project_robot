"""iso_sim.sh 종료 코드 시험. 가짜 사본과 대역 스크립트만 쓰고 ROS 노드·Gazebo 는 띄우지 않는다."""

import os
import pathlib
import subprocess

import pytest

SH = pathlib.Path(__file__).resolve().parent / 'iso_sim.sh'
pytestmark = pytest.mark.skipif(not os.path.exists('/opt/ros/jazzy/setup.bash'),
                                reason='ROS 2 Jazzy 없음')
# 부를 때마다 한 글자씩 적고, after 번째부터 실패하는 guard
GUARD = """import pathlib, sys
f = pathlib.Path({count!r})
f.write_text((f.read_text() if f.exists() else '') + 'x')
sys.exit(len(f.read_text()) >= {after})
"""


def run(tmp_path, mode, probe, after=99):
    ws = tmp_path / 'ws'
    for d in ('install', 'test/C', 'tools/demo_front'):
        (ws / d).mkdir(parents=True)
    (ws / 'install/setup.bash').touch()
    (tmp_path / 'source.txt').write_text('stub')
    (ws / 'tools/demo_front/guard.py').write_text(
        GUARD.format(count=str(tmp_path / 'count'), after=after))
    for name in ('tc15_probe.py', 'slow_probe.py'):
        (ws / 'test/C' / name).write_text(f'import sys; sys.exit({probe})')
    env = os.environ | {'ISO_WORK': str(tmp_path), 'OUT': str(tmp_path / 'out')}
    return subprocess.run(['bash', str(SH), *mode.split()], env=env, capture_output=True,
                          timeout=60).returncode


@pytest.mark.parametrize('mode', ['tc15', 'slow demo'])
@pytest.mark.parametrize('probe', [0, 1, 2])
def test_exit_code_is_the_probe_result(tmp_path, mode, probe):
    assert run(tmp_path, mode, probe) == probe


@pytest.mark.parametrize('mode', ['tc15', 'slow demo'])
@pytest.mark.parametrize('probe', [0, 1])
def test_leftover_processes_are_always_inconclusive(tmp_path, mode, probe):
    assert run(tmp_path, mode, probe, after=2) == 2
