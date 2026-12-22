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


def run(tmp_path, mode, probe, after=99, **extra):
    ws = tmp_path / 'ws'
    for d in ('install', 'test/C', 'tools/demo_front'):
        (ws / d).mkdir(parents=True)
    (ws / 'install/setup.bash').touch()
    (tmp_path / 'source.txt').write_text('stub')
    (ws / 'tools/demo_front/guard.py').write_text(
        GUARD.format(count=str(tmp_path / 'count'), after=after))
    for name in ('tc15_probe.py', 'slow_probe.py'):
        (ws / 'test/C' / name).write_text(f'import sys; sys.exit({probe})')
    # real-b 대역: 받은 환경과 인자를 남기고 probe 로 끝난다
    (ws / 'tools/demo_front/run.sh').write_text(
        f'mkdir -p "$OUT"; env > "$OUT/env"; echo "$*" > "$OUT/args"; exit {probe}')
    (ws / 'test/C/check_real_b.py').write_text('')
    env = os.environ | extra | {'ISO_WORK': str(tmp_path), 'OUT': str(tmp_path / 'out')}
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


def real_b(tmp_path, probe=0, **extra):
    code = run(tmp_path, 'real-b', probe, **extra)
    lines = (tmp_path / 'out/env').read_text().splitlines()
    assert (tmp_path / 'out/args').read_text().split() == ['auto', 'swap']
    return code, dict(ln.split('=', 1) for ln in lines if '=' in ln)


def test_real_b_options_are_off_by_default(tmp_path, monkeypatch):
    for name in ('D_CCTV', 'ZONES_FILE'):
        monkeypatch.delenv(name, raising=False)
    code, env = real_b(tmp_path)
    assert code == 0 and env['D_CCTV'] == '0' and env['ZONES_FILE'] == ''


def test_real_b_forwards_only_the_named_options(tmp_path):
    zones = 'src/robot_perception/config/a b.yaml'
    code, env = real_b(tmp_path, D_CCTV='1', ZONES_FILE=zones, D_CONSOLE='0', NAV_WAIT='1',
                       ROS_DOMAIN_ID='7')
    assert code == 0 and env['D_CCTV'] == '1' and env['ZONES_FILE'] == zones
    assert 'D_CONSOLE' not in env and 'NAV_WAIT' not in env       # 나머지는 여전히 끊는다
    assert env['ROS_DOMAIN_ID'] != '7'


@pytest.mark.parametrize('code', [1, 4])
def test_real_b_keeps_the_demo_exit_code(tmp_path, code):
    assert real_b(tmp_path, probe=code)[0] == code
