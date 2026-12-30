"""hil_receiver 단위시험. 로컬 파이프만 쓴다 (실물·ROS·네트워크 없음)."""
import ast
import json
import os
from pathlib import Path
import time

import hil_receiver as hil
import pytest

DRIVER = (Path(__file__).resolve().parents[2]
          / 'src/raspbot_bringup/raspbot_bringup/raspbot_driver.py')
GEOMETRY = (.03, .07, .08)


def a_wheel_speeds():
    """A 드라이버의 WHEELS·wheel_speeds만 꺼낸다 (rclpy import 없이)."""
    body = [n for n in ast.parse(DRIVER.read_text(encoding='utf-8')).body
            if (isinstance(n, ast.FunctionDef) and n.name == 'wheel_speeds')
            or (isinstance(n, ast.Assign) and getattr(n.targets[0], 'id', None) == 'WHEELS')]
    scope = {}
    exec(compile(ast.Module(body=body, type_ignores=[]), str(DRIVER), 'exec'), scope)
    return scope['WHEELS'], scope['wheel_speeds']


def test_validate_accepts_values_at_limits():
    assert hil.validate([3, *hil.LIMIT], 3, 0) == hil.LIMIT
    low = [-v for v in hil.LIMIT]
    assert hil.validate([0, *low], 0, 0) == tuple(low)


@pytest.mark.parametrize('packet, elapsed', [
    ([1, 0, 0, 0], hil.LEASE),
    ([1, 0, 0], 0),
    ({'seq': 1}, 0),
    ([2, 0, 0, 0], 0),
    ([1.0, 0, 0, 0], 0),
    ([True, 0, 0, 0], 0),
    ([1, .081, 0, 0], 0),
    ([1, 0, -.081, 0], 0),
    ([1, 0, 0, .351], 0),
    ([1, float('nan'), 0, 0], 0),
    ([1, 0, float('inf'), 0], 0),
    ([1, '0', 0, 0], 0),
    ([1, False, 0, 0], 0),
])
def test_validate_rejects(packet, elapsed):
    with pytest.raises(ValueError):
        hil.validate(packet, 1, elapsed)


@pytest.mark.parametrize('velocity', [
    (0, 0, 0), (.08, 0, 0), (0, .08, 0), (0, 0, .35), (.05, -.03, -.2)])
def test_wheels_match_a_driver(velocity):
    names, speeds = a_wheel_speeds()
    expected = speeds(*velocity, *GEOMETRY)
    assert hil.wheels(velocity, GEOMETRY) == pytest.approx([expected[n] for n in names])


@pytest.fixture
def stdin_pipe():
    """fd 0 을 시험용 파이프로 바꾸고 쓰기 끝을 준다."""
    saved = os.dup(0)
    read, write = os.pipe()
    os.dup2(read, 0)
    os.close(read)
    ends = [write]
    yield ends
    os.dup2(saved, 0)
    os.close(saved)
    for fd in ends:
        os.close(fd)


@pytest.mark.parametrize('cut, error, message', [
    ('silent', TimeoutError, 'no response'),
    ('closed', ValueError, 'EOF'),
])
def test_serve_zeroes_output_when_pipe_drops(stdin_pipe, capsys, cut, error, message):
    moving = [.05, 0, 0]
    outputs = []

    def output(velocity):
        outputs.append(velocity)
        if len(outputs) == 1:  # 첫 0 목표 뒤에 주행 목표 1개를 보냄
            os.write(stdin_pipe[0], json.dumps([1, *moving]).encode() + b'\n')
        elif len(outputs) == 2 and cut == 'closed':
            os.close(stdin_pipe.pop())

    os.write(stdin_pipe[0], b'[0, 0, 0, 0]\n')
    start = time.monotonic()
    with pytest.raises(error, match=message):
        hil.serve(GEOMETRY, output)

    assert time.monotonic() - start < 2  # 첫 응답 여유 5 s 가 아니라 LEASE 로 끊김
    assert outputs == [hil.ZERO, tuple(moving), hil.ZERO]
    lines = [json.loads(line) for line in capsys.readouterr().out.splitlines()]
    assert lines[-1] == ['stop', [0, 0, 0, 0], None]
