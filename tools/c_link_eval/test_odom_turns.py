"""Offline CLI tests for odom_turns.py. Temporary CSV files only, no ROS, Gazebo or hardware."""
# 기대값은 구현을 부르지 않고 메카넘 식과 Gazebo 모델 치수로 따로 계산한다.
import json
import math
import os
from pathlib import Path
import re
import subprocess
import sys

import pytest

HERE = Path(__file__).resolve().parent
SCRIPT = HERE/'odom_turns.py'
MODEL = HERE.parents[1]/'simulation/models/raspbot/model.sdf'
HEADER = 'time_s,x_m,y_m,yaw_rad'
NAMES = ('fl', 'rl', 'fr', 'rr')
TOL = {'abs': 1e-9}


def geometry():
    """(wheel radius, half wheelbase, half track) read as text from the MecanumDrive plugin."""
    # 모델 파일에 선언 없는 gz: 접두사가 있어 XML 파서로는 읽지 못한다. 플러그인 블록만 글자로 읽는다.
    block = re.search(r'<plugin[^>]*MecanumDrive[^>]*>(.*?)</plugin>', MODEL.read_text(), re.S)[1]
    radius, base, track = (float(re.search(rf'<{k}>([^<]+)</{k}>', block)[1]) for k in
                           ('wheel_radius', 'wheelbase', 'wheel_separation'))
    return radius, base/2, track/2


def turns(forward=0., left=0., yaw=0.):
    """Wheel turns for a body motion in metres and radians. Left wheels slow down in a left turn."""
    radius, lx, ly = geometry()
    spin = (lx + ly)*yaw
    angles = (forward-left-spin, forward+left-spin, forward+left+spin, forward-left+spin)
    return {name: angle/radius/math.tau for name, angle in zip(NAMES, angles)}


def cli(tmp_path, text, name='poses.csv'):
    path = tmp_path/name
    path.write_text(text, encoding='utf-8')
    return subprocess.run([sys.executable, str(SCRIPT), str(path)], cwd=tmp_path, timeout=30,
                          capture_output=True, text=True,
                          env=dict(os.environ, PYTHONDONTWRITEBYTECODE='1'))


def report(tmp_path, poses, name='poses.csv'):
    """Run the CLI on (time, x, y, yaw) rows and return its JSON."""
    rows = [HEADER] + [','.join(repr(float(v)) for v in pose) for pose in poses]
    done = cli(tmp_path, '\n'.join(rows) + '\n', name)
    assert done.returncode == 0, done.stderr
    assert done.stderr == ''
    return json.loads(done.stdout)


def same(found, expected):
    assert set(found) == set(NAMES)
    assert [found[k] for k in NAMES] == pytest.approx([expected[k] for k in NAMES], **TOL)


def magnitudes(expected):
    return {k: abs(v) for k, v in expected.items()}


def test_static(tmp_path):
    out = report(tmp_path, [(t*.1, 1.5, -3.2, .7) for t in range(6)])
    assert out['samples'] == 6
    assert out['duration_s'] == pytest.approx(.5)
    assert out['max_step_s'] == pytest.approx(.1)
    assert out['path_length_m'] == out['displacement_m'] == out['max_yaw_step_rad'] == 0
    same(out['signed_turns'], turns())
    same(out['absolute_turns'], turns())
    # 실물 회전수는 주지 않는다. 치수는 Gazebo 모델 값 그대로다.
    assert out['physical_turns'] is None
    assert out['turns_basis'] == 'gazebo_geometry_from_pose_increments'
    assert [out['geometry_m'][k] for k in ('wheel_radius', 'half_wheelbase', 'half_track')] \
        == pytest.approx(geometry())


@pytest.mark.parametrize('heading', [0., .5, -2.2, math.pi])
def test_straight(tmp_path, heading):
    """One metre forward along any heading turns all four wheels the same way."""
    c, s = math.cos(heading), math.sin(heading)
    out = report(tmp_path, [(t, 2 + c*t/10, -1 + s*t/10, heading) for t in range(11)])
    assert out['path_length_m'] == pytest.approx(1.)
    assert out['displacement_m'] == pytest.approx(1.)
    assert out['max_yaw_step_rad'] == pytest.approx(0., **TOL)
    expected = turns(forward=1.)
    assert expected['fl'] == pytest.approx(1/(math.tau*geometry()[0]))
    same(out['signed_turns'], expected)
    same(out['absolute_turns'], expected)


def test_straight_sideways_and_back(tmp_path):
    """Left strafe splits the wheel signs. There and back cancels signed turns only."""
    heading = .5
    c, s = math.cos(heading + math.pi/2), math.sin(heading + math.pi/2)
    left = report(tmp_path, [(t, c*t/20, s*t/20, heading) for t in range(11)], 'left.csv')
    expected = turns(left=.5)
    assert expected['fl'] < 0 < expected['rl'] and expected['rr'] < 0 < expected['fr']
    same(left['signed_turns'], expected)
    same(left['absolute_turns'], magnitudes(expected))

    c, s = math.cos(heading), math.sin(heading)
    track = [min(t, 20 - t)/20 for t in range(21)]      # 0.5 m 앞으로 갔다가 제자리로
    back = report(tmp_path, [(t, c*d, s*d, heading) for t, d in enumerate(track)], 'back.csv')
    assert back['path_length_m'] == pytest.approx(1.)
    assert back['displacement_m'] == pytest.approx(0., **TOL)
    same(back['signed_turns'], turns())
    same(back['absolute_turns'], turns(forward=1.))


@pytest.mark.parametrize('direction', [1, -1])
def test_turn_in_place(tmp_path, direction):
    total = direction*math.pi/2
    out = report(tmp_path, [(t, .3, .4, .2 + total*t/10) for t in range(11)])
    assert out['path_length_m'] == out['displacement_m'] == 0
    assert out['max_yaw_step_rad'] == pytest.approx(math.pi/20)
    expected = turns(yaw=total)
    assert expected['fl'] == expected['rl'] == -expected['fr'] == -expected['rr']
    assert (expected['fr'] > 0) == (direction > 0)
    same(out['signed_turns'], expected)
    same(out['absolute_turns'], magnitudes(expected))


@pytest.mark.parametrize('steps', [4, 40])
def test_turn_along_arc(tmp_path, steps):
    """Quarter circle of radius 0.5 m. Turns follow the arc, path length sums the chords."""
    radius, total = .5, math.pi/2
    angles = [total*i/steps for i in range(steps + 1)]
    out = report(tmp_path, [(i, radius*math.sin(a), radius*(1 - math.cos(a)), a)
                            for i, a in enumerate(angles)])
    same(out['signed_turns'], turns(forward=radius*total, yaw=total))
    assert out['path_length_m'] == pytest.approx(steps*2*radius*math.sin(total/steps/2))
    assert out['path_length_m'] < radius*total
    assert out['displacement_m'] == pytest.approx(radius*math.sqrt(2))
    assert out['max_yaw_step_rad'] == pytest.approx(total/steps)


@pytest.mark.parametrize('direction', [1, -1])
def test_wrap_in_place(tmp_path, direction):
    """Yaw recorded in [-pi, pi] crosses the seam without a jump in the turns."""
    yaws = [direction*(2.5 + .4*i) for i in range(11)]          # 합계 4.0 rad
    wrapped = [math.remainder(yaw, math.tau) for yaw in yaws]
    assert max(abs(b - a) for a, b in zip(wrapped, wrapped[1:])) > 5    # 기록에는 큰 튐이 있다
    seam = report(tmp_path, [(i, 0., 0., yaw) for i, yaw in enumerate(wrapped)], 'seam.csv')
    plain = report(tmp_path, [(i, 0., 0., yaw) for i, yaw in enumerate(yaws)], 'plain.csv')
    expected = turns(yaw=direction*4.)
    for out in (seam, plain):
        assert out['max_yaw_step_rad'] == pytest.approx(.4)
        same(out['signed_turns'], expected)
        same(out['absolute_turns'], magnitudes(expected))


def test_wrap_while_driving(tmp_path):
    """Full circle that starts next to the seam. The heading is written wrapped."""
    radius, start, steps = .4, 3., 16
    poses = []
    for i in range(steps + 1):
        yaw = start + math.tau*i/steps
        poses.append((i, radius*math.sin(yaw), -radius*math.cos(yaw),
                      math.remainder(yaw, math.tau)))
    out = report(tmp_path, poses)
    same(out['signed_turns'], turns(forward=radius*math.tau, yaw=math.tau))
    assert out['displacement_m'] == pytest.approx(0., **TOL)
    assert out['max_yaw_step_rad'] == pytest.approx(math.tau/steps)


def test_wrap_equivalent_headings(tmp_path):
    """The same straight drive with the heading shifted by whole turns."""
    reports = [report(tmp_path, [(t, .1*t, 0., shift) for t in range(6)], f'{n}.csv')
               for n, shift in enumerate((0., math.tau, -2*math.tau))]
    for out in reports:
        same(out['signed_turns'], turns(forward=.5))
        assert out['max_yaw_step_rad'] == pytest.approx(0., **TOL)


def test_wrap_more_than_half_turn_per_sample_is_flagged(tmp_path):
    """A 3.5 rad step reads as the short way round. max_yaw_step_rad shows the sparse sampling."""
    out = report(tmp_path, [(0, 0., 0., 0.), (1, 0., 0., 3.5)])
    assert out['max_yaw_step_rad'] == pytest.approx(math.tau - 3.5)
    same(out['signed_turns'], turns(yaw=3.5 - math.tau))


def test_blank_lines_and_bom(tmp_path):
    text = '\ufeff' + HEADER + '\n0,0,0,0\n\n1,0.2,0,0\n\n'
    done = cli(tmp_path, text)
    assert done.returncode == 0, done.stderr
    out = json.loads(done.stdout)
    assert out['samples'] == 2
    same(out['signed_turns'], turns(forward=.2))


@pytest.mark.parametrize('text,message', [
    ('t,x,y,yaw\n0,0,0,0\n1,0,0,0\n', 'header must be time_s,x_m,y_m,yaw_rad'),
    ('', 'header must be'),
    (HEADER + '\n0,0,0,0\n', 'need at least two poses'),
    (HEADER + '\n0,0,0,0\n0,1,0,0\n', 'line 3: time must increase'),
    (HEADER + '\n1,0,0,0\n0.5,1,0,0\n', 'line 3: time must increase'),
    (HEADER + '\n0,0,0,0\n1,nan,0,0\n', 'line 3: need four finite numbers'),
    (HEADER + '\n0,0,0,0\n1,0,0,inf\n', 'line 3: need four finite numbers'),
    (HEADER + '\n0,0,0,0\n1,0,0\n', 'line 3: need four finite numbers'),
    (HEADER + '\n0,0,0,0\n1,0,0,0,0\n', 'line 3: need four finite numbers'),
    (HEADER + '\n0,0,0,0\n1,x,0,0\n', 'line 3: need four finite numbers'),
])
def test_bad_input_is_refused(tmp_path, text, message):
    done = cli(tmp_path, text)
    assert done.returncode == 2
    assert done.stdout == '' and message in done.stderr


def test_missing_file_is_refused(tmp_path):
    done = subprocess.run([sys.executable, str(SCRIPT), str(tmp_path/'none.csv')], cwd=tmp_path,
                          timeout=30, capture_output=True, text=True,
                          env=dict(os.environ, PYTHONDONTWRITEBYTECODE='1'))
    assert done.returncode == 2 and done.stdout == ''
