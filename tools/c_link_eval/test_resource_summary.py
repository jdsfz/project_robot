"""Exercise resource_summary.py on small hand-made logs. No load, swap, service, ROS or Gazebo."""
# 여기 쓰인 메모리 값과 시간은 계산을 확인하려고 만든 예시이며 운용 기준이 아니다.
import io
import json
import math
from pathlib import Path
import subprocess
import sys

import pytest

import resource_summary as rs

SCRIPT = Path(rs.__file__)


def row(t, rss, fmt=0, available=1000., used=0., total=100., **extra):
    time_key, rss_key = rs.FORMATS[fmt]
    return {time_key: t, rss_key: rss, 'available_mib': available, 'swap_used_mib': used,
            'swap_total_mib': total, **extra}


def text(*rows):
    return ''.join(json.dumps(r) + '\n' for r in rows)


def run(*rows, **kwargs):
    return rs.summarize(io.StringIO(text(*rows)), **kwargs)


def cli(path, *options):
    done = subprocess.run([sys.executable, '-B', str(SCRIPT), str(path), *options],
                          capture_output=True, text=True, timeout=20)
    return done.returncode, done.stdout, done.stderr


@pytest.fixture
def log(tmp_path):
    def write(data):
        path = tmp_path/'resources.jsonl'
        path.write_bytes(data if isinstance(data, bytes) else data.encode())
        return path
    return write


# --- 집계 정확성 ---

@pytest.mark.parametrize('fmt', [0, 1])
def test_summary_values(fmt):
    # a grows 1 MiB/s, b falls 0.5 MiB/s, on uneven times.
    rows = [row(t, dict(a=100+t, b=50-t/2), fmt, available, used)
            for t, available, used in ((0, 900, 0), (1, 700, 5), (4, 800, 9), (10, 850, 2))]
    result = run(*rows)
    assert result['samples'] == 4 and result['last_time_s'] == 10
    assert result['window'] == dict(start_s=0., end_s=None, samples=4)
    assert result['available_mib'] == dict(start=900, min=700, end=850)
    assert result['swap_used_peak_mib'] == 9
    a, b, total = result['groups']['a'], result['groups']['b'], result['total']
    assert (a['peak_rss_mib'], b['peak_rss_mib'], total['peak_rss_mib']) == (110, 50, 155)
    assert a['slope_mib_per_min'] == pytest.approx(60)
    assert b['slope_mib_per_min'] == pytest.approx(-30)
    assert total['slope_mib_per_min'] == pytest.approx(30) and total['groups_changed'] is False
    assert (a['slope_samples'], a['slope_first_s'], a['slope_last_s']) == (4, 0, 10)


def test_total_peak_is_simultaneous():
    result = run(row(0, dict(a=100, b=1)), row(1, dict(a=1, b=100)), row(2, dict(a=60, b=60)))
    assert [g['peak_rss_mib'] for g in result['groups'].values()] == [100, 100]
    assert result['total']['peak_rss_mib'] == 120


def test_slope_is_least_squares_not_end_to_end():
    # Mean time 1.5, mean 2.5: sxy = 5, sxx = 5, while the end to end slope is zero.
    values = [0, 5, 5, 0]
    assert run(*[row(t, dict(a=v+1)) for t, v in enumerate(values)])[
        'groups']['a']['slope_mib_per_min'] == pytest.approx(0)
    values = [1, 1, 1, 5]
    assert run(*[row(t, dict(a=v)) for t, v in enumerate(values)])[
        'groups']['a']['slope_mib_per_min'] == pytest.approx(60*6/5)


def test_slope_keeps_precision_at_large_offsets():
    # A small growth on a large RSS late in a long run.
    rows = [row(1e6+i/2, dict(a=8000+i/1000)) for i in range(2000)]
    assert run(*rows)['groups']['a']['slope_mib_per_min'] == pytest.approx(.12, rel=1e-6)


def test_window_limits_slope_but_not_peaks():
    values = {0: 900, 10: 100, 20: 110, 30: 120, 40: 5}
    result = run(*[row(t, dict(a=v), available=v) for t, v in values.items()], start=10, end=30)
    group = result['groups']['a']
    assert result['samples'] == 5 and result['window'] == dict(start_s=10, end_s=30, samples=3)
    assert group['slope_mib_per_min'] == pytest.approx(60)   # Both ends are included.
    assert (group['slope_samples'], group['slope_first_s'], group['slope_last_s']) == (3, 10, 30)
    assert group['peak_rss_mib'] == result['total']['peak_rss_mib'] == 900
    assert result['available_mib'] == dict(start=900, min=5, end=5)


def test_window_edges_are_exact():
    rows = [row(t, dict(a=1)) for t in (9.999, 10, 20, 20.001)]
    assert run(*rows, start=10, end=20)['window']['samples'] == 2


@pytest.mark.parametrize('values,slope,used', [
    ([7], None, 1), ([0, 0], None, 0), ([0, 7, 0], None, 1), ([5, 5], 0., 2)])
def test_undefined_slope_is_none_not_zero(values, slope, used):
    group = run(*[row(t, dict(a=v)) for t, v in enumerate(values)])['groups']['a']
    assert group['slope_mib_per_min'] == slope and group['slope_samples'] == used
    assert (group['slope_first_s'] is None) == (used == 0)


def test_stopped_group_leaves_fit_and_marks_total():
    rows = [row(0, dict(a=10, b=100)), row(1, dict(a=11, b=100)),
            row(2, dict(a=12, b=0)), row(3, dict(a=13, b=0))]
    result = run(*rows)
    assert result['groups']['a']['slope_mib_per_min'] == pytest.approx(60)
    assert result['groups']['b']['slope_mib_per_min'] == pytest.approx(0)
    assert result['groups']['b']['slope_samples'] == 2
    assert result['total']['groups_changed'] is True and result['total']['slope_mib_per_min'] < 0
    assert run(*rows, start=0, end=1)['total']['groups_changed'] is False
    assert run(*rows, start=2, end=3)['total']['groups_changed'] is False


def test_late_group_is_accepted_and_marked():
    result = run(row(0, {}), row(1, dict(a=10)), row(2, dict(a=10, b=5)), row(3, dict(a=10, b=6)))
    assert result['total'] == dict(result['total'], peak_rss_mib=16, groups_changed=True)
    assert result['groups']['b']['slope_samples'] == 2
    assert result['groups']['a']['slope_samples'] == 3


def test_group_outside_window_keeps_its_peak():
    result = run(row(0, dict(a=10)), row(1, dict(a=10)), row(9, dict(a=10, b=70)), end=1)
    assert result['groups']['b'] == dict(peak_rss_mib=70, slope_mib_per_min=None, slope_samples=0,
                                         slope_first_s=None, slope_last_s=None)


# --- 비정상 표본: 파일 전체를 거부하고 줄 번호를 알려야 한다 ---

GOOD = row(0, dict(a=1))
NUMBERS = ['t', 'available_mib', 'swap_used_mib', 'swap_total_mib']


@pytest.mark.parametrize('value', [None, True, '1', -1, -1e-9, math.nan, math.inf, -math.inf, [1]])
@pytest.mark.parametrize('key', [*NUMBERS, 'rss'])
def test_bad_number_is_refused(key, value):
    bad = row(1, dict(a=1))
    if key == 'rss':
        bad['rss']['a'] = value
    else:
        bad[key] = value
    name = 'rss of a' if key == 'rss' else key
    with pytest.raises(ValueError, match=f'^line 2: {name} is not a (finite )?number'):
        run(GOOD, bad, row(2, dict(a=1)))


@pytest.mark.parametrize('key', [*NUMBERS, 'rss'])
def test_missing_key_is_refused(key):
    bad = row(1, dict(a=1))
    del bad[key]
    with pytest.raises(ValueError, match=f'^line 2: sample lacks {key}$'):
        run(GOOD, bad)


@pytest.mark.parametrize('bad,reason', [
    (row(0, dict(a=1)), 'time does not increase'),
    (row(1, dict(a=1), fmt=1), 'sample format changed'),
    (row(1, dict(a=1), seconds=1), 'expected exactly one'),
    (row(1, {}), 'group missing from sample: a'),
    (row(1, dict(b=1)), 'group missing from sample: a'),
    (row(1, [1]), 'rss is not an object'),
    (row(1, None), 'rss is not an object'),
    (row(1, dict(a=1), used=100.5), 'swap used exceeds swap total'),
    ([1], 'sample is not an object'),
    ({}, 'expected exactly one'),
])
def test_inconsistent_sample_is_refused(bad, reason):
    with pytest.raises(ValueError, match='^line 2: ' + reason):
        run(GOOD, bad)


def test_time_going_back_is_refused():
    with pytest.raises(ValueError, match='^line 3: time does not increase'):
        run(row(5, dict(a=1)), row(6, dict(a=1)), row(5.5, dict(a=1)))


@pytest.mark.parametrize('used,total', [(0, 0), (100, 100)])
def test_swap_limits_are_accepted(used, total):
    assert run(row(0, dict(a=1), used=used, total=total))['swap_used_peak_mib'] == used


@pytest.mark.parametrize('line', [
    '\n', '{"t": 1\n', 'not json\n', '[' * 60000 + '\n',
    json.dumps(row(1, dict(a=1))).replace('"t": 1', '"t": 1, "t": 2') + '\n',
    json.dumps(row(1, dict(a=1))).replace('"a": 1', '"a": 1, "a": 2') + '\n',
    json.dumps(row(1, dict(a=1))),   # Cut off without its newline.
])
def test_broken_line_is_refused(line):
    with pytest.raises(ValueError, match='^line 2: '):
        rs.summarize(io.StringIO(text(GOOD) + line))


@pytest.mark.parametrize('extra,ok', [(0, True), (1, False)])
def test_line_length_limit(extra, ok):
    line = text(row(0, dict(a=1), pad=''))
    line = line.replace('"pad": "', '"pad": "' + 'x'*(rs.MAX_LINE - len(line) + extra))
    assert len(line) == rs.MAX_LINE + extra
    if ok:
        assert rs.summarize(io.StringIO(line))['samples'] == 1
    else:
        with pytest.raises(ValueError, match='^line 1: line is cut off or longer'):
            rs.summarize(io.StringIO(line))


@pytest.mark.parametrize('rows,options,reason', [
    ([], {}, 'no samples'),
    ([row(0, {}), row(1, {})], {}, 'no RSS group'),
    ([row(0, dict(a=1)), row(5, dict(a=1))], dict(start=1, end=4), 'no sample in the slope'),
])
def test_nothing_to_summarize(rows, options, reason):
    with pytest.raises(ValueError, match='^' + reason):
        run(*rows, **options)


def test_max_gap_boundary():
    rows = [row(t, dict(a=1)) for t in (0, .5, 2.5)]
    assert run(*rows)['samples'] == run(*rows, max_gap=2.)['samples'] == 3
    with pytest.raises(ValueError, match='^line 3: gap of 2.000 s exceeds 1.999 s'):
        run(*rows, max_gap=1.999)


# --- 명령줄 ---

def test_cli_prints_json_and_leaves_the_log(log):
    data = text(row(0, dict(a=1)), row(1, dict(a=2)))
    path = log(data.replace('\n', '\r\n'))
    before = path.read_bytes()
    code, out, err = cli(path)
    assert (code, err) == (0, '') and json.loads(out) == rs.summarize(io.StringIO(data))
    assert path.read_bytes() == before and list(path.parent.iterdir()) == [path]


@pytest.mark.parametrize('data', [
    '', text(GOOD, row(1, dict(a=math.nan))), text(GOOD) + '{"t": 1',
    b'\xff\xfe\n',
    # pc_memory_guard.py logs cgroup bytes and no RSS: it must not pass as an RSS log.
    text(dict(phase='running', t=0., group_bytes=dict(current=1), available_mib=1.,
              swap_used_mib=0., swap_total_mib=0.))])
def test_cli_refuses_without_partial_output(log, data):
    code, out, err = cli(log(data))
    assert code == 2 and out == ''
    assert err.startswith('resource_summary: ') and 'Traceback' not in err


def test_cli_missing_file(tmp_path):
    code, out, err = cli(tmp_path/'none.jsonl')
    assert code == 2 and out == '' and 'Traceback' not in err


@pytest.mark.parametrize('options', [
    ('--start', '5', '--end', '5'), ('--start', '-1'), ('--start', 'nan'), ('--end', 'nan'),
    ('--start', 'inf'), ('--max-gap', '0'), ('--max-gap', 'nan'), ('--max-gap', 'inf')])
def test_cli_refuses_bad_options(log, options):
    code, out, err = cli(log(text(GOOD)), *options)
    assert code == 2 and out == '' and 'usage:' in err


@pytest.mark.parametrize('rows', [
    [row(0, dict(a=10**400))],                          # An integer too large for a float.
    [row(10**400, dict(a=1))],
    [row(0, dict(a=1), available=10**400)],
    [row(0, dict(a=1.7e308, b=1.7e308))],               # Finite values, infinite sum.
    [row(0, dict(a=1)), row(1e200, dict(a=2))],         # Infinite sxx would give a slope of 0.
    [row(0, dict(a=1)), row(1e10, dict(a=1.7e308))],    # Infinite sxy.
])
def test_cli_refuses_overflow_cleanly(log, rows):
    code, out, err = cli(log(text(*rows)))
    assert code == 2 and out == ''
    assert err.startswith('resource_summary: ') and 'Traceback' not in err


def test_large_finite_values_are_still_summarized():
    result = run(row(0, dict(a=1e300)), row(1, dict(a=2e300)))
    assert result['total']['peak_rss_mib'] == 2e300
    assert result['groups']['a']['slope_mib_per_min'] == pytest.approx(6e301)


def test_sum_overflow_outside_the_window_is_refused():
    big = row(0, dict(a=1.7e308, b=1.7e308))
    with pytest.raises(ValueError, match='^line 1: '):
        run(big, row(1, dict(a=1, b=1)), row(2, dict(a=1, b=1)), start=1)
