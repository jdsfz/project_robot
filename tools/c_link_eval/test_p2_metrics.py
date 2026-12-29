"""P2 timing math using only synthetic observations, no ROS graph."""
import json
from pathlib import Path
import sys
from types import SimpleNamespace

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parent))
import p2_metrics as metrics  # noqa: E402

PIDS = (10000001, 10000002, 10000003, 10000004, 10000005, 10000006)


def fake_process(pid, domain='13', partition='demo', *, name='nav', mib=1):
    """Return a psutil.Process double with the calls that resources may make."""
    return SimpleNamespace(pid=pid, create_time=lambda: 10, name=lambda: name,
                           info=dict(pid=pid, name=name),
                           environ=lambda: dict(ROS_DOMAIN_ID=domain, GZ_PARTITION=partition),
                           cpu_times=lambda: SimpleNamespace(user=2, system=1),
                           memory_info=lambda: SimpleNamespace(rss=int(mib * 2**20)))


@pytest.fixture
def processes(monkeypatch):
    """Replace the process table; domain 13 and partition demo are ours."""
    psutil = pytest.importorskip('psutil')
    monkeypatch.setenv('ROS_DOMAIN_ID', '13')
    monkeypatch.setenv('GZ_PARTITION', 'demo')
    return lambda *procs: monkeypatch.setattr(psutil, 'process_iter',
                                              lambda *args, **kwargs: iter(procs))


def row(kind, t, **kw):
    return dict(kind=kind, mono=t, sim=kw.pop('sim', t / 2), **kw)


def test_nearest_rank_and_no_synthetic_zero():
    assert metrics.stats(range(1, 21)) == dict(n=20, p95=19, max=20)
    result = metrics.summarize([])
    assert not result['counts'] and result['cpu_pct_cores']['max'] is None
    assert result['rtf']['mean'] is None


def test_age_session_changes_and_status():
    result = metrics.summarize([
        row('observations', 2, stamp=.9, status=1, session='a'),
        row('observations', 3, stamp=1.2, status=2, session='a'),
        row('observations', 5, stamp=0, status=3, session='b')])
    assert result['wall_gap_ms']['observations']['max'] == 2000
    assert result['sim_gap_ms']['observations']['max'] == 1000
    assert result['sim_age_ms']['observations'] == dict(n=2, p95=300, max=300)
    assert result['sessions'] == ['a', 'b']
    assert result['observation_status'][2] == 1


def test_clock_reset_zero_rtf_and_heartbeat_tail():
    def sample(t, sim):
        return row('resources', t, sim=sim, processes=1, cpu=340, rss=3400)
    result = metrics.summarize([
        row('heartbeat', 1), sample(2, 1), sample(3, 1), sample(4, 4),
        sample(5, 2), row('end', 6)])
    assert result['rtf']['n'] == 2
    assert result['rtf']['mean'] == 1.5 and result['rtf']['min'] == 0
    assert result['tail_silence_ms']['heartbeat'] == 5000
    assert result['wall_gap_ms']['heartbeat']['max'] is None
    assert result['cpu_pct_cores']['max'] == 340


def test_only_match_active_goal_once():
    result = metrics.summarize([
        row('nav', 1, code=5, goal='prior'),
        row('nav', 2, code=2, goal='active'),
        row('nav', 3, code=3, goal='active'),
        row('nav', 3.01, code=3, goal='active'),
        row('odom', 3.02, speed=0, turn=.5),
        row('nav', 3.05, code=5, goal='active'),
        row('odom', 3.1, speed=.005, turn=0),
        row('odom', 3.2, speed=0, turn=0)])
    assert result['canceling_to_first_quiet_odom'] == [dict(goal='active', wall_ms=100)]


def test_resources_exclude_other_domains_and_process_reuse(processes):
    processes(fake_process(PIDS[0]), fake_process(PIDS[1], domain='0'),
              fake_process(PIDS[2], partition='other'))
    current, usage = metrics.resources({(PIDS[0], 9): (1, 2)}, 2)
    assert set(current) == {(PIDS[0], 10)}
    assert (usage['processes'], usage['cpu'], usage['rss']) == (1, None, 1)
    _, usage = metrics.resources({(PIDS[0], 10): (1, 2)}, 2)
    assert usage['cpu'] == 100


def test_rss_by_name_sums_mib_of_our_processes_only(processes):
    processes(fake_process(PIDS[0], name='python3', mib=100),
              fake_process(PIDS[1], name='python3', mib=50.5),
              fake_process(PIDS[2], name='gz', mib=300),
              fake_process(PIDS[3], domain='0', name='python3', mib=1000),
              fake_process(PIDS[4], partition='other', name='gz', mib=2000),
              fake_process(PIDS[5], domain='0', partition='other', name='llama', mib=4000))
    _, usage = metrics.resources({}, 2)
    assert usage['rss_by_name'] == {'python3': 150.5, 'gz': 300}
    assert usage['processes'] == 3
    assert usage['rss'] == sum(usage['rss_by_name'].values()) == 450.5


def test_rss_by_name_has_nothing_without_our_processes(processes):
    processes(fake_process(PIDS[0], domain='0'))
    _, usage = metrics.resources({}, 2)
    assert not usage.get('rss_by_name')     # left out or empty: both mean none
    assert usage['processes'] == usage['rss'] == 0


def test_resource_fields_never_hold_a_pid(processes):
    processes(*(fake_process(pid, name=name) for pid, name in zip(PIDS, ('nav', 'nav', 'gz'))))
    current, usage = metrics.resources({}, 2)
    assert {pid for pid, _ in current} == set(PIDS[:3])     # internal bookkeeping only
    text = json.dumps(usage, allow_nan=False)               # exactly what is recorded
    assert set(usage['rss_by_name']) == {'nav', 'gz'}
    assert not any(str(pid) in text for pid in PIDS) and 'pid' not in text


def test_unreadable_process_does_not_split_the_total(processes):
    import psutil

    def denied():
        raise psutil.AccessDenied(PIDS[1])

    broken = fake_process(PIDS[1], name='gone', mib=70)
    broken.memory_info = denied
    processes(fake_process(PIDS[0], name='nav', mib=5), broken)
    _, usage = metrics.resources({}, 2)
    assert usage['rss_by_name'] == {'nav': 5} and usage['rss'] == 5


def test_epoch_and_short_sim_clocks_do_not_produce_ages():
    result = metrics.summarize([
        row('robot', 2, sim=100, stamp=1798000000),
        row('robot', 3, sim=101, stamp=1798000001),
        row('raw', 4, sim=101, stamp=101.01),
        row('observations', 5, sim=1798000001, stamp=100, status=1, session='x')])
    assert result['rejected_clock_stamps'] == {'robot': 2, 'observations': 1}
    assert result['sim_age_ms'] == {'raw': dict(n=1, p95=-10, max=-10)}
    assert result['wall_gap_ms']['robot']['max'] == 1000
