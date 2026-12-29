"""P1 evidence distinctions using the simulator's real report format without ROS."""
import json
from pathlib import Path
import sys
from types import SimpleNamespace

sys.path.insert(0, str(Path(__file__).resolve().parent))

import p1_device_live as live  # noqa: E402
import p1_devices as p1  # noqa: E402


def with_reports(skip=()):
    bench = p1.Bench()
    evidence = live.Evidence(lambda: bench.t)
    bench.cycle(skip)
    req = bench.monitor.poll()
    for agent in bench.agents:
        report = agent.respond(req, bench.t, True)
        assert bench.monitor.accept(json.dumps(report))
        evidence.report(report)
    evidence.snapshot(bench.monitor.snapshot())
    return evidence, bench


def fill_outputs(evidence):
    for topic in (live.DECISION, live.BATTERY, live.CCTV, live.ROBOT):
        evidence.output(topic, {'test': True})


def test_positive_counts_are_not_proof_of_processing():
    evidence, bench = with_reports()
    assert not evidence.ready()
    data = evidence.describe()
    assert all(r['matched_fresh_report'] and r['board_processing'] == 'unverified'
               for r in data['roles'].values())
    assert all(t['state'] == 'unobserved' for t in data['node_outputs'].values())
    fill_outputs(evidence)
    assert evidence.ready()
    assert evidence.describe()['roles']['cctv-pi']['board_processing'] == 'unverified'
    bench.t += live.p0.PERIOD
    assert not evidence.ready()
    assert evidence.describe()['handling'][live.DECISION] is None
    assert evidence.describe()['node_outputs'][live.ROBOT]['state'] == 'expired'


def test_not_measured_and_zero_are_distinct():
    evidence, bench = with_reports(('/odom',))
    fill_outputs(evidence)
    assert not evidence.ready()
    role = evidence.describe()['roles']['sub-pi']
    assert role['response'] == 'ONLINE'
    assert role['topic_states']['/odom'] == 'zero_in_window'
    bench.t += live.p0.TIMEOUT
    role = evidence.describe()['roles']['sub-pi']
    assert role['response'] == 'UNVERIFIED' and role['last_registry_state'] == 'ONLINE'
    assert role['topic_states']['/odom'] == 'unmeasured' and role['observation'] is None


def test_registry_revokes_cached_positive_counts_when_duplicate_arrives():
    evidence, bench = with_reports()
    fill_outputs(evidence)
    assert evidence.ready()
    duplicate = bench.agent('sub-pi')
    report = duplicate.respond(bench.monitor.registry.request, bench.t, True)
    assert bench.monitor.accept(json.dumps(report))
    evidence.snapshot(bench.monitor.snapshot())
    assert not evidence.ready()
    role = evidence.describe()['roles']['sub-pi']
    assert role['response'] == 'DUPLICATE'
    assert role['model'] is None and role['observation'] is None


def test_faulty_camera_is_not_an_empty_scene():
    msg = SimpleNamespace(camera_id='cctv_0', source_status=1, SOURCE_CAMERA_OK=1, observations=[])
    assert live.source_output(msg)['observation_count'] == 0
    msg.source_status = 2
    assert live.source_output(msg)['observation_count'] is None


def test_report_and_registry_must_refer_to_same_instance():
    evidence, bench = with_reports()
    fill_outputs(evidence)
    evidence.report(dict(evidence.reports['robot-pi'][1], instance='a' * 32))
    assert not evidence.ready()
    assert not evidence.describe()['roles']['robot-pi']['matched_fresh_report']
    evidence.snapshot({})
    assert evidence.describe()['roles']['sub-pi']['response'] == 'UNOBSERVED'
