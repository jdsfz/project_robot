"""Regression guards for the isolated live fault recorder."""
import json
import sqlite3

import pytest

from p0_resilience import verify


@pytest.mark.parametrize('defect', ['none', 'rearmed', 'new_goal', 'motion', 'late', 'foreign'])
def test_link_fault_needs_measured_stop_and_no_new_claim(tmp_path, defect):
    path = tmp_path / 'sensor_up-moving'
    path.mkdir()
    rows = [
        dict(event='ready', mid='', decision=dict(model='claude-haiku-5-5', api='proceed')),
        dict(event='outbound', mid='a', v=.15, speed=.15),
        dict(event='interrupted', mid='a', mono=3),
        dict(event='locked', mid='b' if defect == 'foreign' else 'a', auto_on=False,
             decision=dict(link_ok=defect == 'rearmed'), mono=11,
             peak_stopped=.08 if defect == 'motion' else 0,
             velocity_samples=0 if defect == 'late' else 110)]
    (path / 'events.jsonl').write_text(''.join(json.dumps(row)+'\n' for row in rows))
    db = sqlite3.connect(path / 'mission.db')
    db.execute('CREATE TABLE events(seq INTEGER PRIMARY KEY, event TEXT, snapshot TEXT)')
    for event in ['approve', 'claim', 'accepted', 'canceled', 'stopped'] + ['claim']*(defect == 'new_goal'):
        db.execute('INSERT INTO events(event,snapshot) VALUES (?,?)',
                   (event, json.dumps(dict(mid='a', point='handover'))))
    db.commit()
    db.close()
    assert verify(path)['passed'] is (defect == 'none')


@pytest.mark.parametrize('owners', [[], ['_NODE_NAME_UNKNOWN_'], ['other'],
                                    ['p0_link', '_NODE_NAME_UNKNOWN_'], ['p0_link']])
def test_baseline_requires_confirmed_single_owner(monkeypatch, owners):
    from types import SimpleNamespace as NS
    import p0_baseline_cancel as cancel
    now = iter(range(200))
    monkeypatch.setattr(cancel.time, 'monotonic', lambda: next(now))
    trial = NS(node=NS(get_node_names=lambda: [],
                       get_publishers_info_by_topic=lambda _: [NS(node_name=n) for n in owners]),
               rclpy=NS(spin_once=lambda *a, **k: None), stopped=lambda: True, now=lambda: 1)
    if owners == ['p0_link']:
        cancel.Trial.preflight(trial)
    else:
        with pytest.raises(RuntimeError):
            cancel.Trial.preflight(trial)
