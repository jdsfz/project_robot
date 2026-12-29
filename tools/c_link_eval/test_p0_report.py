"""A suggestion or accepted goal alone cannot establish successful recovery."""
import json
import sqlite3

import pytest

from p0_report import summarize


@pytest.mark.parametrize('change', ['none', 'moving', 'wrong_id', 'only_accepted', 'no_api',
                                   'wrong_source', 'no_cancel', 'simulated'])
def test_delivery_loss_evidence(tmp_path, change):
    path = tmp_path / 'internet-moving'
    path.mkdir()
    decision = dict(model='claude-haiku-5-5', api='proceed', action='proceed', link_ok=True,
                    candidate_id='cctv_0/s/1')
    if change == 'simulated':
        decision.update(model='simulated', sim=True)
    if change == 'no_api':
        decision['api'] = 'unavailable'
    if change == 'wrong_source':
        decision['candidate_id'] = 'raspbot_cam_0/s/1'
    rows = [dict(event='ready', sim=1, mono=2, decision=decision),
            dict(event='interrupted', decision=dict(internet_ok=False, action='return_base')),
            dict(event='home', mid='new' if change == 'wrong_id' else 'a', valid=True, x=-1.6,
                 y=2.9, speed=.1 if change == 'moving' else 0, turn=0, v=0, w=0, nav=2,
                 phase='unreceived', sim=20, mono=21)]
    (path / 'events.jsonl').write_text(''.join(json.dumps(r) + '\n' for r in rows))
    db = sqlite3.connect(path / 'mission.db')
    db.execute('CREATE TABLE events(seq INTEGER PRIMARY KEY, event TEXT, snapshot TEXT)')
    events = ['claim', 'accepted', 'canceled', 'stopped', 'return_unreceived',
              'claim', 'accepted', 'success', 'stopped']
    if change == 'no_cancel':
        events.remove('canceled')
    if change == 'only_accepted':
        events = events[:-2]
    for i, event in enumerate(events):
        snap = dict(mid='a', point='handover' if i < 3 else 'base', phase='unreceived', reason='')
        db.execute('INSERT INTO events(event,snapshot) VALUES(?,?)', (event, json.dumps(snap)))
    db.commit()
    db.close()
    assert summarize(path)['passed'] is (change == 'none')
    assert summarize(path, simulated=True)['passed'] is (change == 'simulated')


@pytest.mark.parametrize('change', ['none', 'cancel', 'foreign_check', 'unknown_only',
                                    'other_candidate', 'no_home'])
def test_normal_requires_one_uninterrupted_delivery(tmp_path, change):
    path = tmp_path / 'normal-3'
    path.mkdir()
    ready = dict(model='claude-haiku-5-5', api='proceed', action='proceed', link_ok=True,
                 candidate_id='cctv_0/s/2' if change == 'other_candidate' else 'cctv_0/s/1')
    rows = [dict(event='ready', sim=1, mono=2, decision=ready),
            dict(event='receipt', mid='a'),
            dict(event='sample' if change == 'no_home' else 'home', mid='a', valid=True,
                 x=-1.6, y=2.9, speed=0, turn=0, v=0, w=0, nav=2,
                 phase='completed', sim=20, mono=21)]
    (path / 'events.jsonl').write_text(''.join(json.dumps(r) + '\n' for r in rows))
    db = sqlite3.connect(path / 'mission.db')
    db.execute('CREATE TABLE events(seq INTEGER PRIMARY KEY, event TEXT, snapshot TEXT)')
    db.execute('CREATE TABLE ppe_rechecks(seq INTEGER PRIMARY KEY, mission, observation, result)')
    db.execute('INSERT INTO ppe_rechecks VALUES(1,?,?,?)',
               ('b' if change == 'foreign_check' else 'a', 'raspbot_cam_0-s-t9',
                'unknown' if change == 'unknown_only' else 'not_worn'))
    events = ['approve', 'claim', 'accepted', 'success', 'stopped', 'stopped', 'receive',
              'claim', 'accepted', 'success', 'stopped']
    if change == 'cancel':
        events.insert(3, 'canceled')
    for i, event in enumerate(events):
        snap = dict(mid='a', point='handover' if i < events.index('receive') else 'base',
                    phase='completed', reason='', received=True, target=['cctv_0', 's', 1])
        db.execute('INSERT INTO events(event,snapshot) VALUES(?,?)', (event, json.dumps(snap)))
    db.commit()
    db.close()
    assert summarize(path)['passed'] is (change == 'none')


def test_local_verdict_requires_matching_input_and_source():
    from p0_report import local_evidence
    facts = dict(internet_ok=False, cctv_ok=True, at_base=False, has_candidate=False,
                 has_mission=True, phase='moving')
    trace = dict(facts=facts, elapsed_ms=300, finished_mono=123, verdict='return_base')
    decision = dict(local_backend='llama.cpp', local_file='test.gguf', local='return_base',
                    last_local=trace, internet_ok=False, cctv_ok=True, at_base=False,
                    mission_id='m', phase='moving')
    row = dict(decision=decision, mono=123.1)
    assert local_evidence(row, 'return_base')
    assert not local_evidence(dict(row, mono=200), 'return_base')
    for change in [dict(local_backend='rule'), dict(at_base=True), dict(last_local=None),
                   dict(internet_ok=True), dict(phase='receipt'), dict(local_file='')]:
        assert not local_evidence(dict(row, decision={**decision, **change}), 'return_base')
