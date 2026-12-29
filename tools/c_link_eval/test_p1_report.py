"""p1_report: 판단·명령·Nav2 결과·도착을 따로 적고, 영상 이상을 0명과 섞지 않는다."""
import json
from pathlib import Path
import sqlite3
import sys

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parent))

import p1_report as p1  # noqa: E402,I100

STILL = dict(valid=True, speed=0, turn=0, v=0, w=0, nav=2)


def decision(**change):
    base = dict(action='proceed', api='proceed', local='proceed', model='simulated',
                internet_ok=True, cctv_ok=True, camera='ok', at_base=True,
                mission_id='', candidate_id='cctv_0/s/1', reason='r')
    return {**base, **change}


def trial(tmp_path, *, events=None, rows=None, name='normal-1'):
    path = tmp_path / name
    path.mkdir()
    if rows is None:
        rows = [dict(event='ready', sim=1, x=-1.6, y=2.9, **STILL, decision=decision()),
                dict(event='receipt', sim=9, x=1.0, y=0.0, **STILL,
                     decision=decision(mission_id='a', candidate_id='', at_base=False)),
                dict(event='home', sim=20, x=-1.6, y=2.9, **STILL,
                     decision=decision(candidate_id=''))]
    (path / 'events.jsonl').write_text(''.join(json.dumps(r) + '\n' for r in rows))
    if events is None:
        events = ['approve', 'claim:handover', 'accepted', 'success', 'stopped',
                  'receive', 'claim:base', 'accepted', 'success', 'stopped']
    db = sqlite3.connect(path / 'mission.db')
    db.execute('CREATE TABLE events(seq INTEGER PRIMARY KEY, event TEXT, snapshot TEXT)')
    point = ''
    for item in events:
        event, _, claimed = item.partition(':')
        point = claimed or point
        snap = dict(mid='a', point=point, goal=f'a/{point}' if point else '', phase='p',
                    reason='')
        db.execute('INSERT INTO events(event, snapshot) VALUES(?, ?)', (event, json.dumps(snap)))
    db.commit()
    db.close()
    return path


def test_a_normal_delivery_separates_the_four_layers(tmp_path):
    r = p1.summarize(trial(tmp_path))
    assert r['flags'] == [] and r['mission_ids'] == ['a']
    assert [d['action'] for d in r['decisions']] == ['proceed'] * 3
    assert [c['point'] for c in r['commands']] == ['handover', 'base']
    assert [e['event'] for e in r['operator']] == ['approve', 'receive']
    assert [e['event'] for e in r['nav']] == ['accepted', 'success'] * 2
    assert [leg['arrived'] for leg in r['arrival']] == [True, True]
    assert r['arrival'][1]['measured']['base_error_m'] == 0
    assert not {'approve', 'claim', 'stopped'} & {e['event'] for e in r['nav']}


@pytest.mark.parametrize('events, flag', [
    (['approve', 'claim:handover'], '명령만 있고 A 응답 없음'),
    (['approve', 'claim:handover', 'accepted'], '수락만 있고 Nav2 결과 없음'),
    (['approve', 'claim:handover', 'accepted', 'success'], 'Nav2 success 뒤 정지 기록 없음'),
])
def test_an_earlier_layer_never_stands_in_for_a_later_one(tmp_path, events, flag):
    r = p1.summarize(trial(tmp_path, events=events))
    assert len(r['flags']) == 1 and r['flags'][0].startswith(flag)
    assert r['arrival'][0]['arrived'] is False


@pytest.mark.parametrize('change', [dict(speed=.3), dict(valid=False), dict(nav=1),
                                    dict(x=0.0), 'missing'])
def test_nav_success_without_a_measured_stop_is_not_an_arrival(tmp_path, change):
    rows = [dict(event='ready', sim=1, x=-1.6, y=2.9, **STILL, decision=decision()),
            dict(event='receipt', sim=9, x=1.0, y=0.0, **STILL, decision=decision())]
    if change != 'missing':
        rows.append({**dict(event='home', sim=20, x=-1.6, y=2.9, **STILL,
                            decision=decision()), **change})
    r = p1.summarize(trial(tmp_path, rows=rows))
    home = r['arrival'][1]
    assert home['nav_result'] == 'success' and home['arrival']['stop_recorded']
    assert home['arrival']['measured_stopped'] is False and home['arrived'] is False
    assert r['arrival'][0]['arrived'] is True
    assert r['flags'] == ['Nav2 success 지만 실측 도착 확인 없음: base(a/base)']


def test_a_stop_before_the_result_or_an_aborted_goal_is_not_an_arrival(tmp_path):
    r = p1.summarize(trial(tmp_path, events=['approve', 'claim:handover', 'accepted', 'stopped',
                                             'aborted', 'stopped']))
    leg = r['arrival'][0]
    assert leg['nav_result'] == 'aborted' and leg['arrived'] is False
    assert leg['arrival'] == dict(nav_success=False, stop_recorded=True, measured_stopped=True)
    assert leg['stopped_seq'] == 6


def test_a_return_opinion_without_a_return_command_is_flagged(tmp_path):
    rows = [dict(event='ready', sim=1, decision=decision()),
            dict(event='interrupted', sim=5, decision=decision(
                action='return_base', internet_ok=False, api='unavailable', mission_id='a',
                candidate_id='', at_base=False))]
    events = ['approve', 'claim:handover', 'accepted', 'canceled', 'stopped']
    r = p1.summarize(trial(tmp_path, events=events, rows=rows, name='internet-moving'))
    assert 'return_base 판단은 있으나 복귀 명령(claim base) 없음' in r['flags']
    assert [d['action'] for d in r['decisions']] == ['proceed', 'return_base']
    done = p1.summarize(trial(tmp_path, name='internet-receipt', rows=rows, events=events + [
        'return_unreceived', 'claim:base', 'accepted', 'success', 'stopped']))
    assert not [f for f in done['flags'] if f.startswith('return_base')]


def test_a_command_without_a_proceed_opinion_is_flagged(tmp_path):
    rows = [dict(event='ready', sim=1, decision=decision(action='hold', api='hold'))]
    r = p1.summarize(trial(tmp_path, rows=rows, events=['approve', 'claim:handover']))
    assert '명령은 있으나 proceed 판단 기록 없음' in r['flags']


@pytest.mark.parametrize('change, state, cause', [
    (dict(), 'candidate', ''),
    (dict(candidate_id=''), 'clear', ''),
    (dict(candidate_id='', camera='timeout'), 'video_fault', 'timeout'),
    (dict(candidate_id='', camera='never', cctv_ok=False), 'video_fault', 'never'),
    (dict(camera='invalid'), 'video_fault', 'invalid'),          # 후보가 남아 있어도 이상
    (dict(candidate_id='', cctv_ok=False), 'video_fault', 'cctv_ok=false'),
])
def test_video_faults_are_never_counted_as_zero_people(change, state, cause):
    assert p1.vision(decision(**change)) == (state, cause)


def test_missing_vision_fields_are_no_data_not_zero_people():
    assert p1.vision({'action': 'hold'})[0] == 'no_data'


def test_vision_segments_and_counts(tmp_path):
    def row(sim, **change):
        return dict(event='sample', sim=sim, decision=decision(**change))

    rows = [row(1), row(2, candidate_id=''), row(3, candidate_id=''),
            row(4, candidate_id='', camera='timeout', cctv_ok=False),
            row(5, candidate_id='', camera='timeout', cctv_ok=False),
            row(6, candidate_id=''), dict(event='note', sim=7)]
    v = p1.summarize(trial(tmp_path, rows=rows, events=[]))['vision']
    assert v['rows'] == dict(candidate=1, clear=3, video_fault=2)
    assert [(s['state'], s['from_sim'], s['to_sim'], s['rows']) for s in v['segments']] == [
        ('candidate', 1, 1, 1), ('clear', 2, 3, 2), ('video_fault', 4, 5, 2), ('clear', 6, 6, 1)]
    assert v['fault_without_candidate'] == 2


def test_unknown_events_are_kept_not_dropped(tmp_path):
    r = p1.summarize(trial(tmp_path, events=['approve', 'claim:handover', 'accepted',
                                             'something_new', 'success', 'stopped']))
    assert [e['event'] for e in r['other_events']] == ['something_new']


def test_main_prints_json_for_one_trial_or_a_suite(tmp_path, capsys):
    good = trial(tmp_path, name='normal-1')
    assert p1.main([str(good)]) == 0
    assert json.loads(capsys.readouterr().out)['case'] == 'normal-1'
    trial(tmp_path, name='normal-2', events=['approve', 'claim:handover'])
    assert p1.main([str(tmp_path)]) == 1
    assert [r['case'] for r in json.loads(capsys.readouterr().out)] == ['normal-1', 'normal-2']


def test_main_reports_unreadable_evidence_and_leaves_the_folder_alone(tmp_path, capsys):
    path = trial(tmp_path)
    before = sorted(p.name for p in path.iterdir())
    (path / 'mission.db').write_bytes(b'not a database')
    assert p1.main([str(path)]) == 2
    assert 'error' in json.loads(capsys.readouterr().out)
    assert p1.main([str(tmp_path / 'none')]) == 2 and p1.main([]) == 2
    assert sorted(p.name for p in path.iterdir()) == before


def test_distinguish_zero_people_from_no_candidate_and_fault():
    current = decision(candidate_id='', observation_count=0)
    assert p1.vision(current)[0] == 'empty'
    assert p1.vision(dict(current, observation_count=1))[0] == 'observed'
    assert p1.vision(dict(current, camera='stale'))[0] == 'video_fault'
    assert p1.vision(dict(current, observation_count=None))[0] == 'no_data'


def test_unplanned_return_is_not_a_pass_even_when_home(tmp_path):
    rows = [dict(event='unexpected_return', sim=30, x=-1.6, y=2.9, **STILL,
                 decision=decision())]
    result = p1.summarize(trial(tmp_path, rows=rows, events=[
        'approve', 'claim:handover', 'accepted', 'canceled',
        'claim:base', 'accepted', 'success', 'stopped']))
    assert result['flags'] == ['예정된 시험 단계에 도달하기 전 미수령 복귀']
    assert result['arrival'][-1]['arrived']


@pytest.mark.parametrize('field,value', [('mid', 'other'), ('session', 'other'),
                                         ('goal', 'other'), ('goal', None)])
def test_nav2_arrival_belongs_to_the_right_goal(tmp_path, field, value):
    row = dict(event='receipt', sim=9, x=0.1, y=2.89, **STILL, decision=decision(),
               goal='nav1', mid='a', session='s')
    path = trial(tmp_path, events=['claim:handover', 'accepted', 'success', 'stopped'],
                 rows=[row])
    with sqlite3.connect(path / 'mission.db') as db:
        db.execute("""UPDATE events SET snapshot=json_set(
            json_remove(snapshot, '$.goal'), '$.session', 's', '$.goal_seq', 2)""")
    assert not p1.summarize(path)['arrival'][0]['arrived']
    (path / 'mission.log').write_text(
        '[INFO] A link: goal map goal=a/handover/2 nav2_goal_id=nav1 session=s\n')
    assert p1.summarize(path)['arrival'][0]['arrived']
    row[field] = value
    (path / 'events.jsonl').write_text(json.dumps(row))
    result = p1.summarize(path)
    assert not result['arrival'][0]['arrived'] and result['flags']


@pytest.mark.parametrize('event', ['accepted', 'success', 'stopped'])
def test_mismatched_db_event_cannot_complete_the_current_goal(tmp_path, event):
    path = trial(tmp_path)
    with sqlite3.connect(path / 'mission.db') as db:
        db.execute("UPDATE events SET snapshot=json_set(snapshot, '$.goal', 'a/other') "
                   "WHERE event=? AND seq < 6", (event,))
    result = p1.summarize(path)
    assert not result['arrival'][0]['arrived'] and result['flags']
    assert result['arrival'][1]['arrived']


def test_no_goals_or_observations_cannot_be_a_pass(tmp_path):
    path = trial(tmp_path, rows=[], events=[])
    assert p1.summarize(path)['flags']
    assert p1.main([str(path)]) == 1


def test_accept_after_result_does_not_count(tmp_path):
    r = p1.summarize(trial(tmp_path, events=['claim:handover', 'success', 'accepted', 'stopped']))
    assert not r['arrival'][0]['arrived']
    assert r['flags'] == ['Nav2 success 앞 수락 기록 없음: handover(a/handover)']


@pytest.mark.parametrize('result', ['aborted', 'rejected', 'failed', 'canceled'])
def test_incomplete_or_failed_goal_is_flagged(tmp_path, result):
    r = p1.summarize(trial(tmp_path, events=['claim:handover', 'accepted', result]))
    assert r['flags'] and not r['arrival'][0]['arrived']


def test_truncated_cancel_or_motion_does_not_confirm_hold():
    leg = dict(goal='m/handover', session='s', mid='m', nav_result='canceled', accepted_seq=2)
    mapping = {('m/handover', 's'): {'uuid'}}
    rows = [dict(STILL, mid='m', session='s', goal='uuid', phase='cancelled',
                 mono=i, event='sample') for i in range(8)]
    rows[0]['event'], rows[-1]['event'] = 'critical_stop', 'critical_held'
    assert p1.held_after_cancel(rows, [leg], mapping)
    assert not p1.held_after_cancel(rows[:-1], [leg], mapping)
    rows[3]['v'] = 0.15
    assert not p1.held_after_cancel(rows, [leg], mapping)
