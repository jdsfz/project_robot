#!/usr/bin/env python3
"""
P1-6 기록기: p0_trial 결과 폴더 하나를 읽어 네 층을 따로 적는다 (읽기 전용, ROS 없음).

    python3 tools/c_link_eval/p1_report.py <시험 폴더 또는 그 상위 폴더>   → JSON (stdout)

  decisions  판단 의견   events.jsonl 의 /p0/decision (API·로컬 의견과 정책 action)
  commands   실제 명령   mission.db events 의 claim (C 가 A 에 낸 목표)
  nav        Nav2 결과   mission.db events 의 accepted/success/aborted/canceled/rejected
  arrival    도착 확인   success 뒤의 stopped 기록, 그리고 표지 행의 정지·위치 실측
  vision     영상 이상(video_fault)과 정상 영상에 후보 없음(clear)을 구분

앞 층이 뒤 층을 대신하지 않는다: 의견만 있고 명령이 없거나, 수락만 있고 결과가 없거나,
success 만 있고 정지 근거가 없으면 flags 에 남긴다. 분류 기준은 C 임의, 다른 파트 미합의.
종료 코드: 0 flags 없음, 1 flags 있음, 2 근거 파일을 못 읽음.
"""
import json
import math
import re
from pathlib import Path
import sqlite3
import sys

OPERATOR = {'approve', 'receive', 'return_unreceived', 'resume', 'recover', 'close_on_site'}
NAV = {'accepted', 'success', 'aborted', 'canceled', 'rejected', 'failed'}
FINAL = NAV - {'accepted'}
NAV_STATE = {0: 'idle', 1: 'moving', 2: 'succeeded', 3: 'failed', 4: 'canceled'}
BASE_XY, BASE_RADIUS_M = (-1.6, 2.9), 0.2            # p0_trial.base() 와 같은 값


def vision(decision):
    """(상태, 원인). 영상 이상이면 후보가 비어 있어도 0명으로 세지 않는다."""
    camera, ok = decision.get('camera'), decision.get('cctv_ok')
    if camera is None and ok is None:
        return 'no_data', 'decision 에 camera·cctv_ok 없음'
    if camera not in (None, 'ok'):
        return 'video_fault', str(camera)
    if ok is False:
        return 'video_fault', 'cctv_ok=false'
    if 'observation_count' in decision:
        count = decision['observation_count']
        if type(count) is not int or count < 0:
            return 'no_data', 'invalid observation count'
        if count == 0:
            return 'empty', ''
        if not decision.get('candidate_id'):
            return 'observed', ''
    if decision.get('candidate_id'):
        return 'candidate', ''
    return 'clear', ''


def measured(row):
    """표지 행에서 독립적으로 잰 정지·위치. 값이 없으면 None 으로 둔다."""
    if not row:
        return None
    keys = ('speed', 'turn', 'v', 'w')
    limits = dict(speed=.02, turn=.05, v=.02, w=.05)

    def finite(k):
        return type(row.get(k)) in (int, float) and math.isfinite(row[k])

    known = all(finite(k) for k in keys)
    out = dict(event=row.get('event'), sim=row.get('sim'), pose_valid=row.get('valid'),
               stationary=all(abs(row[k]) < limits[k] for k in keys) if known else None,
               nav_state=NAV_STATE.get(row.get('nav'), row.get('nav')),
               xy=[row.get('x'), row.get('y')])
    if known and finite('x') and finite('y'):
        out['base_error_m'] = round(((row['x'] - BASE_XY[0]) ** 2
                                     + (row['y'] - BASE_XY[1]) ** 2) ** .5, 4)
    return out


def goal_id(snapshot):
    """Mission.goal is computed, so most mission DB snapshots do not store it."""
    point, mid = snapshot.get('point'), snapshot.get('mid')
    suffix = {'base': 'return_seq', 'handover': 'goal_seq', 'locker': 'locker_seq'}
    if not mid or point not in suffix:
        return None
    number = snapshot.get(suffix[point], 0)
    return snapshot.get('goal') or f'{mid}/{point}' + (f'/{number}' if number else '')


def goal_map(path):
    log = path / 'mission.log'
    mapped = {}
    if log.exists():
        pattern = re.compile(r'A link: goal map goal=(\S+) nav2_goal_id=(\S+) session=(\S+)')
        with log.open(errors='replace') as stream:
            for line in stream:
                match = pattern.search(line)
                if match:
                    goal, nav, session = match.groups()
                    mapped.setdefault((goal, session), set()).add(nav)
    return mapped


def read(path):
    rows = [json.loads(line) for line in (path / 'events.jsonl').read_text().splitlines()
            if line.strip()]
    db = sqlite3.connect((path / 'mission.db').resolve().as_uri() + '?mode=ro', uri=True)
    try:
        events = [dict(seq=seq, event=event, goal=goal_id(snap), **{k: snap.get(k) for k in (
            'mid', 'point', 'session', 'phase', 'reason')})
            for seq, event, snap in ((s, e, json.loads(j)) for s, e, j in db.execute(
                'SELECT seq, event, snapshot FROM events ORDER BY seq'))]
    finally:
        db.close()
    return rows, events


def decisions(rows):
    """의견이나 action 이 바뀐 행만 남긴다."""
    out, last = [], None
    for row in rows:
        d = row.get('decision') or {}
        if not d:
            continue
        key = tuple(d.get(k) for k in ('action', 'api', 'local', 'internet_ok', 'cctv_ok',
                                       'camera', 'mission_id', 'candidate_id'))
        if key != last:
            last = key
            out.append(dict(sim=row.get('sim'), event=row.get('event'), action=d.get('action'),
                            reason=d.get('reason'), api=d.get('api'), local=d.get('local'),
                            model=d.get('model'), internet_ok=d.get('internet_ok'),
                            cctv_ok=d.get('cctv_ok'), camera=d.get('camera'),
                            at_base=d.get('at_base'), mission_id=d.get('mission_id') or '',
                            candidate_id=d.get('candidate_id') or ''))
    return out


def matching_mark(leg, rows, mapping, route):
    """P1 uses the Nav2 UUID on ROS and a logical goal ID in the DB."""
    labels = {'base': ('home', 'unexpected_return'), 'handover': ('receipt',)}
    candidates = []
    for row in rows:
        if row.get('event') not in labels.get(leg['point'], ()):
            continue
        mid = (row.get('decision') or {}).get('mission_id')
        if (mid and mid != leg['mid']) or ('mid' in row and row['mid'] != leg['mid']):
            continue
        if leg['session']:
            if row.get('mid') != leg['mid'] or row.get('session') != leg['session']:
                continue
            if mapping.get((leg['goal'], leg['session'])) != {row.get('goal')}:
                continue
        elif row.get('goal'):
            if row['goal'] != leg['goal']:
                continue
        elif sum(r['point'] == leg['point'] for r in route) != 1:
            # Older sessionless single-mission logs have no UUID.
            continue
        candidates.append(row)
    return candidates[0] if len(candidates) == 1 else None


def legs(events, rows, mapping):
    """claim 마다 한 구간: 명령 → 수락 → Nav2 결과 → 정지 기록 → 실측."""
    out = []
    active = {}
    for e in events:
        key = (e['mid'], e['session'], e['point'], e['goal'])
        if e['event'] == 'claim':
            leg = dict(point=e['point'], goal=e['goal'], mid=e['mid'], session=e['session'],
                       command_seq=e['seq'], accepted_seq=None,
                       nav_result=None, nav_seq=None, stopped_seq=None)
            out.append(leg)
            active[key] = leg
        elif key in active and e['goal'] and e['event'] in NAV | {'stopped'}:
            leg = active[key]
            if e['event'] == 'accepted' and leg['nav_seq'] is None:
                leg['accepted_seq'] = leg['accepted_seq'] or e['seq']
            elif e['event'] in FINAL and leg['nav_result'] is None:
                leg['nav_result'], leg['nav_seq'] = e['event'], e['seq']
            elif e['event'] == 'stopped' and leg['stopped_seq'] is None and leg['nav_seq']:
                leg['stopped_seq'] = e['seq']
    for leg in out:
        mark = matching_mark(leg, rows, mapping, out)
        leg['measured'] = measured(mark)
        m = leg['measured'] or {}
        leg['arrival'] = dict(
            nav_success=leg['nav_result'] == 'success',
            stop_recorded=leg['stopped_seq'] is not None,
            measured_stopped=bool(m.get('pose_valid') is True and m.get('stationary')
                                  and 'base_error_m' in m
                                  and m.get('nav_state') == 'succeeded'
                                  and (leg['point'] != 'base'
                                       or m.get('base_error_m', 9) < BASE_RADIUS_M)))
        leg['arrived'] = leg['accepted_seq'] is not None and all(leg['arrival'].values())
    return out


def segments(rows):
    out = []
    for row in rows:
        if 'decision' not in row:
            continue
        state, cause = vision(row.get('decision') or {})
        if out and (out[-1]['state'], out[-1]['cause']) == (state, cause):
            out[-1].update(to_sim=row.get('sim'), rows=out[-1]['rows'] + 1)
        else:
            out.append(dict(state=state, cause=cause, from_sim=row.get('sim'),
                            to_sim=row.get('sim'), rows=1))
    return out


def held_after_cancel(rows, route, mapping):
    """Require one correlated cancel and at least seven seconds of stationary samples."""
    start = [i for i, r in enumerate(rows) if r.get('event') == 'critical_stop']
    if len(start) != 1 or len(route) != 1 or rows[-1].get('event') != 'critical_held':
        return False
    leg = route[0]
    if leg['nav_result'] != 'canceled' or leg['accepted_seq'] is None:
        return False
    samples = rows[start[0]:]
    times = [r.get('mono') for r in samples]
    if not all(type(t) in (int, float) and math.isfinite(t) for t in times):
        return False
    if times[-1] - times[0] < 7 or any(not 0 <= b-a <= 2 for a, b in zip(times, times[1:])):
        return False
    goals = mapping.get((leg['goal'], leg['session']))
    return all(r.get('mid') == leg['mid'] and r.get('session') == leg['session']
               and r.get('goal') and goals == {r['goal']}
               and r.get('valid') is True and measured(r)['stationary']
               and r.get('phase') in ('cancelled', 'canceled')
               for r in samples)


def summarize(path):
    path = Path(path)
    try:
        rows, events = read(path)
        mapping = goal_map(path)
    except (OSError, ValueError, sqlite3.Error) as error:
        return dict(case=path.name, error=f'근거를 읽지 못함: {type(error).__name__}', flags=[])
    marks = {r.get('event'): r for r in rows if r.get('event') != 'sample'}
    opinion, route, seen = decisions(rows), legs(events, rows, mapping), segments(rows)
    flags = []
    if ('critical_stop' in marks or 'critical_held' in marks) and not held_after_cancel(
            rows, route, mapping):
        flags.append('취소 후 7초 정지 유지 근거 부족')
    if not route:
        flags.append('목표 전송 근거 없음')
    if not rows:
        flags.append('실측 기록 없음')
    if len({(r['mid'], r['goal']) for r in route}) != len(route):
        flags.append('동일 임무 목표 중복 전송')
    if 'unexpected_return' in marks:
        flags.append('예정된 시험 단계에 도달하기 전 미수령 복귀')
    if 'timeout' in marks:
        flags.append('시험 제한 시간 초과')
    for leg in route:
        name = f"{leg['point']}({leg['goal']})"
        if leg['accepted_seq'] is None and leg['nav_result'] is None:
            flags.append(f'명령만 있고 A 응답 없음: {name}')
        elif leg['nav_result'] == 'success' and leg['accepted_seq'] is None:
            flags.append(f'Nav2 success 앞 수락 기록 없음: {name}')
        elif leg['nav_result'] is None:
            flags.append(f'수락만 있고 Nav2 결과 없음: {name}')
        elif leg['nav_result'] == 'success' and not leg['arrival']['stop_recorded']:
            flags.append(f'Nav2 success 뒤 정지 기록 없음: {name}')
        elif leg['nav_result'] == 'success' and not leg['arrival']['measured_stopped']:
            flags.append(f'Nav2 success 지만 실측 도착 확인 없음: {name}')
        elif (leg['nav_result'] == 'canceled' and not leg['arrival']['stop_recorded']
              and 'unexpected_return' not in marks):
            flags.append(f'취소 뒤 정지 기록 없음: {name}')
        elif leg['nav_result'] in ('aborted', 'rejected', 'failed'):
            flags.append(f"목표 실패 {leg['nav_result']}: {name}")
    returns = {leg['mid'] for leg in route if leg['point'] == 'base'}
    if any(d['action'] == 'return_base' and d['mission_id'] and d['at_base'] is False
           and d['mission_id'] not in returns for d in opinion):
        flags.append('return_base 판단은 있으나 복귀 명령(claim base) 없음')
    if route and not any(d['action'] == 'proceed' for d in opinion):
        flags.append('명령은 있으나 proceed 판단 기록 없음')
    counts = {}
    for s in seen:
        counts[s['state']] = counts.get(s['state'], 0) + s['rows']
    fault_rows = [r for r in rows if 'decision' in r
                  and vision(r.get('decision') or {})[0] == 'video_fault']
    return dict(
        case=path.name,
        mission_ids=sorted({e['mid'] for e in events if e['mid']}),
        decisions=opinion,
        checkpoints=[dict(event=r['event'], sim=r.get('sim'), phase=r.get('phase'),
                          battery=r.get('battery', {}).get('mode'), refusal=r.get('refusal'),
                          observation_count=r['decision'].get('observation_count'),
                          local_requests=r['decision'].get('local_requests'),
                          recovery_ns=r.get('recovery_ns'), measurement=measured(r))
                     for r in rows if r.get('decision') and r.get('event') != 'sample'],
        operator=[e for e in events if e['event'] in OPERATOR],
        commands=[dict(seq=leg['command_seq'], point=leg['point'], goal=leg['goal'])
                  for leg in route],
        nav=[e for e in events if e['event'] in NAV],
        arrival=route,
        other_events=[e for e in events
                      if e['event'] not in OPERATOR | NAV | {'claim', 'stopped'}],
        vision=dict(rows=counts, segments=seen,
                    fault_without_candidate=sum(
                        1 for r in fault_rows
                        if not (r.get('decision') or {}).get('candidate_id')),
                    note='empty는 정상 관측 0건, observed는 관측 있음, clear는 과거 기록에서 후보 없음, video_fault는 입력 이상'),
        flags=flags)


def main(argv=None):
    args = sys.argv[1:] if argv is None else argv
    if len(args) != 1:
        print(__doc__.strip().splitlines()[2].strip(), file=sys.stderr)
        return 2
    root = Path(args[0])
    single = (root / 'events.jsonl').is_file()
    folders = [root] if single else sorted(p.parent for p in root.glob('*/events.jsonl'))
    results = [summarize(folder) for folder in folders]
    print(json.dumps(results[0] if single else results, ensure_ascii=False, indent=2))
    if not results or any('error' in r for r in results):
        return 2
    return 1 if any(r['flags'] for r in results) else 0


if __name__ == '__main__':
    sys.exit(main())
