"""Summarize observed Gazebo travel, HIL commands and driver estimates."""
# 시험마다 같은 기준으로 비교하고 나중에 다시 확인하려고 원본 기록에서 판정과 좌표표를 만든다. 합격 범위는 이 시험 전용이다.
# 이동 거리는 Gazebo 값, 회전수는 목표 속도로 계산한 값, a_estimated_xy는 A 드라이버의 명령 적분 추정이다.
# 실물은 엔코더를 읽지 않아 physical_turns를 비워 둔다. 합격이 실물 바퀴의 회전이나 정지를 뜻하지는 않는다.
import csv
import json
import math
from pathlib import Path
from statistics import median
import sys


def report(rows):
    end = rows[-1]
    lease_ms = end.get('lease_ms',250)
    stages = {}
    for row in rows:
        stages.setdefault(row['phase'], []).append(row)
    def settled(rows, field):
        last = next((i for i in reversed(range(len(rows)))
                     if max(map(abs, rows[i][field])) >= .002), -1)
        return round((rows[last+1]['t'] - rows[0]['t'])*1000, 1) if last+1 < len(rows) else None
    stop = {name: {field: settled(seg, field) for field in ('target', 'odom', 'a_odom_velocity')}
            for name, seg in stages.items() if name in ('stop', 'stop_left', 'estop')}
    target_m = sum(a['target'][0]*(b['t']-a['t']) for a,b in zip(rows, rows[1:]))
    delta = [end[k]-rows[0][k] for k in ('x','y')]
    checks = dict(
        ready=list(stages)==['ready','forward','stop','left','stop_left','right','estop'],
        distance=.24 <= end['displacement'] <= .27 and abs(target_m-end['displacement']) <= .015,
        directions=all(any(r['a_odom_velocity'][i]*sign > .002 for r in stages.get(name, []))
                       for name,i,sign in [('forward',0,1),('left',2,1),('right',2,-1)]),
        held=all(len([r for r in seg if r['t']-seg[0]['t'] > .5]) >= 4 and
                 all(max(map(abs, r['odom']+r['a_odom_velocity'])) < .002 and
                     not any(r['target']) and r['reason']==(2 if name=='estop' else 0)
                     for r in seg if r['t']-seg[0]['t'] > .5)
                 for name,seg in stages.items() if name in ('stop','stop_left','estop')),
        feedback=(lease_ms == 250 or (lease_ms == 350 and end['a_mode'] in ('mock','lifted'))) and
                 all(r['a_mode']==end['a_mode'] and r.get('lease_ms',250)==lease_ms and
                     r['a_reason']==0 and r['seq']==i and r['rtt_ms'] < lease_ms
                     for i,r in enumerate(rows,1)))
    return dict(checks=checks,mode=end['a_mode'], completed=end['done'] and not end['fault'],
                count=len(rows), start_xy=[rows[0][k] for k in ('x','y')],
                end_xy=[end[k] for k in ('x','y')], delta_xy=delta,
                path_m=end['distance'], displacement_m=end['displacement'],
                pi_forward_target_m=target_m, error_mm=(target_m-end['displacement'])*1000,
                a_estimated_xy=end['a_estimated_xy'], physical_turns=None,
                target_turns=end['turns'], signed_turns=end['signed_turns'],
                stop_ms=stop, max_c=max(r['temp'] for r in rows),
                median_rtt_ms=median(r['rtt_ms'] for r in rows),
                max_rtt_ms=max(r['rtt_ms'] for r in rows),
                seq_ok=all(r['seq']==i for i,r in enumerate(rows,1)),
                command_feedback={k: [min(r['a_odom_velocity'][i] for r in seg)
                                       if k=='right' else max(r['a_odom_velocity'][i] for r in seg)
                                       for i in (0,2)] for k,seg in stages.items()})


def corner_report(rows):
    end = rows[-1]
    phases = list(dict.fromkeys(r['phase'] for r in rows))
    choice = end['detour']['choice']
    lease_ms = end.get('lease_ms', 250)
    sign = {'left': 1, 'right': -1}.get(choice, 0)
    checks = dict(
        sequence=lease_ms in (250, 300, 350) and all(r.get('lease_ms',250)==lease_ms and
                     r['seq']==i and r['rtt_ms'] < lease_ms and r['reason']==0
                     for i,r in enumerate(rows,1)),
        stages=phases==['ready','approach','thinking','turn_out','face_aisle','cross',
                        'brake','turn_back','align','bypass','finish'],
        heading=sign != 0 and any(r['phase']=='cross' and
                                  abs(r['yaw']-sign*math.pi/2)<.02 for r in rows)
                and abs(end['yaw'])<.02,
        forward_only=all(r['safe'][1]==0 and not (r['safe'][0] and r['safe'][2]) for r in rows),
        stop=not any(end['safe']) and max(map(abs,end['odom']))<.002)
    return dict(mode='gazebo', count=len(rows), checks=checks, choice=choice,
                completed=end['done'] and not end['fault'], path_m=end['distance'],
                max_rtt_ms=max(r['rtt_ms'] for r in rows),max_c=max(r['temp'] for r in rows),
                physical_turns=None)


def write(folder):
    rows = [json.loads(line) for line in (folder/'trace.jsonl').read_text().splitlines()
            if line.startswith('{"seq":')]
    if not rows:
        raise ValueError('no acknowledged samples')
    info = corner_report(rows) if 'detour' in rows[-1] else report(rows)
    end = rows[-1]
    info['lease_ms'] = end.get('lease_ms',250) if 'detour' in end or end.get('a_mode') in ('mock','lifted') else 250
    if end.get('clock_basis'):
        info['clock_basis'] = end['clock_basis']
        info['elapsed_before_s'] = end['elapsed_before_s']
        info['elapsed_raw_s'] = end['elapsed_raw_s']
        info['correction_ms'] = (end['elapsed_raw_s']-end['elapsed_before_s'])*1000
        info['max_rtt_before_ms'] = max(r['rtt_before_ms'] for r in rows)
        info['checks']['raw_clock'] = all(r['clock_basis']=='CLOCK_MONOTONIC_RAW'
            and r['elapsed_raw_s'] > 0 for r in rows) and all(
            0 < b['elapsed_raw_s']-a['elapsed_raw_s'] < info['lease_ms']/1000 for a,b in zip(rows,rows[1:]))
    (folder/'result.json').write_text(json.dumps(info, indent=2)+'\n')
    with (folder/'coordinates.csv').open('w', newline='') as f:
        w = csv.writer(f)
        w.writerow(['seq','phase','elapsed_s','sim_s','x_m','y_m','yaw_rad','distance_m',
                    'displacement_m','goal_fl_rev','goal_rl_rev','goal_fr_rev','goal_rr_rev',
                    'a_est_x_m','a_est_y_m','physical_turns','temp_c','rtt_ms',
                    'clock_basis','elapsed_before_s','elapsed_raw_s','rtt_before_ms',
                    'vx','vy','wz','choice','lease_ms'])
        for r in rows:
            w.writerow([r[k] for k in ('seq','phase','t','sim','x','y','yaw','distance','displacement')]
                       + r['turns']+r.get('a_estimated_xy',[None,None])+[None,r['temp'],r['rtt_ms']]
                       + [r.get(k) for k in ('clock_basis','elapsed_before_s','elapsed_raw_s','rtt_before_ms')]
                       + r['safe'] + [r.get('detour',{}).get('choice'),r.get('lease_ms',250)])
    print(json.dumps(info))


if __name__ == '__main__':
    write(Path(sys.argv[1]))
