"""Read an existing P1 recording. No ROS, network, model calls or control requests."""
import argparse
import json
import math
from pathlib import Path
import sys

import p1_report

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'src/robot_mission'))
from robot_mission.decision_feed import SECRET  # noqa: E402


def clean(value):
    if isinstance(value, str):
        return SECRET.sub('[가림]', value).replace('\n', ' ')[:120]
    if isinstance(value, (float, int)) and math.isfinite(value):
        return value
    return None


def summarize(path):
    timeline, ids, warnings = [], set(), []
    with (Path(path) / 'events.jsonl').open(encoding='utf-8') as stream:
        for number, line in enumerate(stream, 1):
            if not line.strip():
                continue
            try:
                item = json.loads(line)
                decision = item.get('decision') or {}
                battery = item.get('battery') or {}
                event = item['event'].split()[0]
                sim = item['sim']
                if type(sim) not in (int, float) or not math.isfinite(sim):
                    raise ValueError
                row = {k: clean(decision.get(k)) for k in (
                    'api', 'local', 'camera', 'action', 'local_requests', 'internet_ok',
                    'link_ok', 'observation_count', 'model', 'api_reason', 'reason')}
                row.update({k: clean(item.get(k)) for k in (
                    'phase', 'refusal', 'mid', 'x', 'y', 'v', 'w', 'speed', 'turn', 'valid')})
                row.update(event=clean(event), sim=sim, battery=clean(battery.get('mode')),
                           level=clean(battery.get('level')))
                if row['mid'] and not isinstance(row['mid'], str):
                    raise ValueError
            except (ValueError, AttributeError, IndexError, TypeError, KeyError, OverflowError):
                raise ValueError(f'잘못된 시험 기록 {number}행') from None
            if row['mid']:
                ids.add(row['mid'])
            if timeline and row['sim'] < timeline[-1]['sim']:
                warnings.append('시뮬레이션 시각 역행')
            if event in ('timeout', 'unexpected_return'):
                warnings.append(event)
            timeline.append(row)
    if not timeline:
        raise ValueError('빈 시험 기록')
    if len(ids) > 1:
        warnings.append('복수 임무 ID')
    return dict(samples=len(timeline), mission_ids=sorted(ids),
                timeline=timeline, warnings=list(dict.fromkeys(warnings)))


def diagnose(path):
    report = summarize(path)
    result = path / 'result'
    report['trial_exit'] = int(result.read_text().strip()) if result.is_file() else None
    rows = report['timeline']
    end = rows[-1]
    evidence = {}
    if (path / 'mission.db').is_file():
        evidence = p1_report.summarize(path)
    report['warnings'].extend(clean(flag) for flag in evidence.get('flags', []))
    if not evidence or evidence.get('error'):
        report['warnings'].append('임무 DB 증거 부족')
    legs = evidence.get('arrival', [])
    report['goals'] = [dict(point=clean(leg['point']), result=clean(leg['nav_result']),
                            arrived=leg['arrived']) for leg in legs]
    report['outcome'] = '미확인'
    if end['event'] not in ('home', 'critical_held', 'unexpected_return', 'timeout'):
        report['warnings'].append('종료 시점 기록 없음')
    if report['trial_exit'] not in (None, 0):
        report['warnings'].append('시험기 비정상 종료')
    if report['trial_exit'] not in (None, 0) or any(x['event'] in ('timeout', 'unexpected_return') for x in rows):
        report['outcome'] = '시험 중단'
    elif (not report['warnings'] and len(report['mission_ids']) == 1
          and report['mission_ids'] == evidence.get('mission_ids')
          and end['mid'] == report['mission_ids'][0] and legs):
        if end['event'] == 'home' and legs[-1]['point'] == 'base' and legs[-1]['arrived']:
            if end['phase'] == 'completed' and any(
                    leg['point'] == 'handover' and leg['arrived'] for leg in legs):
                report['outcome'] = '배송 완료'
            elif end['phase'] == 'unreceived':
                report['outcome'] = '미수령 복귀'
        if (end['event'] == 'critical_held' and end['phase'] in ('cancelled', 'canceled')
                and len(legs) == 1 and legs[0]['nav_result'] == 'canceled'
                and p1_report.measured(end)['stationary']):
            report['outcome'] = '취소 후 정지 관측'
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('recording', type=Path)
    parser.add_argument('--png', type=Path, help='새 진단 이미지 경로')
    parser.add_argument('--event', help='표시할 한 시점 (기본은 마지막 기록)')
    args = parser.parse_args()
    report = diagnose(args.recording)
    print(json.dumps(report, ensure_ascii=False, indent=2, allow_nan=False), flush=True)
    if args.png:
        from p1_snapshot import render
        render(report, args.png, args.event)


if __name__ == '__main__':
    main()
