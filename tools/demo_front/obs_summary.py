#!/usr/bin/env python3
"""
C mission.log의 obs_rx_diag 줄을 모아 관측 지연·입력 끊김을 요약한다 (끝난 뒤 분석용, 판정에 안 씀).

  python3 obs_summary.py <mission.log> <out.json>

slow_receipt = 1 s를 넘겼지만 시연 한도(2 s) 안이라 계속한 것. input_lost = C가 실제로 임무를 세운 것.
틱 사건은 C가 로그 간격을 제한하므로 slow_receipt_events는 최소 횟수다. 시간은 longest_ms·tick_causes를 본다.
"""
import json
import re
import sys

LINE = re.compile(r'obs_rx_diag (event|summary|final) (\{.*\})')
CONTEXT = ('mission_id', 'phase', 'point', 'receipt_cause', 'last_status', 'age_ms',
           'age_ros_ms', 'limit_ms', 'receipt_limit_ms')


def summarize(lines):
    slow = none = suppressed = bad = 0
    lost, statuses, totals, label = [], {}, None, None
    for line in lines:
        found = LINE.search(line)
        if not found:
            continue
        try:
            data = json.loads(found[2])
        except ValueError:
            bad += 1
            continue
        if found[1] != 'event':
            totals, label = data, found[1]
        elif data.get('kind') == 'tick_cause':
            cause = str(data.get('to'))
            slow += 'slow_receipt' in cause
            none += 'no_receipt' in cause
            suppressed += data.get('suppressed_before') or 0
        elif data.get('kind') == 'receipt_status':
            name = str(data.get('to'))
            statuses[name] = statuses.get(name, 0) + 1
        elif (data.get('kind') == 'mission_reason' and data.get('reason') == 'input_lost'
              and (data.get('previous_reason') != 'input_lost'
                   or not lost or lost[-1]['mission_id'] != data.get('mission_id'))):
            lost.append({key: data.get(key) for key in CONTEXT})
    return {'slow_receipt_events': slow, 'no_receipt_events': none,
            'suppressed_tick_events': suppressed, 'status_changes': statuses,
            'input_lost': lost, 'totals_label': label, 'totals': totals, 'bad_lines': bad}


def text(result):
    s = (result['totals'] or {}).get('summary') or {}
    out = [f'OBS slow_receipt={result["slow_receipt_events"]} '
           f'no_receipt={result["no_receipt_events"]} input_lost={len(result["input_lost"])} '
           f'(생략된 틱 사건 {result["suppressed_tick_events"]}) '
           f'상태 변화={result["status_changes"]}']
    if s:
        out.append(f'  수신 {s.get("rx_hz_mean")} Hz, 간격 p95 {s.get("gap_p95_ms")} ms, 최대 '
                   f'{s.get("gap_max_ms")} ms, 최장 {s.get("longest_ms")} '
                   f'({result["totals_label"]})')
    else:
        out.append('  누계 없음 (C가 30 s 전에 끝났거나 진단 줄이 없음)')
    out += [f'  input_lost: {json.dumps(item, ensure_ascii=False)}'
            for item in result['input_lost']]
    return out


def main(argv):
    if len(argv) != 3:
        print(__doc__, file=sys.stderr)
        return 2
    try:
        with open(argv[1], encoding='utf-8', errors='replace') as f:
            result = summarize(f)
        with open(argv[2], 'w', encoding='utf-8') as f:
            json.dump(result, f, ensure_ascii=False, indent=1)
    except OSError as e:
        print(f'obs_summary.py: {e}', file=sys.stderr)
        return 1
    print('\n'.join(text(result)), flush=True)
    return 0


if __name__ == '__main__':
    sys.exit(main(sys.argv))
