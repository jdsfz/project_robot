"""Offline C trial diagnostics. Run with one Gazebo peer log per argument.

Timestamps from the Pi log prefix are used only for intervals between logged
events on that device. B/C latency uses the Pi monotonic clock. Capture age
uses the simulated clock. Legacy warnings alone cannot establish expiry.
"""
# 시험 뒤 로그만으로 지연·판단 흐름을 다시 따져 볼 수 있게 분석을 실행 코드와 분리한다.
# CCTV 를 포함한 Gazebo 통합 진단 로그용이며, Sync 01(CCTV 제외) 기록 분석에는 쓰지 않는다.
import argparse
from collections import Counter, defaultdict
import json
from pathlib import Path
import re


def peak_in_two_seconds(stamps):
    """Observed timestamps only, same open-left window as B's trial configuration."""
    ordered = sorted(set(stamps))
    start = peak = 0
    for i, stamp in enumerate(ordered):
        while ordered[start] <= stamp - 2_000_000_000:
            start += 1
        peak = max(peak, i - start + 1)
    return peak


def analyze(lines):
    frames = defaultdict(list)
    transitions = []
    observed = defaultdict(set)
    intake = Counter()
    dispatch = Counter()
    warnings = Counter()
    recovering = None
    intervals = []
    loaded = timeout = active = False
    summary = None
    malformed = 0
    for line in lines:
        loaded |= '[map_io]: Read map ' in line
        timeout |= 'failed to send response to /map_server/change_state (timeout)' in line
        active |= 'Managed nodes are active' in line
        if 'onboard decision action=' in line:
            match = re.search(r'\[(\d+\.\d+)\] \[mission_node\]', line)
            now = float(match[1]) if match else None
            if 'CCTV 영상 상실 뒤 회복 확인 중' in line:
                warnings['recovering'] += 1
                if recovering is None:
                    recovering = now
            else:
                if 'CCTV 영상이 오지 않음' in line:
                    warnings['silent'] += 1
                    if recovering is not None and now is not None and now >= recovering:
                        intervals.append(round((now - recovering) * 1000, 1))
                recovering = None
        try:
            if 'obs_rx_diag final ' in line:
                summary = json.loads(line.split('obs_rx_diag final ', 1)[1])['summary']
            elif 'gazebo_intake {' in line:
                record = json.loads(line.split('gazebo_intake ', 1)[1])
                intake.update(record['intake'])
                for track in record['tracks']:
                    observed[record['session_id'], track['track']].add(int(record['capture_ns']))
            elif 'gazebo_dispatch_diag {' in line:
                record = json.loads(line.split('gazebo_dispatch_diag ', 1)[1])
                dispatch.update(record['manual_checks'])
            elif 'gazebo_cctv_health ' in line:
                event = json.loads(line.split('gazebo_cctv_health ', 1)[1])
                if not isinstance(event, dict) or not isinstance(event.get('health'), str):
                    raise ValueError
                transitions.append(event)
            elif 'frame_timing camera_id=cctv_0 ' in line:
                fields = dict(re.findall(r'(\w+)=([^\s]+)', line.split('frame_timing ', 1)[1]))
                if fields['pub_mono'] != '-':
                    frames[int(fields['stamp_ns'])].append(fields)
        except (ValueError, KeyError, TypeError):
            malformed += 1
    joined = []
    for event in transitions:
        matches = [f for f in frames.get(event.get('capture_ns'), ())
                   if not event.get('session_id') or event['session_id'] == f.get('session_id')]
        if len(matches) != 1 or event.get('receipt_mono_ns') is None:
            continue
        frame = matches[0]
        try:
            inference = float(frame['infer_end_mono']) - float(frame['infer_start_mono'])
            transport = event['receipt_mono_ns'] / 1e9 - float(frame['pub_mono'])
            joined.append(dict(health=event['health'], stamp_ns=event['capture_ns'],
                               capture_age_sim_ms=event.get('capture_age_ms'),
                               since_receipt_ms=event.get('since_receipt_ms'),
                               inference_ms=round(inference * 1000, 3),
                               pub_to_receipt_ms=round(transport * 1000, 3)))
        except (ValueError, KeyError, TypeError):
            malformed += 1
    return dict(map_read_seen=loaded, map_response_timeout_seen=timeout,
                nav2_active_seen=active, warnings=dict(warnings),
                recovery_to_loss_pairs=len(intervals),
                max_recovery_to_loss_ms=max(intervals, default=None),
                obs_final=summary, intake_counts=dict(intake), manual_checks=dict(dispatch),
                observed_track_windows=[
                    dict(session_id=session, track=track, peak_2s=peak_in_two_seconds(stamps))
                    for (session, track), stamps in observed.items()],
                health_transitions=dict(Counter(t['health'] for t in transitions)),
                published_timing_records=sum(map(len, frames.values())),
                joined_transitions=joined, malformed_records=malformed)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('logs', nargs='+', type=Path)
    for path in parser.parse_args().logs:
        with path.open(encoding='utf-8', errors='replace') as stream:
            print(json.dumps(dict(log=str(path), **analyze(stream)), ensure_ascii=False))


if __name__ == '__main__':
    main()
