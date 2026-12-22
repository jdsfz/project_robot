"""
느린 Gazebo 에서 관측 수신 한도 2 s(시연 설정)와 1 s(엄격) 비교 판정. ROS 없이 돈다. 실행은 slow_probe.py.

같은 부하(시뮬 배속을 잠깐 낮춤)에서
  demo    2 s 한도: 1~2 s 수신 간격을 겪고도 임무가 수령 단계(receipt)까지 가야 한다
  strict  한도 키를 뺀 1 s: 같은 부하에서 input_lost 로 멈춰야 한다 (안 멈추면 부하가 약해 비교가 안 됨)
사유 input_lost 는 B 의 STALE 에서도 나므로, C 진단 로그(obs_rx_diag)가 '수신 간격 때문'이라고 남긴 것만
센다. 두 한도와 부하·문턱은 모두 **C 임의, 다른 파트 미합의**다.
"""

import json

LIMIT_MS, DEMO_MS = 1000.0, 2000.0
MAX_RTF = 0.5                      # 부하 구간 배속이 이보다 높으면 느린 시뮬이라고 할 수 없음
CAMERA_OK = 1


def diag_events(lines):
    """C 로그의 'obs_rx_diag event {json}' 만 읽는다. 잘린 줄은 버린다."""
    out = []
    for ln in lines:
        _, mark, text = ln.partition('obs_rx_diag event ')
        if mark:
            try:
                out.append(json.loads(text))
            except ValueError:
                pass
    return out


def judge(arm, *, frames, start, slow_end, end, rtf, final, events):
    """
    반환 (종료 코드, 측정값, 사유). 0 기대대로, 1 기대와 다름, 2 비교가 성립하지 않음.

    frames [(단조 시각, source_status)], start~slow_end 는 느리게 한 구간, end 는 관찰 끝.
    final 은 마지막 mission_state, events 는 diag_events 결과.
    """
    ts = [f for f in frames if start <= f[0] <= end]
    gaps = [(a[0], b[0] - a[0]) for a, b in zip(ts, ts[1:])]
    lost = [e for e in events if e.get('kind') == 'mission_reason'
            and e.get('reason') == 'input_lost']
    slow = [e for e in events if e.get('to') == 'slow_receipt']
    want = DEMO_MS if arm == 'demo' else LIMIT_MS
    m = {'rtf_slow': rtf, 'frames': len(ts), 'not_ok': sum(f[1] != CAMERA_OK for f in ts),
         'gap_max_s': round(max((g for _, g in gaps), default=0.0), 3),
         'gaps_1_to_2s': sum(1 <= g < 2 and t <= slow_end for t, g in gaps),
         'slow_receipt_events': len(slow), 'phase': final.get('phase'),
         'reason': final.get('reason'), 'input_lost_event': lost[0] if lost else None}
    why = []
    limits = {e['receipt_limit_ms'] for e in events if e.get('receipt_limit_ms') is not None}
    if limits != {want}:
        why.append(f'C 가 쓴 수신 한도 {sorted(map(str, limits))} ≠ {want:g} ms')
    if m['not_ok']:
        why.append(f'B 상태가 OK 가 아닌 프레임 {m["not_ok"]}개 (수신 한도와 다른 원인)')
    if arm == 'demo':
        if rtf is None or rtf > MAX_RTF:
            why.append(f'시뮬이 느려지지 않음 (배속 {rtf})')
        if not m['gaps_1_to_2s'] or not slow:
            why.append('1~2 s 수신 간격이 생기지 않음')
        if any(g >= 2 for _, g in gaps):
            why.append('수신 간격이 2 s 이상 (멈추는 것이 맞는 경우)')
        if why:
            return 2, m, why
        if lost or final.get('phase') != 'receipt' or final.get('recovering') is not False:
            return 1, m, ['2 s 한도인데 수령 단계까지 가지 못함']
        return 0, m, []
    if why:
        return 2, m, why
    if not lost:
        if m['gaps_1_to_2s'] and final.get('phase') == 'receipt':
            return 1, m, ['1 s 를 넘는 간격이 있었는데 멈추지 않음']
        return 2, m, ['input_lost 가 나지 않음 (부하가 약했거나 다른 이유로 끝남)']
    e = lost[0]
    age, ros = e.get('age_ms'), e.get('age_ros_ms')
    if (e.get('receipt_cause') != 'no_receipt' or e.get('last_status') != 'CAMERA_OK'
            or age is None or ros is None or not LIMIT_MS <= age < DEMO_MS or ros >= LIMIT_MS):
        return 2, m, ['input_lost 의 원인이 1~2 s 수신 간격이라는 증거가 없음']
    return 0, m, []
