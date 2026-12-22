"""
임무 통계 (C 임무 DB 읽기 전용, ROS 불필요). 작업 20, D-14.

읽기 규칙은 작업 18의 mission_history를 그대로 쓴다(open_readonly, 부분 실패, 잠김 포기). 새 연결 규칙이 없고
쓰기 문장도 없다. 임무마다 마지막 snapshot으로 분류해 센다. 이력 목록(list_missions)과 같은 읽기 함수를
거치므로 같은 DB의 같은 임무는 단계·결과·사유가 같다 (DAT-01).

분류 (C 코드 fixed_mission.py 기준, C 스키마 미문서)
  끝남      phase가 CLOSED(completed·unreceived·cancelled·rejected)
  잠김      끝나지 않았고 recovering이 참이거나 phase가 failed (복구 잠금: 운영자가 풀어야 끝남)
  진행 중   그 밖
  failed는 CLOSED에 없다: 복귀 실패 뒤 복구 잠금(return_failed)이며 close_on_site로 닫으면 cancelled가 된다.

성공률 = completed ÷ 끝난 임무. 진행 중·잠김은 분모에서 뺀다. 끝난 임무가 0이면 계산하지 않는다(None).
unreceived(미수령 복귀)는 임무 서버에 성공 정의가 없어 성공에 넣지 않고 따로 센다.
목표 성공률·합격선은 팀 합의(OPEN-08) 전이라 판정하지 않고 받은 값만 센다.

실행·환경 구분: 임무 서버 DB에 그런 열이 없으므로 한 DB를 한 묶음으로 센다. 파일 이름·경로·시각으로 환경을
추정하지 않는다. 여러 DB를 구분하려면 DB 파일 경로를 여러 개 주고 각각 따로 센다.
"""
import json

from robot_console import mission_history as mh

# fixed_mission.py CLOSED (임무 서버 코드 기준 복사, 임무 서버 스키마 미문서)
CLOSED = ('completed', 'unreceived', 'cancelled', 'rejected')
SUCCESS = 'completed'
OUTCOME_ENDED, OUTCOME_LOCKED, OUTCOME_OPEN = 'ended', 'locked', 'open'

GROUPING_NOTE = ('실행·환경(모의·시뮬레이터·실물) 구분 없음: 임무 서버가 실행·환경을 기록하지 않아 '
                 'DB 하나를 한 묶음으로 셉니다 (임무 서버에 요청 중). 구분하려면 DB를 따로 지정하세요.')
RATE_NOTE = ('성공률 = 완료(completed) ÷ 끝난 임무. 진행 중·잠김은 분모에 넣지 않고, 미수령(unreceived)은 '
             '성공에 넣지 않고 따로 셉니다 (임무 서버에 성공 정의 없음). 목표·합격선은 정하지 않았습니다.')


def text_of(value):
    """사유·단계 값을 세기 위한 글자로. 문자열은 그대로, 그 밖은 JSON 글자 (받은 값을 바꾸지 않음)."""
    if isinstance(value, str):
        return value
    return json.dumps(value, ensure_ascii=False, sort_keys=True)


def classify(data):
    """마지막 snapshot dict를 (outcome, 단계 글자)로. 모르는 phase도 받은 글자 그대로."""
    phase = data.get('phase')
    if phase in CLOSED:
        return OUTCOME_ENDED, phase
    if data.get('recovering') is True or phase == 'failed':
        return OUTCOME_LOCKED, text_of(phase)
    return OUTCOME_OPEN, text_of(phase)


def _bump(table, key, n=1):
    table[key] = table.get(key, 0) + n


def stats_of(path):
    """DB 하나의 통계. 읽을 수 없으면 상태 문구가 든 응답(작업 18과 같은 규칙)."""
    out = mh.base_result(path)
    db = None
    try:
        db = mh.open_readonly(path)
        part, rows = mh._event_rows(db)
    except mh.HistoryError as e:
        return mh.failure(path, e)
    finally:
        if db is not None:
            db.close()
    out['events'] = part
    out['grouping_note'] = GROUPING_NOTE
    out['rate_note'] = RATE_NOTE
    last, seen, order, broken = {}, {}, [], 0
    for _seq, _event, data, _why in rows:
        mid = mh._mid_of(data)
        if mid is None:
            broken += 1
            continue
        if mid not in last:
            order.append(mid)
            seen[mid] = []
        last[mid] = data
        reason = data.get('reason')
        if reason not in (None, '') and text_of(reason) not in seen[mid]:
            seen[mid].append(text_of(reason))
    missions, results = [], {}
    counts = {OUTCOME_ENDED: 0, OUTCOME_LOCKED: 0, OUTCOME_OPEN: 0}
    final_reasons, seen_reasons = {}, {}
    for mid in order:
        data = last[mid]
        outcome, phase = classify(data)
        counts[outcome] += 1
        if outcome == OUTCOME_ENDED:
            _bump(results, phase)
        reason = data.get('reason')
        missions.append({'mid': mid, 'phase': data.get('phase'), 'result': data.get('result'),
                         'reason': reason, 'outcome': outcome})
        if phase != SUCCESS:
            # 완료가 아닌 임무의 마지막 사유 (빈 값이면 단계)
            _bump(final_reasons, text_of(reason) if reason not in (None, '') else phase)
        for r in seen[mid]:
            entry = seen_reasons.setdefault(r, {'missions': 0, 'completed': 0})
            entry['missions'] += 1
            entry['completed'] += phase == SUCCESS
    ended = counts[OUTCOME_ENDED]
    out.update({
        'total': len(order), 'ended': ended, 'locked': counts[OUTCOME_LOCKED],
        'open': counts[OUTCOME_OPEN], 'results': results,
        'completed': results.get(SUCCESS, 0), 'unreceived': results.get('unreceived', 0),
        'success_rate': (results.get(SUCCESS, 0) / ended) if ended else None,
        'final_reasons': final_reasons, 'seen_reasons': seen_reasons,
        'missions': missions[-mh.MAX_LIMIT:][::-1], 'unreadable_rows': broken})
    return out


def stats_all(paths):
    """설정된 DB마다 따로 센다. 경로가 하나도 없으면 꺼짐 응답."""
    paths = list(dict.fromkeys(p for p in paths if p))
    if not paths:
        return mh.failure('', mh.HistoryError('disabled'))
    out = mh.base_result(', '.join(paths))
    out['databases'] = [stats_of(p) for p in paths]
    return out
