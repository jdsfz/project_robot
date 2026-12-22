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

실행·환경 구분 (스키마 버전 1, 인터페이스 문서 8.8절): 임무가 처음 기록된 행의 run_id로 runs 표에서 실행과
환경(env)을 찾아 환경별·실행별로 센다. run_id가 NULL이거나 runs에 없는 ID는 「환경 미상」이다. 버전 0 파일은 구분
정보가 없어 한 묶음이다. 파일 이름·경로·시각으로 환경을 추정하지 않는다. 여러 DB는 각각 따로 센다.
"""
import json

from robot_console import mission_history as mh

# fixed_mission.py CLOSED (임무 서버 코드 기준 복사, 임무 서버 스키마 미문서)
CLOSED = ('completed', 'unreceived', 'cancelled', 'rejected')
SUCCESS = 'completed'
OUTCOME_ENDED, OUTCOME_LOCKED, OUTCOME_OPEN = 'ended', 'locked', 'open'

GROUPING_NOTE_V0 = ('이 파일은 실행·환경을 기록하기 전 형식(버전 0)이라 구분할 수 없어 한 묶음으로 셉니다. '
                    '구분하려면 DB를 따로 지정하세요.')
GROUPING_NOTE_V1 = ('실행 표(runs)의 환경으로 나눕니다. 임무가 처음 기록된 실행 기준이며, 12-22 이전 기록처럼 '
                    '실행 정보가 없는 임무는 「환경 미상」입니다.')
UNKNOWN_ENV = '환경 미상'
GROUPING_NOTE = GROUPING_NOTE_V1   # 옛 이름 (시험·문서 호환)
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


def _runs(db):
    """실행 표(runs)를 {id: {env, wall_ms, config_version}}로 읽는다. 못 읽으면 ({'ok': False}, {})."""
    cols = mh.columns_of(db, 'runs')
    if not {'id', 'env'} <= cols:
        return {'ok': False, 'reason': '읽을 수 없음: runs 표(id, env 열)가 없음'}, {}
    sel = 'id,env,' + ('wall_ms' if 'wall_ms' in cols else 'NULL') + ',' + (
        'config_version' if 'config_version' in cols else 'NULL')
    part, rows = mh._section(db, f'SELECT {sel} FROM runs')
    return part, {r[0]: {'env': r[1], 'wall_ms': r[2], 'config_version': r[3]} for r in rows}


def _tally(entries):
    """
    임무 목록으로 수를 센다. entries = [(mid, 마지막 snapshot dict, 나온 사유 목록)].

    돌려주는 값: total·ended·open·locked·results·completed·unreceived·success_rate·final_reasons·
    seen_reasons. 전체와 환경·실행 묶음이 같은 규칙을 쓴다.
    """
    results = {}
    counts = {OUTCOME_ENDED: 0, OUTCOME_LOCKED: 0, OUTCOME_OPEN: 0}
    final_reasons, seen_reasons = {}, {}
    for _mid, data, seen in entries:
        outcome, phase = classify(data)
        counts[outcome] += 1
        if outcome == OUTCOME_ENDED:
            _bump(results, phase)
        reason = data.get('reason')
        if phase != SUCCESS:
            # 완료가 아닌 임무의 마지막 사유 (빈 값이면 단계)
            _bump(final_reasons, text_of(reason) if reason not in (None, '') else phase)
        for r in seen:
            entry = seen_reasons.setdefault(r, {'missions': 0, 'completed': 0})
            entry['missions'] += 1
            entry['completed'] += phase == SUCCESS
    ended = counts[OUTCOME_ENDED]
    return {'total': len(entries), 'ended': ended, 'locked': counts[OUTCOME_LOCKED],
            'open': counts[OUTCOME_OPEN], 'results': results,
            'completed': results.get(SUCCESS, 0), 'unreceived': results.get('unreceived', 0),
            'success_rate': (results.get(SUCCESS, 0) / ended) if ended else None,
            'final_reasons': final_reasons, 'seen_reasons': seen_reasons}


def stats_of(path):
    """DB 하나의 통계. 읽을 수 없으면 상태 문구가 든 응답(작업 18과 같은 규칙)."""
    out = mh.base_result(path)
    db = None
    try:
        db = mh.open_readonly(path)
        info = mh.schema_info(db)
        part, rows = mh._event_rows(db, info)
        rpart, runs = _runs(db) if info['has_runs'] else ({'ok': False, 'reason': ''}, {})
    except mh.HistoryError as e:
        return mh.failure(path, e)
    finally:
        if db is not None:
            db.close()
    out.update(schema_version=info['version'], schema_text=info['text'], events=part,
               rate_note=RATE_NOTE)
    last, seen, first_run, order, broken = {}, {}, {}, [], 0
    for row in rows:
        mid = mh._mid_of(row.data)
        if mid is None:
            broken += 1
            continue
        if mid not in last:
            order.append(mid)
            seen[mid] = []
            first_run[mid] = row.run_id    # 처음 기록된 행의 실행
        last[mid] = row.data
        reason = row.data.get('reason')
        if reason not in (None, '') and text_of(reason) not in seen[mid]:
            seen[mid].append(text_of(reason))
    entries = [(mid, last[mid], seen[mid]) for mid in order]
    out.update(_tally(entries))
    out['missions'] = [{'mid': m, 'phase': d.get('phase'), 'result': d.get('result'),
                        'reason': d.get('reason'), 'outcome': classify(d)[0],
                        'run_id': first_run[m]} for m, d, _ in entries][-mh.MAX_LIMIT:][::-1]
    out['unreadable_rows'] = broken
    grouped = bool(info['version']) and info['has_run'] and info['has_runs']
    out['grouping_note'] = GROUPING_NOTE_V1 if grouped else (
        GROUPING_NOTE_V0 if info['version'] == 0 else
        '실행·환경 구분 정보를 읽을 수 없어 한 묶음으로 셉니다. ' + info['text'])
    out['groups_status'] = {'ok': True} if grouped else {'ok': False, 'reason': ''}
    if grouped and not rpart['ok']:
        out['groups_status'] = rpart   # runs를 못 읽으면 모두 환경 미상
    out['by_env'], out['by_run'] = [], []
    if grouped:
        by_env, by_run = {}, {}
        for entry in entries:
            rid = first_run[entry[0]]
            run = runs.get(rid) if rid is not None else None
            env = run['env'] if run and run['env'] not in (None, '') else None
            env_key = text_of(env) if env is not None else UNKNOWN_ENV
            by_env.setdefault(env_key, []).append(entry)
            by_run.setdefault(rid if run else None, []).append(entry)
        out['by_env'] = [{'env': k, **_tally(v)} for k, v in sorted(by_env.items())]
        out['by_run'] = [
            {'run_id': k, 'env': (text_of(runs[k]['env']) if k is not None
                                  and runs[k]['env'] not in (None, '') else UNKNOWN_ENV),
             'wall_ms': runs[k]['wall_ms'] if k is not None else None,
             'config_version': runs[k]['config_version'] if k is not None else None,
             **_tally(v)} for k, v in sorted(by_run.items(), key=lambda kv: (
                 kv[0] is None, runs[kv[0]]['wall_ms'] if kv[0] is not None
                 and mh.ms_of(runs[kv[0]]['wall_ms']) is not None else 0, str(kv[0])))]
    return out


def stats_all(paths):
    """설정된 DB마다 따로 센다. 경로가 하나도 없으면 꺼짐 응답."""
    paths = list(dict.fromkeys(p for p in paths if p))
    if not paths:
        return mh.failure('', mh.HistoryError('disabled'))
    out = mh.base_result(', '.join(paths))
    out['databases'] = [stats_of(p) for p in paths]
    return out
