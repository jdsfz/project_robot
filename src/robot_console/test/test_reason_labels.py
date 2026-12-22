"""사유 코드 화면 문구 시험 (작업 22): 8.7절·임무 서버 코드의 사유 문구와 이력·통계 화면 적용."""
import json
import pathlib
import re
import shutil
import subprocess

import pytest

from robot_console import console_state
from robot_console.console_state import (
    all_reason_labels, EXTRA_REASON_LABELS, reason_label, REASON_LABELS)

ROOT = pathlib.Path(__file__).resolve().parents[1]
HTML = ROOT / 'web' / 'index.html'
PART = re.compile(r'(?<![A-Za-z0-9_\-.#$/])[ABCD](?![A-Za-z0-9_\-])')

# 출처: docs/interfaces/ros_interfaces.md 8.7절 표의 코드 열 (12-22 기준). 표 안의 요청 종류·필드 이름은 코드가
# 아니므로 EXCLUDED에 둔다.
DOC_CODES = (
    'target confirmed_state no_frame no_valid_candidate ambiguous_target old_frame '
    'old_observation '
    'conflicting_frame duplicate_observation confirmation source source_lost source_changed '
    'no_heartbeat robot_ready robot_session robot_state_stale robot_state_lost '
    'robot_session_changed stop_evidence robot_not_ready robot_moving load sensors '
    'battery_unknown '
    'battery_low battery_floor_unset handover_point handover_point_changed map_version '
    'map_version_changed map_changed config_version config_changed delivery_mode '
    'response_timeout_unset stop_timeout_unset frame_timeout_unset follow_unset robot_position '
    'no_direction in_hazard_zone outside_drivable invalid_area auto_off default_off operator_off '
    'restart redispatch_limit_unset redispatch_time_unknown redispatch_wait '
    'redispatch_old_observation cooldown_wait cooldown_unset already_on recovery_lock '
    'd_disconnected hold_mismatch target_changed target_lost target_expired input_lost '
    'input_invalid position_invalid goal_rejected goal_aborted goal_canceled return_failed '
    'receipt_timeout operator_cancel active_mission clock_reversed clock_unset storage_failure '
    'no_open_mission not_receipt refused_by_controller').split()
DOC_CODES = tuple(DOC_CODES)
EXCLUDED = {'approve', 'auto_on', 'hold_id'}     # 8.7절 글에 나오는 요청 종류·필드 이름

# 출처: 임무 서버 src/robot_mission/robot_mission 코드가 사유로 내는 문자열 중 8.7절 표에 없는 것
# (fixed_mission.py 824·787·1122 줄, d_link.py 등)
CODE_ONLY = ('abort_retry_used', 'mission_id', 'inputs', 'not_locked', 'result_pending',
             'cancel_required', 'not_waiting', 'operator_required', 'duplicate_request',
             'estop', 'estop_return', 'estop_active', 'estop_unknown', 'mission_mismatch',
             'not_implemented', 'shutting_down', 'outcome_unknown')


def test_every_doc_and_code_reason_has_a_korean_label():
    labels = all_reason_labels()
    codes = DOC_CODES + CODE_ONLY
    missing = [c for c in codes if c not in labels]
    assert missing == []
    same = [c for c in codes if labels[c] == c]
    assert same == []
    assert all(isinstance(t, str) and t.strip() for t in labels.values())


def test_doc_section_codes_are_all_covered_or_excluded():
    """문서 8.7절의 백틱 코드가 시험의 목록과 어긋나면(문서가 바뀌면) 알린다."""
    doc = ROOT.parents[1] / 'docs' / 'interfaces' / 'ros_interfaces.md'
    if not doc.exists():
        pytest.skip('인터페이스 문서가 없음')
    text = doc.read_text('utf-8')
    section = text[text.index('### 8.7'):text.index('### 8.8')]
    tokens = set(re.findall(r'`([a-z][a-z0-9_]*)`', section)) - EXCLUDED
    assert tokens - set(DOC_CODES) == set()
    assert set(DOC_CODES) - tokens == set()


def test_old_table_untouched_and_extra_table_disjoint():
    assert set(REASON_LABELS) & set(EXTRA_REASON_LABELS) == set()
    assert REASON_LABELS['robot_moving'] == '로봇이 움직이는 중 — 멈춘 뒤 다시 요청'
    assert all_reason_labels()['robot_moving'] == REASON_LABELS['robot_moving']


def test_no_part_names_in_new_labels():
    bad = [(c, t) for c, t in all_reason_labels().items() if PART.search(t)]
    assert bad == []
    assert '합격' not in ''.join(EXTRA_REASON_LABELS.values())


def test_reason_label_uses_extra_table_and_suffix_rule():
    assert reason_label('source_changed') == EXTRA_REASON_LABELS['source_changed']
    code = 'not_receipt phase=moving recovering=false'
    assert reason_label(code) == EXTRA_REASON_LABELS['not_receipt'] + f' ({code})'
    assert reason_label('totally_unknown') == 'totally_unknown'          # 모르는 코드는 그대로
    assert console_state.reasons_text(['restart', 'odd']) == (
        EXTRA_REASON_LABELS['restart'] + ', odd')


def test_state_serves_the_merged_table():
    """노드가 화면에 주는 표는 합친 표이다."""
    src = (ROOT / 'robot_console' / 'console_node.py').read_text('utf-8')
    assert 'reason_labels=all_reason_labels()' in src


@pytest.mark.skipif(shutil.which('node') is None, reason='node 없음')
def test_history_and_stats_screens_use_labels_and_keep_code_in_title():
    js = r"""
const src = require('fs').readFileSync(process.argv[1], 'utf8');
const labels = JSON.parse(process.argv[2]);
const pick = (name) => {
  const i = src.indexOf('function ' + name + '(');
  let d = 0, j = src.indexOf('{', i);
  for (let k = j; ; k++) {
    if (src[k] === '{') d++;
    if (src[k] === '}' && --d === 0) { j = k + 1; break; }
  }
  return src.slice(i, j);
};
const M = {'&': '&amp;', '<': '&lt;', '>': '&gt;', '"': '&quot;', "'": '&#39;'};
const esc = (v) => String(v ?? '').replace(/[&<>"']/g, (c) => M[c]);
const fv = (v) => (v === null || v === undefined || v === '') ? '—'
  : (typeof v === 'object' ? JSON.stringify(v) : String(v));
const ui = {s: {reason_labels: labels}};
eval(pick('reasonText') + pick('reasonCell') + pick('replyText') + pick('countRows'));
console.log(JSON.stringify({
  known: reasonCell('source_changed'),
  unknown: reasonCell('weird_code'),
  empty: reasonCell(''),
  obj: reasonCell({a: 1}),
  suffix: reasonCell('not_receipt phase=moving'),
  reply: replyText({accepted: false, reasons: ['active_mission', 'odd'], reason: 'zzz',
    detail: 'd'}),
  rows: countRows({estop: 2, source_lost: 1}, null, true),
  phaseRows: countRows({completed: 1}, {completed: '완료'}, false),
}));
"""
    out = json.loads(subprocess.run(
        ['node', '-e', js, str(HTML), json.dumps(all_reason_labels())],
        capture_output=True, text=True, check=True).stdout)
    assert EXTRA_REASON_LABELS['source_changed'] in out['known']
    assert 'title="source_changed"' in out['known']                 # 원래 코드는 title로 남김
    assert out['unknown'] == 'weird_code' and out['empty'] == '—'
    assert out['obj'] == '{&quot;a&quot;:1}'
    assert EXTRA_REASON_LABELS['not_receipt'] in out['suffix']      # 값이 붙은 코드는 앞 단어로 찾는다
    assert 'not_receipt phase=moving' in out['suffix']              # 원문도 남김
    assert EXTRA_REASON_LABELS['active_mission'] in out['reply'] and 'odd' in out['reply']
    assert 'zzz' not in out['reply']                                # reasons 목록이 있으면 reason은 안 씀
    assert REASON_LABELS['estop'] in out['rows']
    assert EXTRA_REASON_LABELS['source_lost'] in out['rows']
    assert '완료' in out['phaseRows'] and 'title=' not in out['phaseRows']   # 단계 표는 사유 변환 안 함


def test_page_uses_reason_cell_in_history_and_stats():
    page = HTML.read_text('utf-8')
    assert page.count('reasonCell(') >= 7
