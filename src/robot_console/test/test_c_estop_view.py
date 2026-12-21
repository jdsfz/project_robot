"""작업 14: C 비상 정지 사유 문구, C estop 판단 표시, estop_return 재개 안내."""
import json
import pathlib
import shutil
import subprocess

import pytest

from robot_console.console_state import (
    ESTOP_REFUSED_KINDS, reason_label, REASON_LABELS, reasons_text)

HTML = pathlib.Path(__file__).resolve().parents[1] / 'web' / 'index.html'

NEW = ('estop', 'estop_return', 'estop_active', 'estop_unknown')


def test_new_estop_reason_labels_exist_and_differ_from_code():
    for code in NEW:
        assert REASON_LABELS[code] and REASON_LABELS[code] != code
    assert '해제 뒤 재개' in REASON_LABELS['estop_return']
    assert '해제 뒤 다시 요청' in REASON_LABELS['estop_active']
    assert '로봇 상태 확인' in REASON_LABELS['estop_unknown']


def test_estop_codes_with_suffix_keep_original():
    text = reason_label('estop_active phase=OPERATOR_WAIT')
    assert text == REASON_LABELS['estop_active'] + ' (estop_active phase=OPERATOR_WAIT)'
    assert reasons_text(['estop_active']) == REASON_LABELS['estop_active']
    # 앞 단어가 비슷해도 다른 코드는 그대로
    assert reason_label('estopx') == 'estopx'


def test_old_labels_unchanged():
    assert REASON_LABELS['robot_moving'] == '로봇이 움직이는 중 — 멈춘 뒤 다시 요청'
    assert REASON_LABELS['evidence_required'] == '현장 확인 근거(운영자·확인 내용) 필요'


def test_refused_kinds_do_not_block_buttons_table():
    """C가 거부하는 종류 표 (버튼을 막는 표가 아니라 안내용)."""
    assert set(ESTOP_REFUSED_KINDS) == {'approve', 'auto_on', 'return_unreceived', 'resume'}


pytestmark_node = pytest.mark.skipif(shutil.which('node') is None, reason='node 없음')

JS = r"""
const src = require('fs').readFileSync(process.argv[1], 'utf8');
const pick = (name) => {
  const i = src.indexOf('function ' + name + '(');
  let d = 0, j = src.indexOf('{', i);
  for (let k = j; ; k++) {
    if (src[k] === '{') d++;
    if (src[k] === '}' && --d === 0) { j = k + 1; break; }
  }
  return src.slice(i, j);
};
const ui = {s: {reason_labels: {estop_active: '켜져 있음', estop: '멈춤'}}};
eval(pick('reasonText') + pick('cEstopView') + pick('resumeEstopNote'));
console.log(JSON.stringify({
  est: ['active', 'released', 'unknown', undefined, 'weird', 3, null].map(
    (e) => cEstopView({estop: e})),
  noMission: cEstopView(null),
  reasons: [reasonText('estop_active'), reasonText('estop_active phase=X'), reasonText('other'),
            reasonText(''), reasonText(undefined)],
  resume: [resumeEstopNote({reason: 'estop_return'}),
           resumeEstopNote({reason: 'estop_return phase=x'}),
           resumeEstopNote({reason: 'estop'}), resumeEstopNote({}), resumeEstopNote(null)],
}));
"""


def _run():
    r = subprocess.run(['node', '-e', JS, str(HTML)], capture_output=True, text=True, timeout=20)
    assert r.returncode == 0, r.stderr
    return json.loads(r.stdout)


@pytestmark_node
def test_c_estop_view_four_kinds():
    o = _run()
    texts = [e['text'] for e in o['est']]
    assert texts[0] == '켜짐' and texts[1] == '풀림' and texts[2].startswith('모름')
    assert texts[3:] == ['제공 안 됨'] * 4              # 없음·이상값은 지어내지 않음
    assert o['est'][0]['cls'] == 'bad-t' and o['est'][3]['cls'] == 'off-t'
    assert o['noMission']['text'] == '제공 안 됨'


@pytestmark_node
def test_reason_text_uses_server_table_with_suffix_and_fallback():
    r = _run()['reasons']
    assert r[0] == '켜져 있음'
    assert r[1] == '켜져 있음 (estop_active phase=X)'
    assert r[2] == 'other' and r[3] == '' and r[4] == ''


@pytestmark_node
def test_resume_note_only_for_estop_return():
    n = _run()['resume']
    assert '비상 정지를 해제한 뒤 재개' in n[0] and '새 복귀 목표' in n[0]
    assert '비상 정지를 해제한 뒤 재개' in n[1]
    assert n[2:] == ['', '', '']


def test_reasons_go_through_reason_text_in_page():
    """R2: 화면의 C 사유 표시 자리는 reasonText를 거친다 (원래 코드 그대로 쓰던 곳)."""
    html = HTML.read_text(encoding='utf-8')
    for piece in ('reasonText(mv.reason)', 'reasonText(mv.hold_reason)', 'reasonText(lock.reason)',
                  'reasonText(it.reason)', 'off.reasons.map(reasonText)',
                  'ms.value.auto_hold_reasons'):
        assert piece in html


@pytestmark_node
def test_page_script_parses(tmp_path):
    """화면 스크립트 전체가 문법 오류 없이 읽힌다 (const 중복 선언 같은 오류가 화면을 통째로 죽인다)."""
    import re
    html = HTML.read_text(encoding='utf-8')
    code = re.findall(r'<script>(.*?)</script>', html, re.S)[-1]
    f = tmp_path / 'page.js'
    f.write_text(code, encoding='utf-8')
    r = subprocess.run(['node', '--check', str(f)], capture_output=True, text=True, timeout=20)
    assert r.returncode == 0, r.stderr
