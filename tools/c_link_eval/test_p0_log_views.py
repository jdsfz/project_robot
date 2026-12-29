"""
Split logs of one trial case: llm.log, network.log, errors.log.

The text format is free: these checks use only marker strings, which log each line
carries, and line counts.
"""
import json

from p0_log_views import generate

VIEWS = ('llm.log', 'network.log', 'errors.log')


def decision(state, **change):
    """One published decision; state marks its reasons."""
    data = dict(internet_ok=True, cctv_ok=True, link_ok=True, api='proceed',
                local='proceed', action='proceed', api_reason=f'api-{state}',
                local_reason=f'local-{state}', reason=f'policy-{state}',
                model='simulated', local_backend='rule')
    data.update(change)
    return data


FIRST = decision('first')
LOST = decision('lost', internet_ok=False, api='unavailable', local='return_base',
                action='return_base')
BACK = decision('back')


def make(path, decisions, mission=()):
    """Write a case folder; each decision is one sample with its own time."""
    path.mkdir()
    rows = [dict(event='ready' if i == 0 else 'sample', mono=100.0 + i, sim=10.0 + i,
                 phase='moving', mid='m1', decision=d) for i, d in enumerate(decisions)]
    (path / 'events.jsonl').write_text(
        ''.join(json.dumps(r) + '\n' for r in rows), encoding='utf-8')
    (path / 'mission.log').write_text(''.join(x + '\n' for x in mission), encoding='utf-8')
    return path


def views(path):
    generate(path)
    return {name: (path / name).read_text(encoding='utf-8') for name in VIEWS}


def test_every_decision_transition_reaches_the_llm_log(tmp_path):
    text = views(make(tmp_path / 'case', [{}, FIRST, LOST, BACK]))['llm.log']
    found = [min((text.find(f'{side}-{state}') for side in ('api', 'local', 'policy')
                  if f'{side}-{state}' in text), default=-1)
             for state in ('first', 'lost', 'back')]
    assert -1 not in found and found == sorted(found), text


def test_repeated_samples_add_no_lines(tmp_path):
    once = views(make(tmp_path / 'once', [FIRST, LOST, BACK]))
    repeated = views(make(tmp_path / 'repeated', [FIRST] * 5 + [LOST] * 5 + [BACK] * 5))
    for name in ('llm.log', 'network.log'):
        assert len(repeated[name].splitlines()) == len(once[name].splitlines()), name


def test_network_log_records_loss_and_recovery(tmp_path):
    steady = views(make(tmp_path / 'steady', [FIRST, BACK]))['network.log']
    lost = views(make(tmp_path / 'lost', [FIRST, LOST]))['network.log']
    back = views(make(tmp_path / 'back', [FIRST, LOST, BACK]))['network.log']
    assert len(steady.splitlines()) < len(lost.splitlines()) < len(back.splitlines())


def test_errors_log_keeps_only_mission_warnings_and_errors(tmp_path):
    lines = ['[INFO] [1.0] [mission_node]: keep-out-info',
             '[WARN] [2.0] [mission_node]: keep-warn',
             '[ERROR] [3.0] [mission_node]: keep-error',
             '[INFO] [4.0] [mission_node]: keep-out-mentions WARN and ERROR']
    text = views(make(tmp_path / 'case', [FIRST], lines))['errors.log']
    assert 'keep-warn' in text and 'keep-error' in text
    assert text.index('keep-warn') < text.index('keep-error')
    assert 'keep-out' not in text


def test_quiet_case_still_writes_all_views_and_keeps_its_inputs(tmp_path):
    path = make(tmp_path / 'case', [FIRST], ['[INFO] [1.0] [mission_node]: quiet'])
    before = [(path / n).read_bytes() for n in ('events.jsonl', 'mission.log')]
    first = views(path)
    assert not first['errors.log'].strip() or 'quiet' not in first['errors.log']
    assert views(path) == first          # run again: rewritten, not appended
    assert [(path / n).read_bytes() for n in ('events.jsonl', 'mission.log')] == before
