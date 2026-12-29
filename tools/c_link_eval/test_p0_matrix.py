import pytest

import p0_matrix as matrix


def test_missing_rounds_fail_closed(tmp_path):
    result = matrix.matrix(tmp_path)
    assert result['passed'] == 0 and result['total'] == 20


@pytest.mark.parametrize('error', ['none', 'stale', 'foreign', 'second_fault', 'wrong_phase',
                                   'early', 'local'])
def test_matrix_needs_independent_evidence(tmp_path, monkeypatch, error):
    case = tmp_path / 'internet-moving'
    case.mkdir()
    (case / 'result').write_text('0')
    trigger = dict(event='internet=False', phase='receipt' if error == 'wrong_phase' else 'moving',
                   mono=1, sim=2, mid='one')
    loss = dict(event='interrupted', decision=dict(internet_ok=False, cctv_ok=error != 'second_fault'),
                mono=0 if error == 'early' else 3, mid='other' if error == 'foreign' else 'one', sim=3)
    home = dict(event='home', mid='one', mono=6, sim=5, odom_time=2 if error == 'stale' else 5.9,
                status_time=5.9, velocity_time=5.9, speed=0, v=0,
                decision=dict(local_requests=int(error == 'local')))
    monkeypatch.setattr(matrix, 'summarize',
                        lambda _: dict(passed=True, mission_id='one', evidence=[trigger, loss, home]))
    assert matrix.verify_case(case)['passed'] == (error == 'none')
