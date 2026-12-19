"""Dock evidence judgement (display part of T-C-20): no charging claim without evidence."""

from itertools import product

import pytest

from robot_mission.d_link import d_state
from robot_mission.dock_evidence import dock_of, judge, NOTHING

DOCK = (-2.0, -3.455, 0.2)
AT = {'fresh': True, 'charging': False, 'robot_xy': (-2.0, -3.4), 'moving': False,
      'dock': DOCK, 'simulated': True}


@pytest.mark.parametrize('change,arrival,charging', [
    ({}, 'arrived', 'unconfirmed'),
    ({'charging': True}, 'arrived', 'sim_charging'),
    ({'charging': None}, 'arrived', 'unconfirmed'),
    ({'charging': True, 'simulated': False}, 'arrived', 'unconfirmed'),
    ({'charging': True, 'robot_xy': (0.0, -3.2)}, 'not_arrived', 'sim_charging'),
    ({'moving': True}, 'not_arrived', 'unconfirmed'),
    ({'moving': None}, 'no_evidence', 'unconfirmed'),
    ({'robot_xy': None}, 'no_evidence', 'unconfirmed'),
    ({'dock': None}, 'unset', 'unconfirmed'),
    ({'fresh': False, 'charging': True}, 'no_evidence', 'no_evidence')])
def test_judgements_are_separate(change, arrival, charging):
    assert judge(**(AT | change)) == {
        'arrival': arrival, 'contact': 'not_provided_by_a', 'charging': charging}


def test_no_charging_claim_without_a_fresh_simulated_report():
    values = {'fresh': (True, False, None), 'charging': (True, False, None, 1, 'true'),
              'robot_xy': (None, (-2.0, -3.4), (0.0, 0.0)), 'moving': (True, False, None),
              'dock': (None, DOCK), 'simulated': (True, False)}
    for case in product(*values.values()):
        seen = dict(zip(values, case))
        claimed = judge(**seen)['charging'] == 'sim_charging'
        assert claimed == (seen['fresh'] is True and seen['charging'] is True
                           and seen['simulated'] is True), seen


def test_dock_settings():
    assert dock_of(None, None) == dock_of([], '') == (None, '')
    assert dock_of([1.0, 2], None) == (None, '')
    assert dock_of([1.0, 2], 0.2) == ((1.0, 2, 0.2), '')
    for point, radius in (([1.0], 0.2), ('x', 0.2), ([1.0, True], 0.2), ([1.0, 2.0], -1)):
        assert dock_of(point, radius)[0] is None and dock_of(point, radius)[1]


def test_link_state_never_claims_charging_by_default():
    out = d_state({}, sent_ms=1)
    assert {k: out[f'dock_{k}'] for k in NOTHING} == NOTHING
    out = d_state({'dock_arrival': 'arrived', 'dock_charging': 'sim_charging'}, sent_ms=1)
    assert out['dock_arrival'] == 'arrived' and out['dock_charging'] == 'sim_charging'
