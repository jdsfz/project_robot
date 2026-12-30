from mission_advice import decision


def test_no_substitute_for_missing_mission_decision():
    for state in (None, {}, {'env': 'gazebo', 'phase': 'idle'},
                  {'env': 'real', 'onboard_decision': {'action': 'hold'}},
                  {'env': 'gazebo', 'onboard_decision': None},
                  {'env': 'gazebo', 'storage_failure': True, 'onboard_decision': {'action': 'hold'}}):
        assert decision(state) is None


def test_keep_decision_context_across_phase_change():
    event = dict(mission_id='M', phase='pending', action='hold', api='hold',
                 local='unavailable', internet_ok=True, cctv_ok=True)
    state = dict(env='gazebo', phase='moving', onboard_decision=dict(event, extra='ignored'))
    assert decision(state) == event
