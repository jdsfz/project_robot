from raspbot_bringup.battery_sim import step

P = {'idle_drain_per_min': 0.5, 'move_drain_per_min': 3.0, 'charge_per_min': 20.0}


def test_moving_drains_faster():
    assert step(50.0, 1.0, True, False, P) == (47.0, False)
    assert step(50.0, 1.0, False, False, P) == (49.5, False)


def test_charges_only_when_stopped_at_dock():
    assert step(50.0, 1.0, False, True, P) == (70.0, True)
    assert step(50.0, 1.0, True, True, P) == (47.0, False)


def test_clamped():
    assert step(95.0, 1.0, False, True, P)[0] == 100.0
    assert step(1.0, 1.0, True, False, P)[0] == 0.0
