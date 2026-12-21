from raspbot_bringup.estop_key import CONFIRM, on_key


def test_e_and_space_turn_on_from_any_state():
    for state in (None, False, True):
        for key in ('e', 'E', ' '):
            assert on_key(state, False, key)[:4] == (True, False, True, False)


def test_release_needs_y_confirm():
    state, confirming, out, quit_, text = on_key(True, False, 'r')
    assert (state, confirming, out, quit_, text) == (True, True, None, False, CONFIRM)
    assert on_key(True, True, 'y')[:4] == (False, False, False, False)


def test_other_key_cancels_release():
    for key in ('n', 'r', 'e', 'q', ' '):
        assert on_key(True, True, key)[:4] == (True, False, None, False)


def test_quit_sends_nothing_and_keeps_state():
    for state in (None, False, True):
        assert on_key(state, False, 'q')[:4] == (state, False, None, True)


def test_unknown_key_does_nothing():
    assert on_key(True, False, 'x')[:4] == (True, False, None, False)
    assert on_key(None, False, 'y')[:4] == (None, False, None, False)
