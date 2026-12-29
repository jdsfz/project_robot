import pytest

from p2_fixed_report import position


def test_stationary_difference_is_not_arrival_error():
    row = dict(sim=1, x=-1.5, y=2.9, speed=0, turn=0, v=0, w=0, mono=10, valid=True,
               odom_time=10, velocity_time=10, status_time=10, truth=[-1.502, 2.9, 9.99])
    assert position(row)['difference_m'] == .002
    assert position(row)['distance_to_base_m'] == .098
    for change in (dict(truth=[0, 0, 9]), dict(odom_time=7), dict(v=.03), dict(valid=False)):
        with pytest.raises(ValueError):
            position(dict(row, **change))
