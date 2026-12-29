"""No ROS needed. Synthetic observations match the launch's timestamp convention."""
import math

import pytest

import p2_geometry as geo


ORIGIN = (-4.201, -3.868, 0)
MAP = dict(origin=ORIGIN, resolution=0.05)
PUBLISHERS = {'sim_truth_localizer'}


def test_rotation_and_grid_origin():
    assert geo.transform((1, 2, math.pi / 2), (1, 0)) == pytest.approx((1, 3))
    assert geo.grid((1, 3), (1, 2, math.pi / 2), 0.05) == pytest.approx((20, 0))


def test_offline_errors_independent_and_changed_base_decision():
    sample = dict(odom_ns=10, tf_ns=10 + geo.LEAD_NS, odom_xy=(0.4, 0),
                  map_odom=(*geo.BASE, 0))
    r = geo.replay(sample, ORIGIN, 0.05)
    assert r['at_base'] and not r['biased_at_base']
    assert r['odom_effect_m'] == pytest.approx(0.3)
    assert r['origin_effect_cells'] == pytest.approx(6)
    assert r['delayed_margin_ms'] == -250 and not r['delayed_tf_covers_query']


def test_exact_pairing_and_peak():
    odom = {1: (0, 0), 2: (0.4, 0), 3: (0, 0)}
    transforms = {2 + geo.LEAD_NS: (-1.7, 2.9, 0), 1 + geo.LEAD_NS: (*geo.BASE, 0)}
    r = geo.summarize(odom, transforms, MAP, PUBLISHERS)
    assert r['passed'] and r['matched'] == 2
    assert r['peak']['sample']['odom_ns'] == 2
    assert r['peak']['result']['fixed_difference_m'] == pytest.approx(0.1)
    assert r['at_base_disagreements'] == 1


def test_missing_or_misaligned_evidence():
    odom = {1: (0, 0), 2: (0, 0)}
    transforms = {i + geo.LEAD_NS: (*geo.BASE, 0) for i in odom}
    assert not geo.summarize(odom, transforms, MAP, set())['passed']
    assert not geo.summarize(odom, transforms, {}, PUBLISHERS)['passed']
    assert not geo.summarize(odom, {1: (*geo.BASE, 0)}, MAP, PUBLISHERS)['passed']
    with pytest.raises(ValueError):
        geo.summarize(odom, transforms, dict(MAP, resolution=0), PUBLISHERS)
