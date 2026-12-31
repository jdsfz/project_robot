"""Offline only: local memory snapshot and synthetic samples. No ROS graph or device access."""
import math

import pytest

from sync_resources import check, snapshot

KEYS = ('available_mib', 'swap_used_mib', 'swap_total_mib')
# 여유 있는 기준 표본: 가용 16 GiB, 스왑 8 GiB 중 0 사용.
OK = dict(available_mib=16384, swap_used_mib=0, swap_total_mib=8192)


def sample(**change):
    return {**OK, **change}


def test_snapshot_has_numeric_keys():
    snap = snapshot()
    assert isinstance(snap, dict)
    for key in KEYS:
        value = snap[key]
        assert isinstance(value, (int, float)) and not isinstance(value, bool), key
        assert math.isfinite(value) and value >= 0, key
    assert snap['swap_used_mib'] <= snap['swap_total_mib']


def test_snapshot_is_repeatable_shape():
    first, second = snapshot(), snapshot()
    assert first is not second
    assert set(KEYS) <= set(first) and set(KEYS) <= set(second)
    assert first['swap_total_mib'] == second['swap_total_mib']


@pytest.mark.parametrize('change', [
    dict(),
    dict(available_mib=8192),                               # 가용 하한 경계(포함)
    dict(available_mib=8192.0),
    dict(swap_used_mib=2047),                               # 2048 미만, 25% 미만
    dict(swap_used_mib=2047.9),
    dict(swap_used_mib=511, swap_total_mib=1024),           # 50% 바로 아래
    dict(swap_used_mib=1023, swap_total_mib=2048),
    dict(swap_used_mib=0, swap_total_mib=0),                # 스왑 없음: 0/0 은 50% 로 보지 않음
    dict(available_mib=8192, swap_used_mib=2047, swap_total_mib=4096)])
def test_check_accepts(change):
    check(sample(**change))


@pytest.mark.parametrize('change', [
    dict(available_mib=8191),                               # 가용 < 8192
    dict(available_mib=8191.9),
    dict(available_mib=0),
    dict(swap_used_mib=2048),                               # 스왑 사용 >= 2048 (비율 25%)
    dict(swap_used_mib=2048, swap_total_mib=65536),         # 비율 3% 여도 절대값으로 거부
    dict(swap_used_mib=4096, swap_total_mib=65536),
    dict(swap_used_mib=512, swap_total_mib=1024),           # 정확히 50%
    dict(swap_used_mib=1024, swap_total_mib=2048),
    dict(swap_used_mib=1, swap_total_mib=2),
    dict(swap_used_mib=1024, swap_total_mib=1024),          # 100%
    dict(available_mib=8191, swap_used_mib=2048),           # 두 조건 동시
    dict(available_mib=65536, swap_used_mib=2048)])         # 가용이 커도 스왑으로 거부
def test_check_rejects(change):
    with pytest.raises(RuntimeError):
        check(sample(**change))


def test_check_does_not_change_sample():
    given = sample(swap_used_mib=100)
    before = dict(given)
    check(given)
    assert given == before
