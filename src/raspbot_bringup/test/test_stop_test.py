from raspbot_bringup.stop_test import stop_delay


def test_stop_delay():
    samples = [(0.9, 0.2), (1.2, 0.2), (1.55, 0.0), (1.6, 0.0)]
    assert abs(stop_delay(1.0, samples) - 0.55) < 1e-9
    assert stop_delay(1.0, samples[:2]) is None  # 끝내 0 이 안 되면 실패로 보고
    assert stop_delay(1.0, [(0.5, 0.0), (1.1, 0.2)]) is None  # 끊기 전 0 은 세지 않음
