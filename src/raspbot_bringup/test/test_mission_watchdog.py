from raspbot_bringup.mission_watchdog import MissionWatch, NavStall, parse_beat


def test_parse_beat():
    assert parse_beat('abc 7') == ('abc', 7)
    assert parse_beat('abc') is None
    assert parse_beat('abc x') is None
    assert parse_beat('') is None


def test_no_signal_ever_does_nothing():
    w = MissionWatch(1.0)
    assert w.check(1000.0) is None
    assert w.state == 'never'


def test_timeout_fires_once_after_deadline():
    w = MissionWatch(1.0)
    w.beat('s1', 1, 10.0)
    assert w.check(11.0) is None  # 딱 시한까지는 살아 있음
    assert w.check(11.01) == 'timeout'
    assert w.check(20.0) is None
    assert w.state == 'lost'


def test_beats_keep_alive():
    w = MissionWatch(1.0)
    for i in range(10):
        w.beat('s1', i, 10.0 + i * 0.2)
        assert w.check(10.0 + i * 0.2 + 0.5) is None


def test_session_change_while_alive():
    w = MissionWatch(1.0)
    w.beat('s1', 1, 10.0)
    assert w.beat('s2', 1, 10.2) == 'session_changed'
    assert w.beat('s2', 2, 10.4) is None


def test_reconnect_after_lost_rearms_without_session_cancel():
    w = MissionWatch(1.0)
    w.beat('s1', 1, 10.0)
    assert w.check(12.0) == 'timeout'
    assert w.beat('s2', 1, 30.0) is None  # 이미 취소했으므로 세션 변경 취소는 다시 안 함
    assert w.state == 'ok'
    assert w.check(31.5) == 'timeout'


def test_two_c_alternating_cancels_every_switch():
    w = MissionWatch(1.0)
    w.beat('a', 1, 10.0)
    assert [w.beat(s, 2, 10.1 + k * 0.1) for k, s in enumerate('baba')] == ['session_changed'] * 4


def test_on_canceled_survives_failed_call():
    from types import SimpleNamespace
    from rclpy.task import Future
    from raspbot_bringup.mission_watchdog import MissionWatchdog
    logs = []
    log = SimpleNamespace(error=logs.append, warn=logs.append)
    me = SimpleNamespace(get_logger=lambda: log)
    f = Future()
    f.set_exception(RuntimeError('service gone'))
    MissionWatchdog.on_canceled(me, f)  # AttributeError 없이 오류 로그만
    g = Future()
    g.cancel()
    MissionWatchdog.on_canceled(me, g)
    assert len(logs) == 2 and all('취소 호출 실패' in m for m in logs)


def test_stall_feedback_keeps_alive():
    s = NavStall(1.0, 1.0)
    s.on_status(True, 0.0)
    for t in (0.5, 1.0, 1.5):
        s.on_feedback(t)
        assert s.check(t + 0.9, True) is None


def test_stall_when_feedback_stops_once():
    s = NavStall(1.0, 1.0)
    s.on_status(True, 0.0)
    s.on_feedback(0.5)
    assert s.check(1.5, True) is None  # 딱 시한까지는 살아 있음
    assert s.check(1.51, True).startswith('feedback')
    assert s.check(5.0, True) is None
    assert s.stalled


def test_stall_never_without_goal():
    s = NavStall(1.0, 1.0)
    assert s.check(100.0, False) is None
    s.on_status(False, 100.0)
    assert s.check(200.0, False) is None


def test_stall_when_cancel_unanswered():
    s = NavStall(1.0, 1.0)
    s.on_cancel_sent(10.0)
    s.on_cancel_sent(10.5)  # 다시 보내도 처음 보낸 시각으로 잼
    assert s.check(11.0, False) is None
    assert s.check(11.01, False).startswith('취소')
    s2 = NavStall(1.0, 1.0)
    s2.on_cancel_sent(10.0)
    s2.on_cancel_answered()
    assert s2.check(20.0, False) is None


def test_stall_recovers_only_when_no_goal():
    s = NavStall(1.0, 1.0)
    s.on_status(True, 0.0)
    assert s.check(1.1, True)
    s.on_feedback(2.0)  # 되살아나도 목표가 남아 있으면 풀지 않음
    assert s.check(2.1, True) is None and s.stalled
    s.on_status(False, 3.0)
    assert s.check(3.1, False) == 'recovered'
    assert not s.stalled
