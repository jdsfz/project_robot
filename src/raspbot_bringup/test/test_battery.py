from raspbot_bringup.battery_sim import BatterySim, step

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


def test_drains_by_simulation_time_with_tf_clock():
    """PC 가 바빠 시뮬이 느려져도 같은 거리에 같은 만큼 닳는다 (12-29)."""
    from geometry_msgs.msg import TransformStamped
    import rclpy
    rclpy.init()
    try:
        node = BatterySim()
        node.tf_clock, node.moving = True, True
        t = TransformStamped()
        node.pose = lambda: None
        node.tick()
        assert node.percent == 100.0            # 위치가 오기 전에는 안 닳음
        node.pose = lambda: t
        for sec, want in ((100, 100.0), (160, 97.0), (160, 97.0), (220, 94.0)):
            t.header.stamp.sec = sec
            node.tick()
            assert abs(node.percent - want) < 1e-6
        node.destroy_node()
    finally:
        rclpy.shutdown()
