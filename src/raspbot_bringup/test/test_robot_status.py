import math

from action_msgs.msg import GoalInfo, GoalStatus
from project_robot_interfaces.msg import RobotStatus

from raspbot_bringup.robot_status import battery_report, latest_goal, PoseFreshness


def goal(sec, status, byte):
    info = GoalInfo()
    info.stamp.sec = sec
    info.goal_id.uuid = [byte] * 16
    return GoalStatus(goal_info=info, status=status)


def test_no_goal_is_idle():
    assert latest_goal([]) == (RobotStatus.NAV_IDLE, '')


def test_newest_goal_wins():
    old = goal(1, GoalStatus.STATUS_SUCCEEDED, 1)
    new = goal(5, GoalStatus.STATUS_EXECUTING, 2)
    assert latest_goal([new, old]) == (RobotStatus.NAV_MOVING, '02' * 16)


def test_aborted_is_failed():
    assert latest_goal([goal(1, GoalStatus.STATUS_ABORTED, 3)])[0] == RobotStatus.NAV_FAILED


def test_pose_goes_stale_when_tf_stops():
    f = PoseFreshness(1.0)
    assert f.valid(100, 0.0)
    assert f.valid(200, 0.9)
    assert f.valid(200, 1.5)        # 0.9 s 에 마지막으로 바뀜
    assert not f.valid(200, 2.0)
    assert f.valid(300, 2.1)        # 다시 들어오면 살아남


def test_timers_ignore_wall_clock_jumps():
    """C-A8 #5: 벽시계가 뒤로 가도 5 Hz 상태·1 Hz 배터리가 끊기지 않게 단조 시계 타이머."""
    import rclpy
    from rclpy.clock import ClockType

    from raspbot_bringup.battery_sim import BatterySim
    from raspbot_bringup.robot_status import RobotStatusNode
    rclpy.init()
    try:
        for node in (RobotStatusNode(), BatterySim()):
            assert [t.clock.clock_type for t in node.timers] == [ClockType.STEADY_TIME]
            node.destroy_node()
    finally:
        rclpy.shutdown()


def test_canceling_is_still_moving():
    """C-A1 #4: 취소 처리 중은 아직 서지 않았으니 CANCELED가 아니다."""
    assert latest_goal([goal(1, GoalStatus.STATUS_CANCELING, 4)])[0] == RobotStatus.NAV_MOVING
    assert latest_goal([goal(1, GoalStatus.STATUS_CANCELED, 4)])[0] == RobotStatus.NAV_CANCELED


def test_battery_unknown_when_stale():
    """C-A6 #4: 배터리 노드가 끊기면 마지막 값을 계속 내지 않는다."""
    p, c = battery_report(None, 0.0, 3.0)
    assert math.isnan(p) and c is False
    assert battery_report((10.0, 80.0, True), 13.0, 3.0) == (80.0, True)
    p, c = battery_report((10.0, 80.0, True), 13.1, 3.0)
    assert math.isnan(p) and c is False
