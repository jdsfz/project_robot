"""다른 로봇·사람을 칠한 지도 시험."""
from pathlib import Path
import runpy

from project_robot_interfaces.msg import RobotStatus
from raspbot_bringup.fleet_obstacles import FleetObstacles, paint, ROBOT_R, STUCK_R
import rclpy
import yaml

LAUNCH = Path(__file__).parents[1] / 'launch' / 'two_robots_gazebo.launch.py'


def test_paint_marks_only_inside_the_disc():
    grid = paint((40, 60), (-1.0, -2.0), 0.05, [(0.5, -1.5, 0.14)])
    assert grid[10, 30] == 100                  # 행 = y, 열 = x
    assert grid[10, 34] == 0 and grid[14, 30] == 0
    assert 15 < (grid == 100).sum() < 35        # 원 넓이 / 칸 넓이 = 24.6
    assert not paint((40, 60), (-1.0, -2.0), 0.05, []).any()


def test_fleet_layer_does_not_erase_the_racks(tmp_path):
    out = runpy.run_path(str(LAUNCH))['nav2_params']('r1', tmp_path)
    params = yaml.safe_load(Path(out).read_text())
    for costmap in ('local_costmap', 'global_costmap'):
        p = params[costmap][costmap]['ros__parameters']
        assert 'fleet_layer' in p['plugins']
        assert p['use_maximum'] is True         # StaticLayer 는 노드 값만 읽음 (층 안의 값은 무시)


def test_stopped_robot_closes_the_aisle():
    rclpy.init()
    try:
        node = FleetObstacles()
        m = RobotStatus(pose_valid=True)
        node.on_status('r1', m)
        assert node.poses['r1'][2] == ROBOT_R
        m.stop_reason = RobotStatus.STOP_ESTOP
        node.on_status('r1', m)
        assert node.poses['r1'][2] == STUCK_R
        node.destroy_node()
    finally:
        rclpy.shutdown()
