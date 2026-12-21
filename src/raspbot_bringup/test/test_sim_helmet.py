import math

from raspbot_bringup.sim_helmet import LIFT, rb, tray_pose


def test_tray_pose_follows_robot_heading():
    x, y, z, yaw = tray_pose((1.0, 2.0, 0.0, math.pi / 2))   # 로봇이 +y 를 봄 → 받침판(뒤쪽)은 -y 쪽
    assert math.isclose(x, 1.0, abs_tol=1e-9)
    assert math.isclose(y, 2.0 + rb.TRAY['x'])
    assert math.isclose(z, rb.TRAY['z'] + LIFT)
    assert yaw == math.pi / 2
