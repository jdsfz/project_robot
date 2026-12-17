import numpy as np

from raspbot_bringup.add_zones import paint


def test_zone_lands_in_right_cells():
    img = np.full((40, 40), 254, np.uint8)        # 2 m x 2 m, 원점 (-1, -1)
    paint(img, [-1.0, -1.0], 0.05, [(0.5, 0.0, 0.0, 0.4, 0.2)])
    assert img[20, 30] == 0                        # (0.525, -0.025) 막 안
    assert img[20, 10] == 254                      # (-0.475, -0.025) 막 밖
