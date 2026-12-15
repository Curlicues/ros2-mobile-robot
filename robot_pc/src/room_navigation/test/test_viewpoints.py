"""Static room planning with artificial maps."""
from math import pi

import numpy as np
import pytest

from room_navigation.viewpoints import plan_views


@pytest.mark.parametrize('wall', [-1, 100])
def test_unreachable_side_and_rotated_origin(wall):
    grid = np.zeros((60, 120), dtype=np.int8)
    grid[:, 60] = wall
    views = plan_views(grid, .05, (4, -2, pi/2),
                       [[4, -2], [4, 4], [1, 4], [1, -2]], [3, -1, 0])
    assert len(views) > 1
    assert (views[0].x, views[0].y) == pytest.approx((3, -1))
    for view in views:
        assert 1.19 < view.x < 3.81
        assert -1.81 < view.y < .81


def test_blocked_arrival():
    grid = np.zeros((60, 60), dtype=np.int8)
    grid[20, 21] = 100
    assert not plan_views(grid, .05, (0, 0, 0),
                          [[0, 0], [3, 0], [3, 3], [0, 3]], [1, 1, 0])


@pytest.mark.parametrize('width, crosses', [(20, True), (13, False)])
def test_straight_passage_between_turning_areas(width, crosses):
    grid = np.zeros((100, 220), dtype=np.int8)
    grid[:, 80:140] = 100
    grid[40:40+width, 80:140] = 0
    boundary = [[0, 0], [4.4, 0], [4.4, 2], [0, 2]]
    views = plan_views(grid, .02, (0, 0, 0), boundary, [.8, 1, 0])
    assert any(view.x > 2.8 for view in views) == crosses
    assert all(view.x < 1.6 or view.x > 2.8 for view in views)
