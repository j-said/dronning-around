import math

import numpy as np
import pytest

from course.support.world import Box

WALL = Box(x=1.0, y=2.0, yaw=math.pi / 2, size_x=4.0, size_y=0.2)


def test_distance_is_zero_inside_and_measured_from_the_surface():
    assert WALL.distance(np.array(1.0), np.array(3.9)) == 0
    assert WALL.distance(np.array(1.6), np.array(2.0)) == pytest.approx(0.5)
    assert WALL.distance(np.array(1.0), np.array(5.0)) == pytest.approx(1.0)


def test_outline_lies_on_the_surface():
    points = WALL.outline(0.05)

    assert len(points) == pytest.approx(2 * (4.0 + 0.2) / 0.05, abs=4)
    for x, y in points:
        assert WALL.distance(np.array(x), np.array(y)) == pytest.approx(0, abs=1e-9)
    assert max(y for _, y in points) == pytest.approx(4.0)
