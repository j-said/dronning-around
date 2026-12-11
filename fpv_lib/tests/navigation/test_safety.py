import math

import numpy as np
import pytest

from fpv.navigation.safety import Guard, Scan

ANGLES = np.linspace(-math.pi, math.pi, 8, endpoint=False)
GUARD = Guard(critical_distance=0.4, reaction_time=0.4, deceleration=1.0)


def scan(ranges: list[float]) -> Scan:
    return Scan(np.array(ranges), ANGLES, 0.08, 10.0)


def test_nearest_ignores_invalid_ranges():
    assert scan([5, 0.01, math.inf, 3, 12, 4, 6, 7]).nearest() == 3
    assert scan([math.inf] * 8).nearest() is None


def test_trigger_range_adds_the_braking_distance():
    assert GUARD.trigger_range(0.0) == pytest.approx(0.4)
    assert GUARD.trigger_range(0.5) == pytest.approx(0.4 + 0.2 + 0.125)


def test_obstacle_ahead_only_in_the_direction_of_motion():
    # beam 4 points along +x (angle 0), beam 0 backwards (angle -pi)
    ranges = scan([0.3, 9, 9, 9, 0.7, 9, 9, 9])

    assert GUARD.obstacle_ahead(ranges, 0.0, 0.5) == pytest.approx(0.7)
    assert GUARD.obstacle_ahead(ranges, 0.0, 0.0) is None
    assert GUARD.obstacle_ahead(ranges, math.pi / 2, 0.5) is None
    assert GUARD.obstacle_ahead(ranges, 3.0, 0.0) == pytest.approx(0.3)
