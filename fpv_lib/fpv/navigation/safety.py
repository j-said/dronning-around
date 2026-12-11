"""LiDAR checks independent of the map: nearest obstacle and obstacle ahead."""

import math
from dataclasses import dataclass

import numpy as np
import numpy.typing as npt

type Floats = npt.NDArray[np.float64]


@dataclass(frozen=True, eq=False)
class Scan:
    ranges: Floats
    angles: Floats
    """beam directions in the body frame, rad"""
    range_min: float
    range_max: float

    def valid(self) -> npt.NDArray[np.bool_]:
        return (
            np.isfinite(self.ranges)
            & (self.ranges >= self.range_min)
            & (self.ranges <= self.range_max)
        )

    def nearest(self) -> float | None:
        """Smallest valid range, m."""
        valid = self.ranges[self.valid()]
        return float(valid.min()) if valid.size else None

    def nearest_within(self, heading: float, half_angle: float) -> float | None:
        """Smallest valid range within half_angle of heading (body frame, rad)."""
        off = np.abs(np.remainder(self.angles - heading + math.pi, math.tau) - math.pi)
        ranges = self.ranges[self.valid() & (off <= half_angle)]
        return float(ranges.min()) if ranges.size else None


@dataclass(frozen=True)
class Guard:
    """Stops the drone so that it halts no closer than critical_distance."""

    critical_distance: float
    """m"""
    reaction_time: float = 0.4
    """s: command period plus the velocity loop lag"""
    deceleration: float = 1.0
    """m/s^2"""
    half_angle: float = math.radians(30)
    """sector ahead to watch, rad; walls beside the path stay outside it"""

    def trigger_range(self, speed: float) -> float:
        """Distance at which braking must start at this speed, m."""
        braking = speed * self.reaction_time + speed**2 / (2 * self.deceleration)
        return self.critical_distance + braking

    def obstacle_ahead(self, scan: Scan, heading: float, speed: float) -> float | None:
        """Range of an obstacle too close in the direction of motion, else None."""
        nearest = scan.nearest_within(heading, self.half_angle)
        if nearest is None or nearest > self.trigger_range(speed):
            return None
        return nearest
