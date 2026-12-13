"""Points and segments of a 2D path."""

import math
from itertools import pairwise

from fpv.planning.grid import Point


def polyline_length(points: list[Point]) -> float:
    return sum(math.dist(a, b) for a, b in pairwise(points))


def along_segment(point: Point, start: Point, end: Point) -> float:
    """Projection of point onto the segment, 0 at start .. 1 at end."""
    dx, dy = end[0] - start[0], end[1] - start[1]
    length_squared = dx * dx + dy * dy
    if length_squared == 0:
        return 1.0
    along = ((point[0] - start[0]) * dx + (point[1] - start[1]) * dy) / length_squared
    return max(0.0, min(1.0, along))


def at(start: Point, end: Point, fraction: float) -> Point:
    return (
        start[0] + (end[0] - start[0]) * fraction,
        start[1] + (end[1] - start[1]) * fraction,
    )


def distance_to_segment(point: Point, start: Point, end: Point) -> float:
    return math.dist(point, at(start, end, along_segment(point, start, end)))


def pursuit_point(point: Point, start: Point, end: Point, lookahead: float) -> Point:
    """Point `lookahead` further along the segment than the projection of point.

    Heading there pulls the drone back onto the segment instead of flying a
    straight line from wherever it is, which may run along an obstacle.
    """
    length = math.dist(start, end)
    if length == 0:
        return end
    fraction = along_segment(point, start, end) + lookahead / length
    return at(start, end, min(1.0, fraction))


def direction(start: Point, end: Point) -> float:
    """Heading from start to end, rad."""
    return math.atan2(end[1] - start[1], end[0] - start[0])
