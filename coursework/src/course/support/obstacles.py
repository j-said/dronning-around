"""Box obstacles for scenarios T3 and T4: where to put one, and its SDF."""

import math
from itertools import pairwise

from fpv.planning.grid import Point

HEIGHT = 2.5  # m, above the flight altitude so the 2D LiDAR sees it


def box_sdf(name: str, position: Point, size: float) -> str:
    x, y = position
    return (
        f'<sdf version="1.9"><model name="{name}"><static>true</static>'
        f"<pose>{x} {y} {HEIGHT / 2} 0 0 0</pose><link name='link'>"
        f"<collision name='collision'><geometry><box>"
        f"<size>{size} {size} {HEIGHT}</size></box></geometry></collision>"
        f"<visual name='visual'><geometry><box>"
        f"<size>{size} {size} {HEIGHT}</size></box></geometry>"
        f"<material><diffuse>0.8 0.2 0.1 1</diffuse></material></visual>"
        f"</link></model></sdf>"
    )


def point_ahead(path: list[Point], position: Point, distance: float) -> Point | None:
    """Point `distance` along the path past the projection of position.

    None when the path ends sooner.
    """
    best = (math.inf, 0, 0.0)
    for index, (start, end) in enumerate(pairwise(path)):
        dx, dy = end[0] - start[0], end[1] - start[1]
        length_squared = dx * dx + dy * dy
        along = 0.0
        if length_squared > 0:
            along = (
                (position[0] - start[0]) * dx + (position[1] - start[1]) * dy
            ) / length_squared
            along = max(0.0, min(1.0, along))
        projected = (start[0] + along * dx, start[1] + along * dy)
        gap = math.dist(position, projected)
        if gap < best[0]:
            best = (gap, index, along)

    _, index, along = best
    left = distance
    for start, end in pairwise(path[index:]):
        length = math.dist(start, end)
        begin = along * length
        along = 0.0
        if length - begin >= left:
            fraction = (begin + left) / length
            return (
                start[0] + (end[0] - start[0]) * fraction,
                start[1] + (end[1] - start[1]) * fraction,
            )
        left -= length - begin
    return None
