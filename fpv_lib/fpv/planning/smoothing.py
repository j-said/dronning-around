"""Path shortening: drop collinear cells, then shortcut by line of sight."""

import math
from enum import StrEnum

from fpv.planning.costmap import CostMap
from fpv.planning.grid import Cell


class Smoothing(StrEnum):
    OFF = "off"
    ONCE = "once"
    UNTIL_STABLE = "until_stable"


SAMPLES_PER_CELL = 4


def compress(cells: list[Cell]) -> list[Cell]:
    """Keeps the ends and the cells where the direction changes."""
    if len(cells) < 3:
        return list(cells)
    kept = [cells[0]]
    for previous, cell, following in zip(cells, cells[1:], cells[2:], strict=False):
        before = (cell[0] - previous[0], cell[1] - previous[1])
        after = (following[0] - cell[0], following[1] - cell[1])
        if before != after:
            kept.append(cell)
    kept.append(cells[-1])
    return kept


def line_is_free(costmap: CostMap, start: Cell, end: Cell) -> bool:
    rows = end[0] - start[0]
    columns = end[1] - start[1]
    samples = max(1, math.ceil(max(abs(rows), abs(columns)) * SAMPLES_PER_CELL))
    for index in range(samples + 1):
        fraction = index / samples
        cell = (
            math.floor(start[0] + 0.5 + rows * fraction),
            math.floor(start[1] + 0.5 + columns * fraction),
        )
        if not costmap.passable(cell):
            return False
    return True


def shortcut(costmap: CostMap, points: list[Cell]) -> list[Cell]:
    """One pass: skip each point whose successor is visible from the last kept one."""
    if len(points) < 3:
        return list(points)
    kept = [points[0]]
    for index in range(1, len(points) - 1):
        if not line_is_free(costmap, kept[-1], points[index + 1]):
            kept.append(points[index])
    kept.append(points[-1])
    return kept


def smooth(costmap: CostMap, cells: list[Cell], mode: Smoothing) -> list[Cell]:
    points = compress(cells)
    match mode:
        case Smoothing.OFF:
            return points
        case Smoothing.ONCE:
            return shortcut(costmap, points)
        case Smoothing.UNTIL_STABLE:
            while (shorter := shortcut(costmap, points)) != points:
                points = shorter
            return points
