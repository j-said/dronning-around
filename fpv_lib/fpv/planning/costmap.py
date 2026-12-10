"""Grid for search: obstacles grown by the safe distance, unknown cells cost more."""

import math
from dataclasses import dataclass

import numpy as np
import numpy.typing as npt

from fpv.planning.grid import Cell, Grid

type Mask = npt.NDArray[np.bool_]
type Costs = npt.NDArray[np.float64]

OCCUPIED_THRESHOLD = 65


@dataclass(frozen=True, eq=False)
class CostMap:
    grid: Grid
    occupied: Mask
    blocked: Mask
    """Occupied cells and every cell within the safe distance of one."""
    cost: Costs
    """Factor on the move length into a cell: 1 free, unknown_cost unknown."""

    @classmethod
    def build(cls, grid: Grid, safe_distance: float, unknown_cost: float) -> "CostMap":
        occupied = grid.cells >= OCCUPIED_THRESHOLD
        blocked = inflate(occupied, safe_distance / grid.resolution)
        cost = np.where(grid.cells < 0, unknown_cost, 1.0)
        return cls(grid, occupied, blocked, cost)

    def passable(self, cell: Cell) -> bool:
        return self.grid.contains(cell) and not bool(self.blocked[cell])


def inflate(mask: Mask, radius: float) -> Mask:
    """Cells whose centre is within `radius` cells of a set cell's centre."""
    radius += 1e-9  # 0.3 / 0.1 is 2.9999999999999996
    reach = math.floor(radius)
    height, width = mask.shape
    result = mask.copy()
    for row_offset in range(-reach, reach + 1):
        for column_offset in range(-reach, reach + 1):
            if math.hypot(row_offset, column_offset) > radius:
                continue
            source = mask[
                max(0, -row_offset) : height - max(0, row_offset),
                max(0, -column_offset) : width - max(0, column_offset),
            ]
            result[
                max(0, row_offset) : height - max(0, -row_offset),
                max(0, column_offset) : width - max(0, -column_offset),
            ] |= source
    return result
