"""Occupancy grid in world coordinates: formulas of the guidelines."""

import math
from collections.abc import Iterable
from dataclasses import dataclass

import numpy as np
import numpy.typing as npt

type Point = tuple[float, float]
type Cell = tuple[int, int]
"""row, column"""
type Cells = npt.NDArray[np.int8]

UNKNOWN = -1
FREE = 0
OCCUPIED = 100


@dataclass(frozen=True, eq=False)
class Grid:
    resolution: float
    """m per cell"""
    origin: Point
    """World position of the outer corner of cell (0, 0)."""
    cells: Cells
    """rows x columns: -1 unknown, 0..100 occupancy probability"""

    @property
    def height(self) -> int:
        return int(self.cells.shape[0])

    @property
    def width(self) -> int:
        return int(self.cells.shape[1])

    def to_cell(self, point: Point) -> Cell:
        column = math.floor((point[0] - self.origin[0]) / self.resolution)
        row = math.floor((point[1] - self.origin[1]) / self.resolution)
        return (row, column)

    def to_world(self, cell: Cell) -> Point:
        row, column = cell
        return (
            self.origin[0] + (column + 0.5) * self.resolution,
            self.origin[1] + (row + 0.5) * self.resolution,
        )

    def contains(self, cell: Cell) -> bool:
        row, column = cell
        return 0 <= row < self.height and 0 <= column < self.width

    def padded_to(self, points: Iterable[Point], margin: float) -> "Grid":
        """The grid grown with unknown cells until every point is `margin` inside."""
        pad = math.ceil(margin / self.resolution)
        rows = [self.to_cell(point)[0] for point in points]
        columns = [self.to_cell(point)[1] for point in points]
        bottom = max(0, pad - min(rows, default=pad))
        left = max(0, pad - min(columns, default=pad))
        top = max(0, max(rows, default=0) + pad + 1 - self.height)
        right = max(0, max(columns, default=0) + pad + 1 - self.width)
        if not (bottom or left or top or right):
            return self

        cells = np.pad(
            self.cells, ((bottom, top), (left, right)), constant_values=UNKNOWN
        )
        origin = (
            self.origin[0] - left * self.resolution,
            self.origin[1] - bottom * self.resolution,
        )
        return Grid(self.resolution, origin, cells)
