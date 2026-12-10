"""Path to the current goal on the map"""

import math
import time
from collections import deque
from dataclasses import dataclass
from itertools import pairwise

from fpv.planning.costmap import CostMap
from fpv.planning.grid import Cell, Grid, Point
from fpv.planning.search import Algorithm, SearchConfig, search
from fpv.planning.smoothing import Smoothing, line_is_free, smooth


class NoPathError(Exception):
    pass


@dataclass(frozen=True)
class PlannerSettings:
    search: SearchConfig
    smoothing: Smoothing
    safe_distance: float
    unknown_cost: float

    @classmethod
    def for_algorithm(
        cls,
        algorithm: Algorithm,
        smoothing: Smoothing,
        safe_distance: float,
        unknown_cost: float,
    ) -> "PlannerSettings":
        return cls(algorithm.config, smoothing, safe_distance, unknown_cost)


@dataclass(frozen=True)
class Plan:
    waypoints: list[Point]
    """start .. goal in world coordinates, after shortening"""
    cells: list[Cell]
    """raw search path"""
    expanded: int
    planning_time: float
    """s"""

    @property
    def length(self) -> float:
        return sum(math.dist(a, b) for a, b in pairwise(self.waypoints))

    @property
    def diagonal_moves(self) -> int:
        return sum(1 for a, b in pairwise(self.cells) if a[0] != b[0] and a[1] != b[1])

    @property
    def straight_moves(self) -> int:
        return len(self.cells) - 1 - self.diagonal_moves

    @property
    def turns(self) -> int:
        turns = 0
        for a, b, c in zip(
            self.waypoints, self.waypoints[1:], self.waypoints[2:], strict=False
        ):
            before = math.atan2(b[1] - a[1], b[0] - a[0])
            after = math.atan2(c[1] - b[1], c[0] - b[0])
            change = abs(math.remainder(after - before, math.tau))
            turns += change > 1e-3
        return turns


class Planner:
    def __init__(self, settings: PlannerSettings) -> None:
        self.settings = settings

    def plan(self, grid: Grid, start: Point, goal: Point) -> Plan:
        """Raises NoPathError when the goal is blocked or unreachable."""
        began = time.perf_counter()
        costmap = self.costmap(grid, [start, goal])
        grid = costmap.grid

        goal_cell = grid.to_cell(goal)
        if not costmap.passable(goal_cell):
            raise NoPathError("goal is closer than the safe distance to an obstacle")

        escape = escape_path(costmap, grid.to_cell(start))
        result = search(costmap, escape[-1], goal_cell, self.settings.search)
        if result.cells is None:
            raise NoPathError(f"goal unreachable, {result.expanded} cells expanded")

        cells = escape[:-1] + result.cells
        shortened = escape[:-1] + smooth(costmap, result.cells, self.settings.smoothing)
        waypoints = [start, *(grid.to_world(cell) for cell in shortened[1:-1]), goal]
        return Plan(waypoints, cells, result.expanded, time.perf_counter() - began)

    def is_clear(self, grid: Grid, points: list[Point]) -> bool:
        """Whether the polyline still keeps the safe distance on this map.

        Segments that start inside the safe distance are escape moves and are skipped.
        """
        costmap = self.costmap(grid, points)
        cells = [costmap.grid.to_cell(point) for point in points]
        return all(
            line_is_free(costmap, start, end)
            for start, end in pairwise(cells)
            if costmap.passable(start)
        )

    def costmap(self, grid: Grid, points: list[Point]) -> CostMap:
        # A wall surface can be up to a cell closer than the occupied cell centre
        clearance = self.settings.safe_distance + grid.resolution
        return CostMap.build(
            grid.padded_to(points, clearance + grid.resolution),
            clearance,
            self.settings.unknown_cost,
        )


def escape_path(costmap: CostMap, start: Cell) -> list[Cell]:
    """start .. nearest passable cell, through cells that are not occupied."""
    if costmap.passable(start):
        return [start]
    came_from: dict[Cell, Cell] = {}
    queue = deque([start])
    seen = {start}
    while queue:
        cell = queue.popleft()
        if costmap.passable(cell):
            path = [cell]
            while path[-1] != start:
                path.append(came_from[path[-1]])
            return path[::-1]
        for row_step, column_step in ((1, 0), (-1, 0), (0, 1), (0, -1)):
            neighbour = (cell[0] + row_step, cell[1] + column_step)
            if (
                neighbour in seen
                or not costmap.grid.contains(neighbour)
                or costmap.occupied[neighbour]
            ):
                continue
            seen.add(neighbour)
            came_from[neighbour] = cell
            queue.append(neighbour)
    raise NoPathError("start is enclosed by obstacles")
