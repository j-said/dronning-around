"""A*, Weighted A* and Dijkstra on a cost map"""

import heapq
import math
from dataclasses import dataclass
from enum import IntEnum, StrEnum

from fpv.planning.costmap import CostMap
from fpv.planning.grid import Cell


class Heuristic(StrEnum):
    MANHATTAN = "manhattan"
    DIAGONAL = "diagonal"
    NONE = "none"


class Neighbourhood(IntEnum):
    FOUR = 4
    EIGHT = 8


STRAIGHT = [(1, 0), (-1, 0), (0, 1), (0, -1)]
DIAGONAL = [(1, 1), (1, -1), (-1, 1), (-1, -1)]


@dataclass(frozen=True)
class SearchConfig:
    neighbours: Neighbourhood
    heuristic: Heuristic
    weight: float


class Algorithm(StrEnum):
    """Codes of guidelines table 3."""

    A_STAR_MANHATTAN = "A"
    A_STAR_DIAGONAL = "B"
    WEIGHTED_A_STAR = "C"
    DIJKSTRA = "D"

    @property
    def config(self) -> SearchConfig:
        return SEARCH_CONFIGS[self]


SEARCH_CONFIGS = {
    Algorithm.A_STAR_MANHATTAN: SearchConfig(
        Neighbourhood.FOUR, Heuristic.MANHATTAN, 1.0
    ),
    Algorithm.A_STAR_DIAGONAL: SearchConfig(
        Neighbourhood.EIGHT, Heuristic.DIAGONAL, 1.0
    ),
    Algorithm.WEIGHTED_A_STAR: SearchConfig(
        Neighbourhood.EIGHT, Heuristic.DIAGONAL, 1.5
    ),
    Algorithm.DIJKSTRA: SearchConfig(Neighbourhood.EIGHT, Heuristic.NONE, 0.0),
}


@dataclass(frozen=True)
class SearchResult:
    cells: list[Cell] | None
    """start..goal, None when the goal is unreachable"""
    expanded: int
    cost: float


def estimate(cell: Cell, goal: Cell, heuristic: Heuristic) -> float:
    rows = abs(cell[0] - goal[0])
    columns = abs(cell[1] - goal[1])
    match heuristic:
        case Heuristic.MANHATTAN:
            return rows + columns
        case Heuristic.DIAGONAL:
            return max(rows, columns) + (math.sqrt(2) - 1) * min(rows, columns)
        case Heuristic.NONE:
            return 0.0


def search(
    costmap: CostMap, start: Cell, goal: Cell, config: SearchConfig
) -> SearchResult:
    if not costmap.passable(start) or not costmap.passable(goal):
        return SearchResult(None, 0, math.inf)

    moves = STRAIGHT + (DIAGONAL if config.neighbours is Neighbourhood.EIGHT else [])
    cost_so_far = {start: 0.0}
    came_from: dict[Cell, Cell] = {}
    closed: set[Cell] = set()
    queue = [(config.weight * estimate(start, goal, config.heuristic), 0, start)]
    order = 0

    while queue:
        _, _, cell = heapq.heappop(queue)
        if cell in closed:
            continue
        closed.add(cell)
        if cell == goal:
            return SearchResult(trace(came_from, goal), len(closed), cost_so_far[goal])

        for row_step, column_step in moves:
            neighbour = (cell[0] + row_step, cell[1] + column_step)
            if neighbour in closed or not costmap.passable(neighbour):
                continue
            diagonal = row_step != 0 and column_step != 0
            # No diagonal past the corner of a blocked cell
            if diagonal and not (
                costmap.passable((cell[0] + row_step, cell[1]))
                and costmap.passable((cell[0], cell[1] + column_step))
            ):
                continue
            step = math.sqrt(2) if diagonal else 1.0
            cost = cost_so_far[cell] + step * float(costmap.cost[neighbour])
            if cost >= cost_so_far.get(neighbour, math.inf):
                continue
            cost_so_far[neighbour] = cost
            came_from[neighbour] = cell
            order += 1
            priority = cost + config.weight * estimate(
                neighbour, goal, config.heuristic
            )
            heapq.heappush(queue, (priority, order, neighbour))

    return SearchResult(None, len(closed), math.inf)


def trace(came_from: dict[Cell, Cell], goal: Cell) -> list[Cell]:
    cells = [goal]
    while cells[-1] in came_from:
        cells.append(came_from[cells[-1]])
    return cells[::-1]
