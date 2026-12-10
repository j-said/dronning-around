import math
from itertools import pairwise

import numpy as np
import pytest

from fpv.planning.costmap import CostMap
from fpv.planning.grid import UNKNOWN, Grid
from fpv.planning.search import (
    Algorithm,
    Heuristic,
    Neighbourhood,
    SearchConfig,
    estimate,
    search,
)

A, B, C, D = (algorithm.config for algorithm in Algorithm)


def costmap(rows: list[str], unknown_cost: float = 2.0) -> CostMap:
    """'#' occupied, '?' unknown, '.' free; row 0 is the first string."""
    values = {"#": 100, "?": UNKNOWN, ".": 0}
    cells = np.array([[values[c] for c in row] for row in rows], dtype=np.int8)
    return CostMap.build(Grid(1.0, (0.0, 0.0), cells), 0.0, unknown_cost)


OPEN = costmap(["." * 20] * 20)


def moves(cells: list[tuple[int, int]]) -> tuple[int, int]:
    diagonal = sum(1 for a, b in pairwise(cells) if a[0] != b[0] and a[1] != b[1])
    return len(cells) - 1 - diagonal, diagonal


def test_heuristics():
    assert estimate((0, 0), (3, 4), Heuristic.MANHATTAN) == 7
    assert estimate((0, 0), (3, 4), Heuristic.DIAGONAL) == pytest.approx(
        4 + (math.sqrt(2) - 1) * 3
    )
    assert estimate((0, 0), (3, 4), Heuristic.NONE) == 0


def test_four_neighbours_move_only_straight():
    result = search(OPEN, (0, 0), (5, 5), A)

    assert result.cells is not None
    assert moves(result.cells) == (10, 0)
    assert result.cost == 10


def test_eight_neighbours_go_diagonal():
    result = search(OPEN, (0, 0), (5, 5), B)

    assert result.cells is not None
    assert moves(result.cells) == (0, 5)
    assert result.cost == pytest.approx(5 * math.sqrt(2))


def test_a_star_and_dijkstra_find_the_same_cost_but_dijkstra_expands_more():
    walled = costmap(
        [
            "..........",
            "..######..",
            "......#...",
            "......#...",
            "..........",
        ]
    )
    a_star = search(walled, (3, 0), (2, 9), B)
    dijkstra = search(walled, (3, 0), (2, 9), D)

    assert a_star.cost == pytest.approx(dijkstra.cost)
    assert dijkstra.expanded > a_star.expanded


def test_weighted_a_star_expands_less_and_stays_within_its_weight():
    maze = costmap(
        [
            "....................",
            ".#########..........",
            ".#..................",
            ".#.#############....",
            ".#.#................",
            "...#................",
        ]
    )
    optimal = search(maze, (5, 0), (2, 18), B)
    weighted = search(maze, (5, 0), (2, 18), C)

    assert weighted.cells is not None
    assert weighted.expanded <= optimal.expanded
    assert weighted.cost <= 1.5 * optimal.cost + 1e-9


def test_no_diagonal_past_a_corner():
    corner = costmap(
        [
            "..",
            "#.",
        ]
    )
    result = search(corner, (1, 1), (0, 0), B)

    assert result.cells == [(1, 1), (0, 1), (0, 0)]


def test_unreachable_goal():
    closed = costmap(
        [
            "...#...",
            "...#...",
            "...#...",
        ]
    )
    result = search(closed, (1, 0), (1, 6), B)

    assert result.cells is None
    assert result.expanded == 9


def test_blocked_start_or_goal():
    blocked = costmap(["#.."])
    assert search(blocked, (0, 0), (0, 2), B).cells is None
    assert search(blocked, (0, 2), (0, 0), B).cells is None


def test_known_detour_beats_unknown_when_cheaper():
    rows = [
        ".....",
        ".???.",
        ".???.",
    ]
    cheap_unknown = search(costmap(rows, unknown_cost=1.0), (2, 0), (2, 4), B)
    costly_unknown = search(costmap(rows, unknown_cost=5.0), (2, 0), (2, 4), B)

    assert cheap_unknown.cells is not None and costly_unknown.cells is not None
    assert any(cell[0] == 2 and 0 < cell[1] < 4 for cell in cheap_unknown.cells)
    assert all(cell[0] == 0 or cell[1] in (0, 4) for cell in costly_unknown.cells)


def test_custom_config():
    result = search(
        OPEN, (0, 0), (0, 3), SearchConfig(Neighbourhood.FOUR, Heuristic.NONE, 0.0)
    )
    assert result.cells == [(0, 0), (0, 1), (0, 2), (0, 3)]
