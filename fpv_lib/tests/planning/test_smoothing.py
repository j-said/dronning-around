from itertools import pairwise

import numpy as np

from fpv.planning.costmap import CostMap
from fpv.planning.grid import Grid
from fpv.planning.smoothing import Smoothing, compress, line_is_free, smooth


def costmap(rows: list[str]) -> CostMap:
    cells = np.array(
        [[100 if c == "#" else 0 for c in row] for row in rows], dtype=np.int8
    )
    return CostMap.build(Grid(1.0, (0.0, 0.0), cells), 0.0, 2.0)


OPEN = costmap(["." * 10] * 10)


def test_compress_keeps_ends_and_turns():
    cells = [(0, 0), (0, 1), (0, 2), (1, 3), (2, 4), (2, 5)]
    assert compress(cells) == [(0, 0), (0, 2), (2, 4), (2, 5)]


def test_compress_short_paths_unchanged():
    assert compress([(0, 0), (1, 1)]) == [(0, 0), (1, 1)]


def test_line_of_sight():
    wall = costmap(
        [
            ".....",
            "..#..",
            ".....",
        ]
    )
    assert line_is_free(wall, (0, 0), (0, 4))
    assert not line_is_free(wall, (1, 0), (1, 4))
    assert not line_is_free(wall, (0, 0), (2, 4))


def test_staircase_becomes_one_segment():
    stairs = [(0, 0), (0, 1), (1, 1), (1, 2), (2, 2), (2, 3), (3, 3)]
    assert smooth(OPEN, stairs, Smoothing.ONCE) == [(0, 0), (3, 3)]


def test_off_only_drops_collinear_cells():
    stairs = [(0, 0), (0, 1), (0, 2), (1, 2), (2, 2)]
    assert smooth(OPEN, stairs, Smoothing.OFF) == [(0, 0), (0, 2), (2, 2)]


def test_shortcut_never_crosses_a_blocked_cell():
    wall = costmap(
        [
            ".....",
            ".###.",
            ".....",
        ]
    )
    around = [(2, 0), (2, 1), (2, 2), (2, 3), (2, 4), (1, 4), (0, 4), (0, 3), (0, 2)]
    result = smooth(wall, around, Smoothing.UNTIL_STABLE)

    for start, end in pairwise(result):
        assert line_is_free(wall, start, end)
    assert result[0] == (2, 0) and result[-1] == (0, 2)


def test_until_stable_removes_what_one_pass_leaves():
    field = costmap(
        [
            "...#....",
            "........",
            "........",
            ".....#..",
            "........",
        ]
    )
    points = [(0, 0), (2, 3), (0, 6), (4, 4), (4, 7)]

    assert smooth(field, points, Smoothing.ONCE) == [(0, 0), (2, 3), (4, 4), (4, 7)]
    assert smooth(field, points, Smoothing.UNTIL_STABLE) == [(0, 0), (4, 4), (4, 7)]
