import numpy as np
import pytest

from fpv.planning.costmap import CostMap, inflate
from fpv.planning.grid import UNKNOWN, Grid


def grid(rows: int = 4, columns: int = 6, value: int = 0) -> Grid:
    return Grid(0.5, (-1.0, 2.0), np.full((rows, columns), value, dtype=np.int8))


def test_to_cell_follows_formulas_5_and_6():
    assert grid().to_cell((-1.0, 2.0)) == (0, 0)
    assert grid().to_cell((-0.51, 2.49)) == (0, 0)
    assert grid().to_cell((0.6, 3.1)) == (2, 3)
    assert grid().to_cell((-1.2, 1.9)) == (-1, -1)


def test_to_world_is_the_cell_centre_and_inverts_to_cell():
    assert grid().to_world((2, 3)) == pytest.approx((0.75, 3.25))
    assert grid().to_cell(grid().to_world((3, 5))) == (3, 5)


def test_contains():
    assert grid().contains((3, 5))
    assert not grid().contains((4, 0))
    assert not grid().contains((0, -1))


def test_padding_keeps_cells_in_place_and_adds_unknown():
    original = grid(value=7)
    far = (5.0, -1.0)

    padded = original.padded_to([far], margin=0.5)

    assert padded.contains(padded.to_cell(far))
    assert padded.to_cell((-0.75, 2.25)) != original.to_cell((-0.75, 2.25))
    cell = padded.to_cell((-0.75, 2.25))
    assert padded.cells[cell] == 7
    assert padded.to_world(cell) == pytest.approx((-0.75, 2.25))
    assert (padded.cells == UNKNOWN).sum() == padded.cells.size - original.cells.size


def test_padding_is_skipped_when_points_are_inside():
    original = grid(rows=10, columns=10)
    assert original.padded_to([(1.0, 4.0)], margin=0.5) is original


def test_inflate_uses_centre_distance():
    mask = np.zeros((9, 9), dtype=bool)
    mask[4, 4] = True

    grown = inflate(mask, 2.0)

    assert grown[4, 6] and grown[2, 4]
    assert not grown[4, 7]
    assert grown[3, 5]
    assert not grown[2, 6]


def test_costmap_blocks_occupied_and_safe_distance_but_not_unknown():
    cells = np.zeros((5, 10), dtype=np.int8)
    cells[:, 0] = 100
    cells[:, 9] = UNKNOWN
    costmap = CostMap.build(Grid(0.1, (0.0, 0.0), cells), 0.3, unknown_cost=2.0)

    assert not costmap.passable((2, 3))
    assert costmap.passable((2, 4))
    assert costmap.passable((2, 9))
    assert costmap.cost[2, 9] == 2.0
    assert costmap.cost[2, 5] == 1.0
    assert not costmap.passable((2, 10))


def test_low_occupancy_is_free():
    cells = np.full((3, 3), 50, dtype=np.int8)
    costmap = CostMap.build(Grid(0.1, (0.0, 0.0), cells), 0.1, unknown_cost=2.0)
    assert not costmap.blocked.any()
