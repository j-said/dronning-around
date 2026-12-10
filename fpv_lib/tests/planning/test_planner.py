import math
from itertools import pairwise

import numpy as np
import pytest

from fpv.planning.costmap import CostMap
from fpv.planning.grid import UNKNOWN, Grid
from fpv.planning.planner import NoPathError, Plan, Planner, PlannerSettings
from fpv.planning.search import Algorithm
from fpv.planning.smoothing import Smoothing, line_is_free

RESOLUTION = 0.1


def room(width: float = 6.0, height: float = 4.5) -> Grid:
    """Walled room with an inner wall at x = 3 from y = 0 to 3; origin at (0, 0)."""
    columns, rows = round(width / RESOLUTION), round(height / RESOLUTION)
    cells = np.zeros((rows, columns), dtype=np.int8)
    cells[0, :] = cells[-1, :] = 100
    cells[:, 0] = cells[:, -1] = 100
    cells[: round(3 / RESOLUTION), round(3 / RESOLUTION)] = 100
    return Grid(RESOLUTION, (0.0, 0.0), cells)


def planner(
    algorithm: Algorithm = Algorithm.WEIGHTED_A_STAR,
    smoothing: Smoothing = Smoothing.UNTIL_STABLE,
) -> Planner:
    return Planner(PlannerSettings.for_algorithm(algorithm, smoothing, 0.4, 2.0))


def clearance(grid: Grid, plan: Plan, safe_distance: float) -> bool:
    costmap = CostMap.build(grid.padded_to(plan.waypoints, 1.0), safe_distance, 2.0)
    cells = [costmap.grid.to_cell(point) for point in plan.waypoints]
    return all(line_is_free(costmap, a, b) for a, b in pairwise(cells))


def test_path_goes_around_the_inner_wall():
    plan = planner().plan(room(), (1.5, 1.0), (4.5, 1.0))

    assert plan.waypoints[0] == (1.5, 1.0)
    assert plan.waypoints[-1] == (4.5, 1.0)
    assert max(y for _, y in plan.waypoints) > 3.0
    assert clearance(room(), plan, 0.35)
    assert plan.length > 3.0
    assert plan.turns >= 1
    assert plan.expanded > 0
    assert plan.planning_time > 0


def test_move_counts_match_the_raw_path():
    plan = planner(Algorithm.A_STAR_MANHATTAN).plan(room(), (1.0, 1.0), (2.0, 2.0))

    assert plan.diagonal_moves == 0
    assert plan.straight_moves == len(plan.cells) - 1 == 20


def test_smoothing_off_keeps_more_turns():
    raw = planner(smoothing=Smoothing.OFF).plan(room(), (1.5, 1.0), (4.5, 1.0))
    smoothed = planner(smoothing=Smoothing.UNTIL_STABLE).plan(
        room(), (1.5, 1.0), (4.5, 1.0)
    )

    assert smoothed.turns <= raw.turns
    assert smoothed.length <= raw.length + 1e-9


def test_goal_outside_the_map_is_planned_through_unknown():
    seen = Grid(RESOLUTION, (0.0, 0.0), np.zeros((20, 20), dtype=np.int8))
    plan = planner().plan(seen, (1.0, 1.0), (5.0, -2.0))

    assert plan.waypoints == [(1.0, 1.0), (5.0, -2.0)]


def test_goal_next_to_a_wall_is_rejected():
    with pytest.raises(NoPathError, match="goal"):
        planner().plan(room(), (1.0, 1.0), (2.8, 1.0))


def test_enclosed_goal_is_unreachable():
    grid = room()
    grid.cells[:, round(3 / RESOLUTION)] = 100
    with pytest.raises(NoPathError, match="unreachable"):
        planner().plan(grid, (1.0, 1.0), (4.5, 1.0))


def test_start_inside_the_safe_distance_escapes_first():
    plan = planner().plan(room(), (2.8, 1.0), (1.0, 1.0))

    first_step = plan.waypoints[1]
    assert math.dist(first_step, (2.8, 1.0)) < 0.5
    assert plan.waypoints[-1] == (1.0, 1.0)


def test_start_in_an_unknown_map_still_plans():
    grid = Grid(RESOLUTION, (0.0, 0.0), np.full((10, 10), UNKNOWN, dtype=np.int8))
    plan = planner().plan(grid, (0.5, 0.5), (0.2, 0.8))
    assert plan.waypoints[0] == (0.5, 0.5)


def test_is_clear_rejects_a_path_through_a_new_wall():
    path = [(1.0, 1.0), (4.5, 1.0)]
    open_room = Grid(RESOLUTION, (0.0, 0.0), np.zeros((40, 60), dtype=np.int8))
    assert planner().is_clear(open_room, path)
    assert not planner().is_clear(room(), path)


def test_is_clear_skips_escape_segments():
    escape = [(2.8, 1.0), (2.5, 1.0), (1.0, 1.0)]
    assert planner().is_clear(room(), escape)
