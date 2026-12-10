import numpy as np

from fpv.planning.grid import Grid
from fpv.planning.planner import Planner, PlannerSettings
from fpv.planning.route import joined_waypoints, plan_route
from fpv.planning.search import Algorithm
from fpv.planning.smoothing import Smoothing

PLANNER = Planner(
    PlannerSettings.for_algorithm(
        Algorithm.WEIGHTED_A_STAR, Smoothing.UNTIL_STABLE, 0.3, 2.0
    )
)


def test_legs_are_named_and_chained():
    grid = Grid(0.1, (0.0, 0.0), np.zeros((40, 40), dtype=np.int8))
    route = [(3.0, 1.0), (3.0, 3.0)]

    legs = plan_route(PLANNER, grid, (1.0, 1.0), route)

    assert [leg.name for leg in legs] == ["S->P1", "P1->P2"]
    assert legs[1].start == route[0]
    assert joined_waypoints((1.0, 1.0), legs) == [(1.0, 1.0), (3.0, 1.0), (3.0, 3.0)]


def test_failed_leg_keeps_its_reason_and_the_rest_is_planned():
    cells = np.zeros((40, 40), dtype=np.int8)
    cells[7:9, 28:32] = 100
    grid = Grid(0.1, (0.0, 0.0), cells)
    route = [(3.0, 1.0), (3.0, 3.0)]

    legs = plan_route(PLANNER, grid, (1.0, 1.0), route)

    assert legs[0].plan is None and "goal" in legs[0].error
    assert legs[1].plan is not None
    assert joined_waypoints((1.0, 1.0), legs)[-1] == (3.0, 3.0)
