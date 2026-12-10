import numpy as np
import pytest

from fpv.navigation.navigator import (
    Event,
    EventKind,
    Navigator,
    ReplanReason,
    distance_to_segment,
    pursuit_point,
)
from fpv.planning.grid import UNKNOWN, Grid
from fpv.planning.planner import Planner, PlannerSettings
from fpv.planning.search import Algorithm
from fpv.planning.smoothing import Smoothing

RESOLUTION = 0.1
PLANNER = Planner(
    PlannerSettings.for_algorithm(
        Algorithm.WEIGHTED_A_STAR, Smoothing.UNTIL_STABLE, 0.3, 2.0
    )
)


def open_map() -> Grid:
    return Grid(RESOLUTION, (0.0, 0.0), np.zeros((40, 60), dtype=np.int8))


def navigator(route: list[tuple[float, float]], attempts: int = 3) -> Navigator:
    return Navigator(PLANNER, route, tolerance=0.2, off_path=0.3, attempts=attempts)


def kinds(events: list[Event]) -> list[EventKind]:
    return [event.kind for event in events]


def test_first_update_plans_to_the_first_point():
    nav = navigator([(5.0, 1.0), (5.0, 3.0)])

    guidance = nav.update((1.0, 1.0), open_map())

    assert kinds(guidance.events) == [EventKind.PLANNED]
    assert guidance.target == (5.0, 1.0)
    assert guidance.remaining == pytest.approx(4.0)
    assert not guidance.finished


def test_reaching_a_point_plans_the_next_one():
    nav = navigator([(5.0, 1.0), (5.0, 3.0)])
    grid = open_map()
    nav.update((1.0, 1.0), grid)

    guidance = nav.update((4.9, 1.05), grid)

    assert kinds(guidance.events) == [EventKind.REACHED, EventKind.PLANNED]
    assert guidance.events[0].goal == 1
    assert guidance.target == (5.0, 3.0)


def test_route_finishes_after_the_last_point():
    nav = navigator([(2.0, 1.0)])
    grid = open_map()
    nav.update((1.0, 1.0), grid)

    guidance = nav.update((2.0, 1.1), grid)

    assert guidance.finished
    assert guidance.target is None
    assert nav.update((2.0, 1.1), grid).events == []


def test_new_obstacle_on_the_path_triggers_replanning():
    nav = navigator([(5.0, 1.0)])
    nav.update((1.0, 1.0), open_map())
    walled = open_map()
    walled.cells[0:20, 30] = 100

    guidance = nav.update((1.2, 1.0), walled)

    assert kinds(guidance.events) == [EventKind.REPLANNED]
    assert guidance.events[0].detail == ReplanReason.BLOCKED
    assert guidance.target is not None and guidance.target[1] > 2.0


def test_same_map_is_not_rechecked():
    nav = navigator([(5.0, 1.0)])
    grid = open_map()
    nav.update((1.0, 1.0), grid)
    grid.cells[0:20, 30] = 100

    assert nav.update((1.2, 1.0), grid).events == []


def test_unknown_area_that_turns_out_free_keeps_the_path():
    unknown = open_map()
    unknown.cells[:, 30:] = UNKNOWN
    nav = navigator([(5.0, 1.0)])
    nav.update((1.0, 1.0), unknown)

    assert nav.update((1.5, 1.0), open_map()).events == []


def test_leaving_the_path_triggers_replanning():
    nav = navigator([(5.0, 1.0)])
    grid = open_map()
    nav.update((1.0, 1.0), grid)

    guidance = nav.update((2.0, 1.6), grid)

    assert kinds(guidance.events) == [EventKind.REPLANNED]
    assert guidance.events[0].detail == ReplanReason.OFF_PATH


def test_goal_without_a_path_is_retried_on_new_maps_then_skipped():
    blocked = open_map()
    blocked.cells[:, 30] = 100
    nav = navigator([(5.0, 1.0), (2.0, 3.0)], attempts=2)

    first = nav.update((1.0, 1.0), blocked)
    same_map = nav.update((1.0, 1.0), blocked)
    second = nav.update((1.0, 1.0), Grid(RESOLUTION, (0.0, 0.0), blocked.cells.copy()))

    assert kinds(first.events) == [EventKind.NO_PATH]
    assert first.target is None
    assert same_map.events == []
    assert kinds(second.events) == [EventKind.NO_PATH, EventKind.SKIPPED]
    assert nav.update((1.0, 1.0), blocked).target == (2.0, 3.0)


def test_distance_to_segment():
    assert distance_to_segment((1.0, 1.0), (0.0, 0.0), (2.0, 0.0)) == 1.0
    assert distance_to_segment((3.0, 0.0), (0.0, 0.0), (2.0, 0.0)) == 1.0
    assert distance_to_segment((1.0, 1.0), (0.0, 0.0), (0.0, 0.0)) == pytest.approx(
        2**0.5
    )


def test_corners_need_a_closer_pass_than_route_points():
    walled = open_map()
    walled.cells[0:25, 30] = 100
    nav = Navigator(PLANNER, [(5.0, 1.0)], tolerance=0.4, off_path=1.0)
    corner = nav.update((1.0, 1.0), walled).target
    assert corner is not None and corner != (5.0, 1.0)

    near_corner = (corner[0] - 0.3, corner[1])
    assert nav.update(near_corner, walled).target == corner
    assert nav.update(corner, walled).target != corner


def test_pursuit_point_leads_back_onto_the_segment():
    aim = pursuit_point((1.0, 0.3), (0.0, 0.0), (4.0, 0.0), lookahead=0.5)
    assert aim == pytest.approx((1.5, 0.0))
    assert pursuit_point((3.8, 0.3), (0.0, 0.0), (4.0, 0.0), 0.5) == (4.0, 0.0)
    assert pursuit_point((5.0, 0.0), (0.0, 0.0), (4.0, 0.0), 0.5) == (4.0, 0.0)


def test_guidance_aims_along_the_planned_segment():
    nav = navigator([(5.0, 1.0)])
    grid = open_map()
    nav.update((1.0, 1.0), grid)

    guidance = nav.update((2.0, 1.2), grid)

    assert guidance.aim == pytest.approx((2.5, 1.0))
