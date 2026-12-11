import numpy as np
import pytest

from fpv.navigation.geometry import distance_to_segment, pursuit_point
from fpv.navigation.navigator import (
    Event,
    EventKind,
    Mode,
    Navigator,
    NavigatorSettings,
    Reason,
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
SETTINGS = NavigatorSettings(tolerance=0.2, off_path=0.3, no_path_timeout=5.0)
MOVING = 0.5
STOPPED = 0.0


def open_map() -> Grid:
    return Grid(RESOLUTION, (0.0, 0.0), np.zeros((40, 60), dtype=np.int8))


def copy(grid: Grid) -> Grid:
    """The same map as a new update."""
    return Grid(grid.resolution, grid.origin, grid.cells.copy())


def navigator(
    route: list[tuple[float, float]], settings: NavigatorSettings = SETTINGS
) -> Navigator:
    return Navigator(PLANNER, route, settings)


def kinds(events: list[Event]) -> list[EventKind]:
    return [event.kind for event in events]


def test_first_update_plans_to_the_first_point():
    guidance = navigator([(5.0, 1.0), (5.0, 3.0)]).update(
        (1.0, 1.0), STOPPED, open_map(), 0.0
    )

    assert kinds(guidance.events) == [EventKind.PLANNED]
    assert guidance.mode is Mode.FOLLOWING
    assert guidance.target == (5.0, 1.0)
    assert guidance.remaining == pytest.approx(4.0)


def test_route_point_is_recorded_only_after_the_drone_stops():
    nav = navigator([(5.0, 1.0), (5.0, 3.0)])
    grid = open_map()
    nav.update((1.0, 1.0), STOPPED, grid, 0.0)

    arriving = nav.update((4.9, 1.05), MOVING, grid, 1.0)
    reached = nav.update((5.05, 1.0), STOPPED, grid, 2.0)

    assert arriving.mode is Mode.ARRIVING and arriving.target is None
    assert arriving.events == []
    assert kinds(reached.events) == [EventKind.REACHED, EventKind.PLANNED]
    assert reached.events[0].error == pytest.approx(0.05)
    assert reached.target == (5.0, 3.0)


def test_route_is_done_after_the_last_point():
    nav = navigator([(2.0, 1.0)])
    grid = open_map()
    nav.update((1.0, 1.0), STOPPED, grid, 0.0)

    guidance = nav.update((2.0, 1.1), STOPPED, grid, 1.0)

    assert guidance.mode is Mode.DONE
    assert nav.update((2.0, 1.1), STOPPED, grid, 2.0).events == []


def test_obstacle_on_the_path_stops_the_drone_before_replanning():
    nav = navigator([(5.0, 1.0)])
    nav.update((1.0, 1.0), STOPPED, open_map(), 0.0)
    walled = open_map()
    walled.cells[0:20, 30] = 100

    blocked = nav.update((1.2, 1.0), MOVING, walled, 1.0)
    still_moving = nav.update((1.3, 1.0), MOVING, walled, 1.2)
    stopped = nav.update((1.35, 1.0), STOPPED, walled, 1.4)

    assert kinds(blocked.events) == [EventKind.BLOCKED]
    assert blocked.mode is Mode.STOPPING and blocked.target is None
    assert still_moving.events == []
    assert kinds(stopped.events) == [EventKind.REPLANNED]
    assert stopped.events[0].detail == Reason.MAP
    assert stopped.target is not None and stopped.target[1] > 2.0
    assert nav.replans == 1


def test_same_map_is_not_rechecked():
    nav = navigator([(5.0, 1.0)])
    grid = open_map()
    nav.update((1.0, 1.0), STOPPED, grid, 0.0)
    grid.cells[0:20, 30] = 100

    assert nav.update((1.2, 1.0), MOVING, grid, 1.0).events == []


def test_unknown_area_that_turns_out_free_keeps_the_path():
    unknown = open_map()
    unknown.cells[:, 30:] = UNKNOWN
    nav = navigator([(5.0, 1.0)])
    nav.update((1.0, 1.0), STOPPED, unknown, 0.0)

    assert nav.update((1.5, 1.0), MOVING, open_map(), 1.0).events == []


def test_leaving_the_path_replans_without_stopping():
    nav = navigator([(5.0, 1.0)])
    grid = open_map()
    nav.update((1.0, 1.0), STOPPED, grid, 0.0)

    guidance = nav.update((2.0, 1.6), MOVING, grid, 1.0)

    assert kinds(guidance.events) == [EventKind.REPLANNED]
    assert guidance.events[0].detail == Reason.OFF_PATH
    assert guidance.mode is Mode.FOLLOWING


def test_lidar_stop_replans_once_the_drone_has_stopped():
    nav = navigator([(5.0, 1.0)])
    grid = open_map()
    nav.update((1.0, 1.0), STOPPED, grid, 0.0)

    events = nav.stop(Reason.LIDAR)
    guidance = nav.update((1.5, 1.0), STOPPED, grid, 1.0)

    assert kinds(events) == [EventKind.BLOCKED]
    assert kinds(guidance.events) == [EventKind.REPLANNED]
    assert guidance.events[0].detail == Reason.LIDAR
    assert nav.stop(Reason.LIDAR) != []


def test_no_path_is_retried_on_new_maps_then_fails():
    blocked = open_map()
    blocked.cells[:, 30] = 100
    nav = navigator([(5.0, 1.0), (2.0, 3.0)])

    first = nav.update((1.0, 1.0), STOPPED, blocked, 0.0)
    same_map = nav.update((1.0, 1.0), STOPPED, blocked, 1.0)
    retry = nav.update((1.0, 1.0), STOPPED, copy(blocked), 2.0)
    late = nav.update((1.0, 1.0), STOPPED, copy(blocked), 6.0)

    assert kinds(first.events) == [EventKind.NO_PATH]
    assert first.mode is Mode.PLANNING and first.target is None
    assert same_map.events == []
    assert kinds(retry.events) == [EventKind.NO_PATH]
    assert kinds(late.events) == [EventKind.NO_PATH, EventKind.FAILED]
    assert late.mode is Mode.FAILED


def test_path_found_before_the_timeout_continues():
    blocked = open_map()
    blocked.cells[:, 30] = 100
    nav = navigator([(5.0, 1.0)])
    nav.update((1.0, 1.0), STOPPED, blocked, 0.0)

    guidance = nav.update((1.0, 1.0), STOPPED, open_map(), 3.0)

    assert kinds(guidance.events) == [EventKind.PLANNED]
    assert guidance.mode is Mode.FOLLOWING


def test_corners_need_a_closer_pass_than_route_points():
    walled = open_map()
    walled.cells[0:25, 30] = 100
    settings = NavigatorSettings(tolerance=0.4, off_path=1.0, no_path_timeout=5.0)
    nav = navigator([(5.0, 1.0)], settings)
    corner = nav.update((1.0, 1.0), STOPPED, walled, 0.0).target
    assert corner is not None and corner != (5.0, 1.0)

    near_corner = (corner[0] - 0.3, corner[1])
    assert nav.update(near_corner, MOVING, walled, 1.0).target == corner
    assert nav.update(corner, MOVING, walled, 2.0).target != corner


def test_guidance_aims_along_the_planned_segment():
    nav = navigator([(5.0, 1.0)])
    grid = open_map()
    nav.update((1.0, 1.0), STOPPED, grid, 0.0)

    guidance = nav.update((2.0, 1.2), MOVING, grid, 1.0)

    assert guidance.aim == pytest.approx((2.5, 1.0))


def test_pursuit_point_leads_back_onto_the_segment():
    assert pursuit_point((1.0, 0.3), (0.0, 0.0), (4.0, 0.0), 0.5) == pytest.approx(
        (1.5, 0.0)
    )
    assert pursuit_point((3.8, 0.3), (0.0, 0.0), (4.0, 0.0), 0.5) == (4.0, 0.0)
    assert pursuit_point((5.0, 0.0), (0.0, 0.0), (4.0, 0.0), 0.5) == (4.0, 0.0)


def test_distance_to_segment():
    assert distance_to_segment((1.0, 1.0), (0.0, 0.0), (2.0, 0.0)) == 1.0
    assert distance_to_segment((3.0, 0.0), (0.0, 0.0), (2.0, 0.0)) == 1.0
    assert distance_to_segment((1.0, 1.0), (0.0, 0.0), (0.0, 0.0)) == pytest.approx(
        2**0.5
    )
