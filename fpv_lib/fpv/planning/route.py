"""Variant route as consecutive legs, each planned on the same map."""

from dataclasses import dataclass
from itertools import pairwise

from fpv.planning.grid import Grid, Point
from fpv.planning.planner import NoPathError, Plan, Planner


@dataclass(frozen=True)
class Leg:
    name: str
    start: Point
    goal: Point
    plan: Plan | None
    error: str = ""


def plan_route(
    planner: Planner, grid: Grid, start: Point, route: list[Point]
) -> list[Leg]:
    names = ["S", *(f"P{index}" for index in range(1, len(route) + 1))]
    points = [start, *route]
    legs: list[Leg] = []
    for (from_name, leg_start), (to_name, goal) in pairwise(
        zip(names, points, strict=True)
    ):
        name = f"{from_name}->{to_name}"
        try:
            legs.append(Leg(name, leg_start, goal, planner.plan(grid, leg_start, goal)))
        except NoPathError as error:
            legs.append(Leg(name, leg_start, goal, None, str(error)))
    return legs


def joined_waypoints(start: Point, legs: list[Leg]) -> list[Point]:
    """start and every planned leg's waypoints after its own start."""
    waypoints = [start]
    for leg in legs:
        if leg.plan is not None:
            waypoints += leg.plan.waypoints[1:]
    return waypoints
