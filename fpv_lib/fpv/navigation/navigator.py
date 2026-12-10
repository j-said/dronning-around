"""Route following on a changing map: which point to fly to now, and when to replan."""

import math
from dataclasses import dataclass, field
from enum import StrEnum
from itertools import pairwise

from fpv.planning.grid import Grid, Point
from fpv.planning.planner import NoPathError, Plan, Planner


class EventKind(StrEnum):
    PLANNED = "planned"
    REPLANNED = "replanned"
    NO_PATH = "no path"
    REACHED = "reached"
    SKIPPED = "skipped"


class ReplanReason(StrEnum):
    BLOCKED = "path blocked on the new map"
    OFF_PATH = "drone left the path"


@dataclass(frozen=True)
class Event:
    kind: EventKind
    goal: int
    """route point number, from 1"""
    detail: str = ""
    plan: Plan | None = None


@dataclass(frozen=True)
class Guidance:
    target: Point | None
    """next waypoint; None means hold position"""
    aim: Point
    """where to head now: on the segment to target, `lookahead` past the drone"""
    remaining: float
    """path length from the drone to the current route point, m"""
    finished: bool
    events: list[Event] = field(default_factory=list[Event])


class Navigator:
    """Feed it the drone position and the latest map every tick.

    Corners of the path are passed within `corner_radius`, route points within
    `tolerance`. A new Grid object counts as a map update: only then is the path
    rechecked, and a goal without a path is retried. A goal is skipped after
    `attempts` map updates without a path.
    """

    def __init__(
        self,
        planner: Planner,
        route: list[Point],
        *,
        tolerance: float,
        off_path: float,
        corner_radius: float = 0.15,
        lookahead: float = 0.5,
        attempts: int = 5,
    ) -> None:
        self.planner = planner
        self.route = route
        self.tolerance = tolerance
        self.off_path = off_path
        self.corner_radius = corner_radius
        self.lookahead = lookahead
        self.attempts = attempts

        self.goal = 0
        self.path: list[Point] | None = None
        """waypoints after the last one passed, ending at the route point"""
        self.previous: Point | None = None
        """last waypoint passed, start of the current segment"""
        self.grid: Grid | None = None
        self.failures = 0
        self.planning_time = 0.0

    @property
    def finished(self) -> bool:
        return self.goal >= len(self.route)

    def update(self, position: Point, grid: Grid) -> Guidance:
        events: list[Event] = []
        new_map = grid is not self.grid
        self.grid = grid

        if not self.finished and self.path is not None:
            self.advance(position, events)

        if not self.finished and self.path is not None:
            reason = self.replan_reason(position, grid, new_map)
            if reason is not None:
                self.plan(position, grid, events, EventKind.REPLANNED, reason)
        elif not self.finished and (new_map or self.failures == 0):
            self.plan(position, grid, events, EventKind.PLANNED, "")

        if self.finished or self.path is None:
            return Guidance(None, position, 0.0, self.finished, events)
        target = self.path[0]
        start = self.previous if self.previous is not None else position
        aim = pursuit_point(position, start, target, self.lookahead)
        remaining = math.dist(position, target) + polyline_length(self.path)
        return Guidance(target, aim, remaining, False, events)

    def advance(self, position: Point, events: list[Event]) -> None:
        assert self.path is not None
        # Cutting a corner moves toward the obstacle it bends around, so corners
        # take a smaller radius than the route point tolerance
        while len(self.path) > 1 and math.dist(position, self.path[0]) <= min(
            self.corner_radius, self.tolerance
        ):
            self.previous = self.path.pop(0)
        if len(self.path) > 1 or math.dist(position, self.path[0]) > self.tolerance:
            return
        error = math.dist(position, self.route[self.goal])
        events.append(Event(EventKind.REACHED, self.goal + 1, f"error {error:.3f} m"))
        self.next_goal()

    def replan_reason(
        self, position: Point, grid: Grid, new_map: bool
    ) -> ReplanReason | None:
        assert self.path is not None
        start = self.previous if self.previous is not None else position
        if distance_to_segment(position, start, self.path[0]) > self.off_path:
            return ReplanReason.OFF_PATH
        if new_map and not self.planner.is_clear(grid, [position, *self.path]):
            return ReplanReason.BLOCKED
        return None

    def plan(
        self,
        position: Point,
        grid: Grid,
        events: list[Event],
        kind: EventKind,
        reason: str,
    ) -> None:
        number = self.goal + 1
        try:
            plan = self.planner.plan(grid, position, self.route[self.goal])
        except NoPathError as error:
            self.path = None
            self.failures += 1
            events.append(
                Event(EventKind.NO_PATH, number, f"{error}, try {self.failures}")
            )
            if self.failures >= self.attempts:
                events.append(Event(EventKind.SKIPPED, number, str(error)))
                self.next_goal()
            return
        self.failures = 0
        self.planning_time += plan.planning_time
        self.path = plan.waypoints[1:]
        self.previous = position
        events.append(Event(kind, number, reason, plan))

    def next_goal(self) -> None:
        self.goal += 1
        self.path = None
        self.previous = None
        self.failures = 0


def polyline_length(points: list[Point]) -> float:
    return sum(math.dist(a, b) for a, b in pairwise(points))


def along_segment(point: Point, start: Point, end: Point) -> float:
    """Projection of point onto the segment, 0 at start .. 1 at end."""
    dx, dy = end[0] - start[0], end[1] - start[1]
    length_squared = dx * dx + dy * dy
    if length_squared == 0:
        return 1.0
    along = ((point[0] - start[0]) * dx + (point[1] - start[1]) * dy) / length_squared
    return max(0.0, min(1.0, along))


def at(start: Point, end: Point, fraction: float) -> Point:
    return (
        start[0] + (end[0] - start[0]) * fraction,
        start[1] + (end[1] - start[1]) * fraction,
    )


def distance_to_segment(point: Point, start: Point, end: Point) -> float:
    return math.dist(point, at(start, end, along_segment(point, start, end)))


def pursuit_point(point: Point, start: Point, end: Point, lookahead: float) -> Point:
    """Point `lookahead` further along the segment than the projection of point.

    Heading there pulls the drone back onto the segment instead of flying a
    straight line from wherever it is, which may run along an obstacle.
    """
    length = math.dist(start, end)
    if length == 0:
        return end
    fraction = along_segment(point, start, end) + lookahead / length
    return at(start, end, min(1.0, fraction))
