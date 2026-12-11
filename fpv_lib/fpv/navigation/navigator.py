"""Route following on a changing map: where to fly now, when to stop and replan.

Modes, one transition per update:
  PLANNING  -> FOLLOWING   path found
            -> FAILED      no path for no_path_timeout
  FOLLOWING -> ARRIVING    route point within tolerance
            -> STOPPING    path blocked on the map or by LiDAR
  ARRIVING  -> PLANNING    stopped: point recorded, next point (or DONE)
  STOPPING  -> PLANNING    stopped
"""

import math
from dataclasses import dataclass, field
from enum import StrEnum

from fpv.navigation.geometry import distance_to_segment, polyline_length, pursuit_point
from fpv.planning.grid import Grid, Point
from fpv.planning.planner import NoPathError, Plan, Planner


class Mode(StrEnum):
    PLANNING = "planning"
    """holding, waiting for a path to the current route point"""
    FOLLOWING = "following"
    ARRIVING = "arriving"
    """at the route point, holding until the drone stops"""
    STOPPING = "stopping"
    """path blocked, holding until the drone stops"""
    DONE = "done"
    FAILED = "failed"


class EventKind(StrEnum):
    PLANNED = "planned"
    REPLANNED = "replanned"
    BLOCKED = "blocked"
    NO_PATH = "no path"
    REACHED = "reached"
    FAILED = "failed"


class Reason(StrEnum):
    MAP = "path blocked on the new map"
    LIDAR = "obstacle ahead on LiDAR"
    OFF_PATH = "drone left the path"


@dataclass(frozen=True)
class Event:
    kind: EventKind
    goal: int
    """route point number, from 1"""
    detail: str = ""
    plan: Plan | None = None
    error: float | None = None
    """REACHED: distance to the route point after stopping, m"""


@dataclass(frozen=True)
class Guidance:
    mode: Mode
    target: Point | None
    """next waypoint while FOLLOWING; otherwise None: hold position"""
    aim: Point
    """where to head now: on the segment to target, `lookahead` past the drone"""
    remaining: float
    """path length from the drone to the current route point, m"""
    events: list[Event] = field(default_factory=list[Event])


@dataclass(frozen=True)
class NavigatorSettings:
    tolerance: float
    """route point reached within this distance, m"""
    off_path: float
    """replan when the drone is this far from the current segment, m"""
    no_path_timeout: float
    """fail when a route point has no path for this long, s"""
    stop_speed: float = 0.1
    """m/s: below it the drone counts as stopped"""
    corner_radius: float = 0.15
    """m: corners are passed closer than route points, cutting them nears walls"""
    lookahead: float = 0.5
    """m"""


class Navigator:
    """Call update() every tick with the drone state and the latest map.

    A new Grid object counts as a map update: only then is the path rechecked
    and a route point without a path retried.
    """

    def __init__(
        self, planner: Planner, route: list[Point], settings: NavigatorSettings
    ) -> None:
        self.planner = planner
        self.route = route
        self.settings = settings

        self.mode = Mode.PLANNING if route else Mode.DONE
        self.goal = 0
        """index of the current route point"""
        self.path: list[Point] = []
        """waypoints still ahead, ending at the route point"""
        self.previous: Point | None = None
        """start of the current segment"""
        self.grid: Grid | None = None
        self.waiting_since: float | None = None
        """when the current route point was left without a path"""
        self.reason: Reason | None = None
        """why the path is being replaced"""
        self.events: list[Event] = []
        self.planning_time = 0.0
        self.replans = 0

    def update(self, position: Point, speed: float, grid: Grid, now: float) -> Guidance:
        self.events = []
        map_changed = grid is not self.grid
        self.grid = grid
        stopped = speed <= self.settings.stop_speed

        match self.mode:
            case Mode.FOLLOWING:
                self.follow(position, stopped, map_changed, now)
            case Mode.ARRIVING if stopped:
                self.arrive(position, now)
            case Mode.STOPPING if stopped:
                self.plan(position, now)
            case Mode.PLANNING if map_changed:
                self.plan(position, now)
            case _:
                pass
        return self.guidance(position)

    def stop(self, reason: Reason) -> list[Event]:
        """Stop and replan once stopped, e.g. on a LiDAR warning."""
        if self.mode is not Mode.FOLLOWING:
            return []
        self.mode = Mode.STOPPING
        self.reason = reason
        return [Event(EventKind.BLOCKED, self.goal + 1, reason)]

    # --- modes ---

    def follow(
        self, position: Point, stopped: bool, map_changed: bool, now: float
    ) -> None:
        self.pass_corners(position)
        if self.at_route_point(position):
            self.mode = Mode.ARRIVING
            if stopped:
                self.arrive(position, now)
        elif self.off_path(position):
            self.reason = Reason.OFF_PATH
            self.plan(position, now)
        elif map_changed and not self.path_clear(position):
            self.events += self.stop(Reason.MAP)

    def arrive(self, position: Point, now: float) -> None:
        error = math.dist(position, self.route[self.goal])
        self.emit(EventKind.REACHED, f"error {error:.3f} m", error=error)
        self.goal += 1
        self.path, self.previous, self.reason = [], None, None
        if self.goal == len(self.route):
            self.mode = Mode.DONE
        else:
            self.plan(position, now)

    def plan(self, position: Point, now: float) -> None:
        """Path to the current route point from here; FAILED after the timeout."""
        if self.waiting_since is None:
            self.waiting_since = now
        try:
            plan = self.planner.plan(self.grid_now(), position, self.route[self.goal])
        except NoPathError as error:
            self.no_path(str(error), now - self.waiting_since)
            return

        self.planning_time += plan.planning_time
        if self.reason is None:
            self.emit(EventKind.PLANNED, plan=plan)
        else:
            self.replans += 1
            self.emit(EventKind.REPLANNED, self.reason, plan=plan)
        self.mode = Mode.FOLLOWING
        self.path = plan.waypoints[1:]
        self.previous = position
        self.waiting_since, self.reason = None, None

    def no_path(self, error: str, waited: float) -> None:
        self.emit(EventKind.NO_PATH, f"{error}, {waited:.1f} s")
        if waited >= self.settings.no_path_timeout:
            self.mode = Mode.FAILED
            self.emit(EventKind.FAILED, f"no path for {waited:.1f} s")
        else:
            self.mode = Mode.PLANNING

    # --- checks while following ---

    def pass_corners(self, position: Point) -> None:
        radius = min(self.settings.corner_radius, self.settings.tolerance)
        while len(self.path) > 1 and math.dist(position, self.path[0]) <= radius:
            self.previous = self.path.pop(0)

    def at_route_point(self, position: Point) -> bool:
        return (
            len(self.path) == 1
            and math.dist(position, self.path[0]) <= self.settings.tolerance
        )

    def off_path(self, position: Point) -> bool:
        start = self.previous or position
        return (
            distance_to_segment(position, start, self.path[0]) > self.settings.off_path
        )

    def path_clear(self, position: Point) -> bool:
        return self.planner.is_clear(self.grid_now(), [position, *self.path])

    # --- output ---

    def guidance(self, position: Point) -> Guidance:
        if self.mode is not Mode.FOLLOWING:
            return Guidance(self.mode, None, position, 0.0, self.events)
        target = self.path[0]
        aim = pursuit_point(
            position, self.previous or position, target, self.settings.lookahead
        )
        remaining = math.dist(position, target) + polyline_length(self.path)
        return Guidance(self.mode, target, aim, remaining, self.events)

    def emit(
        self,
        kind: EventKind,
        detail: str = "",
        plan: Plan | None = None,
        error: float | None = None,
    ) -> None:
        self.events.append(Event(kind, self.goal + 1, detail, plan, error))

    def grid_now(self) -> Grid:
        assert self.grid is not None, "update() sets the grid first"
        return self.grid
