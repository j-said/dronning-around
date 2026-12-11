"""Individual assignment: route, algorithm and limits from config/variant_*.yaml."""

from dataclasses import dataclass
from enum import StrEnum
from pathlib import Path
from typing import Any, cast

import yaml

from fpv.frames import task_offset_to_odometry
from fpv.navigation.navigator import NavigatorSettings
from fpv.navigation.safety import Guard
from fpv.planning.planner import PlannerSettings
from fpv.planning.search import Algorithm
from fpv.planning.smoothing import Smoothing

type Point = tuple[float, float]

MIN_ROUTE_POINTS = 4
MIN_SAFE_DISTANCE = 0.3
SPEED_RANGE = (0.3, 1.0)


@dataclass(frozen=True)
class Variant:
    number: int
    route: list[Point]
    """Offsets from the start position in the task frame, m."""
    algorithm: Algorithm
    smoothing: Smoothing
    unknown_cost: float
    safe_distance: float
    max_speed: float
    tolerance: float
    critical_distance: float
    no_path_timeout: float
    altitude: float
    world: str
    start: Point
    """World position of the drone before takeoff, m."""

    @classmethod
    def load(cls, path: Path) -> "Variant":
        data = cast(dict[str, Any], yaml.safe_load(path.read_text()))
        try:
            planner = cast(dict[str, Any], data["planner"])
            start_x, start_y = (float(value) for value in data["start"])
            variant = cls(
                number=int(data["variant"]),
                route=[(float(dx), float(dy)) for dx, dy in data["route"]],
                algorithm=parse(Algorithm, planner["algorithm"], "algorithm"),
                smoothing=parse(Smoothing, planner["smoothing"], "smoothing"),
                unknown_cost=float(planner["unknown_cost"]),
                safe_distance=float(data["safe_distance"]),
                max_speed=float(data["max_speed"]),
                tolerance=float(data["tolerance"]),
                critical_distance=float(data["critical_distance"]),
                no_path_timeout=float(data["no_path_timeout"]),
                altitude=float(data["altitude"]),
                world=str(data["world"]),
                start=(start_x, start_y),
            )
        except KeyError as error:
            raise ValueError(f"{path.name}: missing {error.args[0]}") from error
        variant.validate()
        return variant

    def validate(self) -> None:
        low, high = SPEED_RANGE
        checks = [
            (len(self.route) >= MIN_ROUTE_POINTS, "route needs at least 4 points"),
            (self.safe_distance >= MIN_SAFE_DISTANCE, "safe_distance must be >= 0.3 m"),
            (low <= self.max_speed <= high, "max_speed must be within 0.3-1.0 m/s"),
            (self.tolerance > 0, "tolerance must be positive"),
            (
                0 < self.critical_distance < self.safe_distance,
                "critical_distance must be within 0..safe_distance",
            ),
            (self.no_path_timeout > 0, "no_path_timeout must be positive"),
            (self.unknown_cost >= 1, "unknown_cost must be >= 1"),
        ]
        for passed, message in checks:
            if not passed:
                raise ValueError(message)

    def planner_settings(self) -> PlannerSettings:
        return PlannerSettings.for_algorithm(
            self.algorithm, self.smoothing, self.safe_distance, self.unknown_cost
        )

    def navigator_settings(self) -> NavigatorSettings:
        return NavigatorSettings(
            tolerance=self.tolerance,
            off_path=self.safe_distance / 2,
            no_path_timeout=self.no_path_timeout,
        )

    def guard(self) -> Guard:
        return Guard(self.critical_distance)

    def route_points(self) -> list[Point]:
        """Route in the world (/odometry) frame."""
        home = (*self.start, 0.0)
        points = [task_offset_to_odometry(home, dx, dy, 0.0) for dx, dy in self.route]
        return [(x, y) for x, y, _ in points]


def parse[E: StrEnum](kind: type[E], value: object, key: str) -> E:
    try:
        return kind(str(value))
    except ValueError:
        choices = ", ".join(member.value for member in kind)
        raise ValueError(f"{key} must be one of {choices}, got {value}") from None
