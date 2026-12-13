"""Route telemetry: FlightLog rows, /path and the ROS log, in the map frame."""

import math

from fpv.drone import Drone
from fpv.links.flight_log import FlightLog, Value
from fpv.links.map import MapLink
from fpv.navigation.navigator import Event, EventKind, Guidance
from fpv.navigation.safety import Scan
from fpv.planning.grid import Point


def record_track(
    drone: Drone,
    *,
    goal: int,
    position: Point,
    altitude: float,
    speed: float,
    scan: Scan,
    guidance: Guidance,
) -> None:
    """goal: route point number, from 1."""
    x, y = position
    target_x, target_y = guidance.target or (math.nan, math.nan)
    nearest = scan.nearest()
    drone.link(FlightLog).record(
        {
            "x": f"{x:.3f}",
            "y": f"{y:.3f}",
            "z": f"{altitude:.3f}",
            "speed": f"{speed:.3f}",
            "goal": goal,
            "mode": guidance.mode,
            "target_x": f"{target_x:.3f}",
            "target_y": f"{target_y:.3f}",
            "lidar_min": f"{nearest:.3f}" if nearest is not None else "",
        }
    )
    drone.get_logger().info(
        f"P{goal} {guidance.mode}: x={x:.2f}, y={y:.2f}, "
        f"{guidance.remaining:.2f} m left, speed {speed:.2f} m/s",
        throttle_duration_sec=2.0,
    )


def record_events(drone: Drone, events: list[Event], position: Point) -> None:
    for event in events:
        plan = event.plan
        if plan is not None:
            drone.link(MapLink).publish_path(plan.waypoints, drone.target[2])
        log_event(drone, event)

        row: dict[str, Value] = {
            "x": f"{position[0]:.3f}",
            "y": f"{position[1]:.3f}",
            "goal": event.goal,
            "event": event.kind,
            "detail": event.detail,
        }
        if plan is not None:
            row |= {
                "length": f"{plan.length:.3f}",
                "expanded": plan.expanded,
                "diagonal": plan.diagonal_moves,
                "straight": plan.straight_moves,
                "turns": plan.turns,
                "planning_ms": f"{plan.planning_time * 1000:.1f}",
            }
        if event.error is not None:
            row["error"] = f"{event.error:.3f}"
        drone.link(FlightLog).event(row)


def log_event(drone: Drone, event: Event) -> None:
    text = f"P{event.goal} {event.kind}"
    if event.plan is not None:
        plan = event.plan
        text += f": {plan.length:.2f} m, {plan.turns} turns, {plan.expanded} cells"
    if event.detail:
        text += f" ({event.detail})"
    match event.kind:
        case EventKind.NO_PATH | EventKind.FAILED | EventKind.BLOCKED:
            drone.get_logger().warn(text)
        case _:
            drone.get_logger().info(text)
