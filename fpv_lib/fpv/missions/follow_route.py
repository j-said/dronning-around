"""Route flight with replanning on a live map."""

import math
from enum import Enum, auto

from fpv.drone import Drone, Handler, Mission, Phase, Step
from fpv.handlers import altitude_correction, hold, require_armed, stale_odometry
from fpv.links.flight_log import FlightLog
from fpv.links.map import MapLink
from fpv.navigation.navigator import Event, EventKind, Guidance, Navigator

MAP_TIMEOUT = 10.0  # s
ROUTE_TIMEOUT = 600.0  # s
GAIN = 0.6  # 1/s, speed per metre left to the route point


class RouteStep(Enum):
    FOLLOW = auto()


def follow_route(navigator: Navigator, max_speed: float) -> Phase:
    """Flies navigator.route on the MapLink map; needs MapLink and FlightLog."""

    def phase(then: Step, abort: Step) -> Mission:
        return {RouteStep.FOLLOW: follow(navigator, max_speed, then, abort)}

    return phase


def follow(navigator: Navigator, max_speed: float, then: Step, abort: Step) -> Handler:
    def handler(drone: Drone) -> Step | None:
        require_armed(drone)
        stale, next_step = stale_odometry(drone, abort)
        if stale:
            return next_step

        grid = drone.link(MapLink).grid
        if grid is None:
            hold(drone)
            if drone.time_in_step() > MAP_TIMEOUT:
                drone.get_logger().error("No /map, aborting")
                return abort
            return None
        if drone.time_in_step() > ROUTE_TIMEOUT:
            drone.get_logger().error("Route not finished in time")
            return abort

        x, y, z = drone.position()
        guidance = navigator.update((x, y), grid)
        report(drone, guidance)

        if guidance.finished:
            hold(drone)
            drone.get_logger().info(
                f"Route finished, planning took {navigator.planning_time * 1000:.0f} ms"
            )
            return then

        speed = drone.horizontal_speed()
        if guidance.target is None:
            hold(drone)
            target = (math.nan, math.nan)
        else:
            target = guidance.target
            drone.target = (*target, drone.target[2])
            fly_towards(drone, guidance.aim, min(max_speed, GAIN * guidance.remaining))

        drone.link(FlightLog).record(
            [
                f"{x:.3f}",
                f"{y:.3f}",
                f"{z:.3f}",
                f"{speed:.3f}",
                navigator.goal + 1,
                f"{target[0]:.3f}",
                f"{target[1]:.3f}",
            ]
        )
        drone.get_logger().info(
            f"P{navigator.goal + 1}: x={x:.2f}, y={y:.2f}, "
            f"{guidance.remaining:.2f} m left, speed {speed:.2f} m/s",
            throttle_duration_sec=2.0,
        )
        return None

    return handler


def fly_towards(drone: Drone, target: tuple[float, float], speed: float) -> None:
    x, y, _ = drone.position()
    error_x, error_y = target[0] - x, target[1] - y
    distance = math.hypot(error_x, error_y)
    if distance < 1e-6:
        hold(drone)
        return
    drone.publish_velocity(
        speed * error_x / distance,
        speed * error_y / distance,
        altitude_correction(drone),
    )


def report(drone: Drone, guidance: Guidance) -> None:
    x, y, _ = drone.position()
    for event in guidance.events:
        log_event(drone, event)
        plan = event.plan
        drone.link(FlightLog).event(
            [
                f"{x:.3f}",
                f"{y:.3f}",
                event.goal,
                event.kind,
                event.detail,
                f"{plan.length:.3f}" if plan else "",
                plan.expanded if plan else "",
            ]
        )
        if plan is not None:
            drone.link(MapLink).publish_path(plan.waypoints, drone.target[2])


def log_event(drone: Drone, event: Event) -> None:
    text = f"P{event.goal} {event.kind}"
    if event.plan is not None:
        text += (
            f": {event.plan.length:.2f} m, {event.plan.turns} turns, "
            f"{event.plan.expanded} cells expanded"
        )
    if event.detail:
        text += f" ({event.detail})"
    if event.kind in (EventKind.NO_PATH, EventKind.SKIPPED):
        drone.get_logger().warn(text)
    else:
        drone.get_logger().info(text)
