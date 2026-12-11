"""Route flight with replanning on a live map and a LiDAR guard.

Needs MapLink, ScanLink and FlightLog. The navigator works in the map frame,
velocity commands go out in odom.
"""

import math
import time
from dataclasses import dataclass
from enum import Enum, auto
from typing import cast

from fpv.drone import Drone, Mission, Phase, Step
from fpv.frames import Transform2D, yaw_from_quaternion
from fpv.handlers import altitude_correction, hold, require_armed, stale_odometry
from fpv.links.flight_log import FlightLog
from fpv.links.map import MapLink
from fpv.links.scan import ScanLink
from fpv.navigation.navigator import Event, EventKind, Guidance, Mode, Navigator, Reason
from fpv.navigation.safety import Guard, Scan
from fpv.planning.grid import Grid, Point

GAIN = 0.6  # 1/s, speed per metre left to the route point
STALE_SCAN = 1.0  # s
LOST_TIMEOUT = 10.0  # s without map, map -> odom or LiDAR: abort


class RouteStep(Enum):
    FOLLOW = auto()


def follow_route(navigator: Navigator, max_speed: float, guard: Guard) -> Phase:
    def phase(then: Step, abort: Step) -> Mission:
        follower = RouteFollower(navigator, max_speed, guard, then, abort)
        return {RouteStep.FOLLOW: follower.tick}

    return phase


@dataclass(frozen=True)
class Inputs:
    """Everything one tick needs, in the map frame."""

    grid: Grid
    odom_in_map: Transform2D
    scan: Scan
    position: Point
    yaw: float
    altitude: float
    speed: float


class RouteFollower:
    def __init__(
        self,
        navigator: Navigator,
        max_speed: float,
        guard: Guard,
        then: Step,
        abort: Step,
    ) -> None:
        self.navigator = navigator
        self.max_speed = max_speed
        self.guard = guard
        self.then = then
        self.abort = abort
        self.lost_since: float | None = None

    def tick(self, drone: Drone) -> Step | None:
        require_armed(drone)
        stale, next_step = stale_odometry(drone, self.abort)
        if stale:
            return next_step

        inputs = self.read(drone)
        if inputs is None:
            return self.wait_for_inputs(drone)

        guidance = self.navigator.update(
            inputs.position, inputs.speed, inputs.grid, time.monotonic()
        )
        guidance = self.check_lidar(drone, inputs, guidance)
        record_events(drone, guidance.events, inputs.position)
        self.record_track(drone, inputs, guidance)

        match guidance.mode:
            case Mode.DONE:
                hold(drone)
                drone.get_logger().info(
                    f"Route finished: {self.navigator.replans} replans, "
                    f"planning took {self.navigator.planning_time * 1000:.0f} ms"
                )
                return self.then
            case Mode.FAILED:
                hold(drone)
                drone.get_logger().error("No path to the route point, aborting")
                return self.abort
            case Mode.FOLLOWING:
                self.fly(drone, inputs, guidance)
            case _:
                hold(drone)
        return None

    def read(self, drone: Drone) -> Inputs | None:
        map_link, scan_link = drone.link(MapLink), drone.link(ScanLink)
        grid, odom_in_map, scan = map_link.grid, map_link.odom_in_map(), scan_link.scan
        if grid is None or odom_in_map is None or scan is None:
            return None
        if scan_link.age() > STALE_SCAN:
            return None
        self.lost_since = None

        x, y, z = drone.position()
        return Inputs(
            grid=grid,
            odom_in_map=odom_in_map,
            scan=scan,
            position=odom_in_map.apply((x, y)),
            yaw=body_yaw(drone) + odom_in_map.yaw,
            altitude=z,
            speed=drone.horizontal_speed(),
        )

    def wait_for_inputs(self, drone: Drone) -> Step | None:
        """Hold while /map, map -> odom or /scan is missing; abort if it lasts."""
        hold(drone)
        now = time.monotonic()
        self.lost_since = self.lost_since or now
        drone.get_logger().warn(
            "Holding: waiting for /map, map -> odom and /scan",
            throttle_duration_sec=2.0,
        )
        if now - self.lost_since > LOST_TIMEOUT:
            drone.get_logger().error("Map, transform or LiDAR lost, aborting")
            return self.abort
        return None

    def check_lidar(self, drone: Drone, inputs: Inputs, guidance: Guidance) -> Guidance:
        """Stop when LiDAR sees an obstacle ahead the map does not show yet."""
        if guidance.mode is not Mode.FOLLOWING:
            return guidance
        heading = direction(inputs.position, guidance.aim) - inputs.yaw
        obstacle = self.guard.obstacle_ahead(inputs.scan, heading, inputs.speed)
        if obstacle is None:
            return guidance
        drone.get_logger().warn(f"LiDAR: obstacle {obstacle:.2f} m ahead")
        events = [*guidance.events, *self.navigator.stop(Reason.LIDAR)]
        return Guidance(Mode.STOPPING, None, inputs.position, 0.0, events)

    def fly(self, drone: Drone, inputs: Inputs, guidance: Guidance) -> None:
        assert guidance.target is not None
        to_odom = inputs.odom_in_map.inverse()
        drone.target = (*to_odom.apply(guidance.target), drone.target[2])
        speed = min(self.max_speed, GAIN * guidance.remaining)
        fly_towards(drone, to_odom.apply(guidance.aim), speed)

    def record_track(self, drone: Drone, inputs: Inputs, guidance: Guidance) -> None:
        x, y = inputs.position
        target_x, target_y = guidance.target or (math.nan, math.nan)
        nearest = inputs.scan.nearest()
        goal = self.navigator.goal + 1
        drone.link(FlightLog).record(
            [
                f"{x:.3f}",
                f"{y:.3f}",
                f"{inputs.altitude:.3f}",
                f"{inputs.speed:.3f}",
                goal,
                guidance.mode,
                f"{target_x:.3f}",
                f"{target_y:.3f}",
                f"{nearest:.3f}" if nearest is not None else "",
            ]
        )
        drone.get_logger().info(
            f"P{goal} {guidance.mode}: x={x:.2f}, y={y:.2f}, "
            f"{guidance.remaining:.2f} m left, speed {inputs.speed:.2f} m/s",
            throttle_duration_sec=2.0,
        )


def direction(start: Point, end: Point) -> float:
    return math.atan2(end[1] - start[1], end[0] - start[0])


def body_yaw(drone: Drone) -> float:
    q = drone.current_odometry().pose.pose.orientation
    w, x, y, z = (cast(float, value) for value in (q.w, q.x, q.y, q.z))
    return yaw_from_quaternion(w, x, y, z)


def fly_towards(drone: Drone, aim: Point, speed: float) -> None:
    x, y, _ = drone.position()
    distance = math.hypot(aim[0] - x, aim[1] - y)
    if distance < 1e-6:
        hold(drone)
        return
    drone.publish_velocity(
        speed * (aim[0] - x) / distance,
        speed * (aim[1] - y) / distance,
        altitude_correction(drone),
    )


def record_events(drone: Drone, events: list[Event], position: Point) -> None:
    for event in events:
        plan = event.plan
        if plan is not None:
            drone.link(MapLink).publish_path(plan.waypoints, drone.target[2])
        log_event(drone, event)
        drone.link(FlightLog).event(
            [
                f"{position[0]:.3f}",
                f"{position[1]:.3f}",
                event.goal,
                event.kind,
                event.detail,
                f"{plan.length:.3f}" if plan else "",
                plan.expanded if plan else "",
                plan.diagonal_moves if plan else "",
                plan.straight_moves if plan else "",
                plan.turns if plan else "",
                f"{plan.planning_time * 1000:.1f}" if plan else "",
                f"{event.error:.3f}" if event.error is not None else "",
            ]
        )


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
