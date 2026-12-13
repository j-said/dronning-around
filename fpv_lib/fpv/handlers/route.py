"""Route flight with replanning on a live map and a LiDAR guard.

Needs MapLink, ScanLink and FlightLog. The navigator works in the map frame,
velocity commands go out in odom.
"""

import time
from dataclasses import dataclass

from fpv.drone import Drone, Step
from fpv.frames import Transform2D
from fpv.handlers.common import (
    body_yaw,
    fly_towards,
    hold,
    require_armed,
    stale_odometry,
)
from fpv.handlers.route_log import record_events, record_track
from fpv.links.map import MapLink
from fpv.links.scan import ScanLink
from fpv.navigation.geometry import direction
from fpv.navigation.navigator import Guidance, Mode, Navigator, Reason
from fpv.navigation.safety import Guard, Scan
from fpv.planning.grid import Grid, Point

GAIN = 0.6  # 1/s, speed per metre left to the route point
STALE_SCAN = 1.0  # s
LOST_TIMEOUT = 10.0  # s without map, map -> odom or LiDAR: abort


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
    """Handler of one step: its tick is called by the Drone like any handler.

    A gap in /map, map -> odom or /scan is timed here (lost_since) and not by a
    separate waiting step: a flickering /scan would otherwise switch steps and
    log the switch on every gap.
    """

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

        inputs = read(drone)
        if inputs is None:
            return self.wait_for_inputs(drone)
        self.lost_since = None

        guidance = self.navigator.update(
            inputs.position, inputs.speed, inputs.grid, time.monotonic()
        )
        guidance = self.check_lidar(drone, inputs, guidance)
        record_events(drone, guidance.events, inputs.position)
        record_track(
            drone,
            goal=self.navigator.goal + 1,
            position=inputs.position,
            altitude=inputs.altitude,
            speed=inputs.speed,
            scan=inputs.scan,
            guidance=guidance,
        )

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

    def wait_for_inputs(self, drone: Drone) -> Step | None:
        """Hold while /map, map -> odom or /scan is missing; abort if it lasts."""
        hold(drone)
        now = time.monotonic()
        if self.lost_since is None:
            self.lost_since = now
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


def read(drone: Drone) -> Inputs | None:
    """None while /map, map -> odom or a fresh /scan is missing."""
    map_link, scan_link = drone.link(MapLink), drone.link(ScanLink)
    grid, odom_in_map, scan = map_link.grid, map_link.odom_in_map(), scan_link.scan
    if grid is None or odom_in_map is None or scan is None:
        return None
    if scan_link.age() > STALE_SCAN:
        return None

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
