"""GUIDED flight: takeoff, hover and flight to drone.target."""

from collections.abc import Callable

from ardupilot_msgs.srv import Takeoff

from fpv.drone import Drone, Handler, MissionError, Position, Step
from fpv.handlers.common import (
    distance_to_target,
    fly_towards,
    hold,
    require_armed,
    stale_odometry,
)

# --- takeoff and hover ---


def take_off(altitude: float, then: Step) -> Handler:
    def handler(drone: Drone) -> Step | None:
        if drone.entering():
            drone.home = drone.position()
            x, y, z = drone.home
            drone.target = (x, y, z + altitude)

        response: Takeoff.Response | None = drone.request(
            drone.takeoff_client, Takeoff.Request(alt=float(altitude))
        )

        if response is None:
            return None

        if not response.status:
            raise MissionError("ArduPilot rejected the takeoff request")

        drone.get_logger().info(f"Takeoff to {altitude:.1f} m accepted")
        return then

    return handler


def climb(
    then: Step, abort: Step, tolerance: float = 0.15, timeout: float = 30.0
) -> Handler:
    def handler(drone: Drone) -> Step | None:
        require_armed(drone)

        altitude = drone.position()[2]

        if drone.target[2] - altitude <= tolerance:
            drone.get_logger().info(f"Altitude reached: {altitude:.2f} m")
            return then

        if drone.time_in_step() > timeout:
            drone.get_logger().error(f"Altitude not reached, current: {altitude:.2f} m")
            return abort

        return None

    return handler


def hover(duration: float, then: Step) -> Handler:
    def handler(drone: Drone) -> Step | None:
        require_armed(drone)

        if drone.time_in_step() >= duration:
            drone.get_logger().info(f"Hovered for {duration:.1f} s")
            return then

        return None

    return handler


# --- flight to drone.target ---


def aim(compute_target: Callable[[Position], Position], then: Step) -> Handler:
    def handler(drone: Drone) -> Step | None:
        drone.target = compute_target(drone.home)

        drone.get_logger().info(
            f"Start position: x={drone.home[0]:.2f}, y={drone.home[1]:.2f}"
        )
        drone.get_logger().info(
            f"Target position: x={drone.target[0]:.2f}, y={drone.target[1]:.2f}, "
            f"z={drone.target[2]:.2f}"
        )
        return then

    return handler


def fly_to_target(
    *,
    then: Step,
    abort: Step,
    max_speed: float = 1.0,
    gain: float = 0.6,
    arrival_radius: float = 0.08,
    arrival_speed: float = 0.1,
    timeout: float = 120.0,
) -> Handler:
    def handler(drone: Drone) -> Step | None:
        require_armed(drone)

        stale, next_step = stale_odometry(drone, abort)
        if stale:
            return next_step

        if drone.time_in_step() > timeout:
            drone.get_logger().error("Target was not reached in time")
            return abort

        x, y, _ = drone.position()
        distance = distance_to_target(drone)
        speed = drone.horizontal_speed()

        if distance <= arrival_radius and speed <= arrival_speed:
            hold(drone)
            drone.get_logger().info(f"Target reached, distance {distance:.2f} m")
            return then

        # Far from the target the speed is capped by max_speed, nearby it decreases
        fly_towards(drone, drone.target[:2], min(max_speed, gain * distance))

        drone.get_logger().info(
            f"x={x:.2f}, y={y:.2f}, distance {distance:.2f} m, speed {speed:.2f} m/s",
            throttle_duration_sec=1.0,
        )
        return None

    return handler


def stop_at_target(
    *,
    then: Step,
    retry: Step,
    abort: Step,
    settle: float = 2.0,
    tolerance: float = 0.2,
    arrival_speed: float = 0.1,
) -> Handler:

    def handler(drone: Drone) -> Step | None:
        require_armed(drone)

        stale, next_step = stale_odometry(drone, abort)
        if stale:
            return next_step

        hold(drone)

        if drone.time_in_step() < settle:
            return None

        if drone.horizontal_speed() > arrival_speed:
            return None

        x, y, _ = drone.position()
        error = distance_to_target(drone)

        if error > tolerance:
            drone.get_logger().warn(f"Drifted {error:.2f} m from target, correcting")
            return retry

        drone.arrival_error = error
        drone.get_logger().info(f"Position before landing: x={x:.2f}, y={y:.2f}")
        drone.get_logger().info(
            f"Positioning error: {error:.3f} m (tolerance {tolerance:.2f} m)"
        )
        return then

    return handler
