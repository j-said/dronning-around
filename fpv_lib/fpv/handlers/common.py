"""Helpers shared by step handlers: checks, hold and velocity commands."""

import math
from typing import cast

from fpv.drone import Drone, MissionError, Step
from fpv.frames import yaw_from_quaternion

AUTO = 3
GUIDED = 4
LAND = 9

MAVLINK_TIMEOUT = 30.0

# /odometry arrives 50 times per second
ODOMETRY_TIMEOUT = 0.5
ODOMETRY_ABORT_TIMEOUT = 5.0

ALTITUDE_GAIN = 0.8
MAX_CLIMB_SPEED = 0.5


def require_armed(drone: Drone) -> None:
    if drone.status is None or not drone.status.armed:
        raise MissionError(f"Drone disarmed unexpectedly during {drone.step.name}")


def fail_after(drone: Drone, message: str, timeout: float = MAVLINK_TIMEOUT) -> None:
    if drone.time_in_step() > timeout:
        raise MissionError(message)


def distance_to_target(drone: Drone) -> float:
    """2D: x y"""
    x, y, _ = drone.position()
    return math.hypot(drone.target[0] - x, drone.target[1] - y)


def body_yaw(drone: Drone) -> float:
    """Heading of the body in the /odometry frame, rad."""
    q = drone.current_odometry().pose.pose.orientation
    w, x, y, z = (cast(float, value) for value in (q.w, q.x, q.y, q.z))
    return yaw_from_quaternion(w, x, y, z)


def altitude_correction(drone: Drone) -> float:
    error = drone.target[2] - drone.position()[2]
    return max(-MAX_CLIMB_SPEED, min(MAX_CLIMB_SPEED, ALTITUDE_GAIN * error))


def hold(drone: Drone) -> None:
    drone.publish_velocity(0.0, 0.0, altitude_correction(drone))


def fly_towards(drone: Drone, point: tuple[float, float], speed: float) -> None:
    """Horizontal speed towards point (/odometry frame), altitude kept at target."""
    x, y, _ = drone.position()
    error_x, error_y = point[0] - x, point[1] - y
    distance = math.hypot(error_x, error_y)
    if distance < 1e-6:
        hold(drone)
        return
    drone.publish_velocity(
        speed * error_x / distance,
        speed * error_y / distance,
        altitude_correction(drone),
    )


def stale_odometry(drone: Drone, abort: Step) -> tuple[bool, Step | None]:
    age = drone.odometry_age()

    if age <= ODOMETRY_TIMEOUT:
        return False, None

    drone.publish_velocity(0.0, 0.0, 0.0)
    drone.get_logger().warn(
        "Odometry lost, holding position", throttle_duration_sec=2.0
    )

    if age > ODOMETRY_ABORT_TIMEOUT:
        drone.get_logger().error("Odometry not restored, aborting")
        return True, abort

    return True, None
