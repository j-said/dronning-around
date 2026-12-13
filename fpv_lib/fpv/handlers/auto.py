"""Flight controlled by ArduPilot in AUTO: the node only watches it."""

from fpv.drone import Drone, Handler, Step
from fpv.handlers.common import fail_after, require_armed
from fpv.handlers.landing import wait_for_landing


def wait_for_airborne(then: Step, abort: Step, timeout: float = 30.0) -> Handler:
    def handler(drone: Drone) -> Step | None:
        require_armed(drone)

        if drone.status is not None and drone.status.flying:
            drone.get_logger().info("Airborne")
            return then

        if drone.time_in_step() > timeout:
            drone.get_logger().error("Vehicle did not take off")
            return abort

        return None

    return handler


def follow_mission(then: Step, abort: Step, timeout: float = 600.0) -> Handler:
    landed = wait_for_landing(then)

    def handler(drone: Drone) -> Step | None:
        next_step = landed(drone)
        if next_step is not None:
            return next_step

        if drone.time_in_step() > timeout:
            drone.get_logger().error("Mission did not finish in time")
            return abort

        x, y, z = drone.position()
        drone.get_logger().info(
            f"x={x:.1f}, y={y:.1f}, altitude {z:.1f} m, "
            f"speed {drone.horizontal_speed():.1f} m/s",
            throttle_duration_sec=2.0,
        )
        return None

    return handler


def wait_for_disarm(then: Step, timeout: float = 30.0) -> Handler:
    def handler(drone: Drone) -> Step | None:
        if drone.status is not None and not drone.status.armed:
            drone.get_logger().info("Disarmed")
            return then

        fail_after(drone, "Vehicle landed but did not disarm", timeout)
        return None

    return handler
