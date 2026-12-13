from fpv.drone import Drone, Handler, Step
from fpv.handlers.common import ODOMETRY_TIMEOUT


def wait_for_landing(then: Step) -> Handler:
    def handler(drone: Drone) -> Step | None:
        if drone.status is None or drone.status.flying:
            return None

        if drone.odometry_age() > ODOMETRY_TIMEOUT:
            drone.get_logger().info("Landed, position unknown: no odometry")
            return then

        x, y, z = drone.position()
        drone.get_logger().info(f"Landed at x={x:.2f}, y={y:.2f}, altitude {z:.2f} m")
        return then

    return handler
