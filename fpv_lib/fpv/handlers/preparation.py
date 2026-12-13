"""Before takeoff: ArduPilot services, pre-arm check, flight mode, arming."""

from ardupilot_msgs.srv import ArmMotors, ModeSwitch
from std_srvs.srv import Trigger

from fpv.drone import Drone, Handler, MissionError, Step


def wait_for_system(then: Step) -> Handler:
    def handler(drone: Drone) -> Step | None:
        if drone.status is None or drone.odometry is None:
            return None

        if not drone.services_ready():
            return None

        drone.get_logger().info("ArduPilot and all services are available")
        return then

    return handler


def prearm_check(then: Step) -> Handler:
    def handler(drone: Drone) -> Step | None:
        response: Trigger.Response | None = drone.request(
            drone.prearm_client, Trigger.Request()
        )

        if response is None:
            return None

        if not response.success:
            raise MissionError(f"Pre-arm check failed: {response.message}")

        drone.get_logger().info(f"Pre-arm check passed: {response.message}")
        return then

    return handler


def set_mode(mode: int, then: Step) -> Handler:
    def handler(drone: Drone) -> Step | None:
        response: ModeSwitch.Response | None = drone.request(
            drone.mode_client, ModeSwitch.Request(mode=mode)
        )

        if response is None:
            return None

        if not response.status or response.curr_mode != mode:
            raise MissionError(
                f"Could not enable mode {mode}, current mode: {response.curr_mode}"
            )

        drone.get_logger().info(f"Flight mode {mode} enabled")
        return then

    return handler


def arm(then: Step) -> Handler:
    def handler(drone: Drone) -> Step | None:
        response: ArmMotors.Response | None = drone.request(
            drone.arm_client, ArmMotors.Request(arm=True)
        )

        if response is None:
            return None

        if not response.result:
            raise MissionError("ArduPilot rejected the arming request")

        drone.get_logger().info("Motors armed")
        return then

    return handler
