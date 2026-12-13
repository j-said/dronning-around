"""MAVLink: connection, parameters and mission upload. Needs MavlinkLink."""

from fpv.drone import Drone, Handler, MissionError, Step
from fpv.handlers.common import fail_after
from fpv.links.mavlink import (
    MavlinkLink,
    MissionAcknowledgement,
    MissionItem,
    MissionRequest,
    MissionRequestInt,
    ParameterValue,
    mission_accepted,
)

PARAMETER_TOLERANCE = 1e-3


def wait_for_mavlink(then: Step) -> Handler:
    def handler(drone: Drone) -> Step | None:
        link = drone.link(MavlinkLink)

        if link.connected:
            drone.get_logger().info(f"MAVLink: vehicle {link.system} on {link.address}")
            return then

        fail_after(drone, f"No MAVLink HEARTBEAT on {link.address}")
        return None

    return handler


def set_parameter(name: str, value: float, then: Step) -> Handler:
    def handler(drone: Drone) -> Step | None:
        link = drone.link(MavlinkLink)

        if drone.entering():
            link.set_parameter(name, value)

        for message in link.received(ParameterValue):
            if (
                message.param_id == name
                and abs(message.param_value - value) < PARAMETER_TOLERANCE
            ):
                drone.get_logger().info(f"Parameter {name} = {message.param_value:g}")
                return then

        fail_after(drone, f"ArduPilot did not confirm {name} = {value:g}")
        return None

    return handler


def upload_mission(items: list[MissionItem], then: Step) -> Handler:
    plan = [MissionItem.home(), *items]

    def handler(drone: Drone) -> Step | None:
        link = drone.link(MavlinkLink)

        if drone.entering():
            link.send_mission_count(len(plan))

        # ArduPilot asks for each item by its index, then acknowledges the whole plan
        requests = link.received(MissionRequest) + link.received(MissionRequestInt)
        for request in requests:
            link.send_mission_item(request.seq, plan[request.seq])

        for acknowledgement in link.received(MissionAcknowledgement):
            if not mission_accepted(acknowledgement):
                raise MissionError(
                    f"ArduPilot rejected the mission: {acknowledgement.type}"
                )

            drone.get_logger().info(f"Mission uploaded: {len(items)} items")
            return then

        fail_after(drone, "ArduPilot did not answer during mission upload")
        return None

    return handler


def start_mission(then: Step) -> Handler:
    def handler(drone: Drone) -> Step | None:
        drone.link(MavlinkLink).start_mission()
        drone.get_logger().info("Mission start sent")
        return then

    return handler
