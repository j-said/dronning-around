from collections.abc import Iterator
from enum import Enum, auto

import pytest
import rclpy
from rclpy.node import Node

from fpv.drone import Drone, End, MissionError, Step
from fpv.links.mavlink import MavlinkLink


class OnlyStep(Enum):
    WAIT = auto()


def stay(_drone: Drone) -> Step | None:
    return None


class RecordingLink:
    def __init__(self) -> None:
        self.attached_to: Node | None = None
        self.polls = 0
        self.closed = False

    def attach(self, node: Node) -> None:
        self.attached_to = node

    def poll(self) -> None:
        self.polls += 1

    def close(self) -> None:
        self.closed = True


@pytest.fixture
def ros() -> Iterator[None]:
    rclpy.init()
    yield
    rclpy.shutdown()


@pytest.mark.usefixtures("ros")
def test_links_are_attached_polled_and_found_by_type():
    link = RecordingLink()
    drone = Drone("test_drone", {OnlyStep.WAIT: stay}, [link])

    try:
        assert link.attached_to is drone

        drone.tick()
        drone.tick()

        assert link.polls == 2
        assert drone.link(RecordingLink) is link
    finally:
        drone.destroy_node()


@pytest.mark.usefixtures("ros")
def test_missing_link_names_the_step_and_the_link():
    drone = Drone("test_drone", {OnlyStep.WAIT: stay}, [])

    try:
        with pytest.raises(MissionError, match="WAIT needs MavlinkLink"):
            drone.link(MavlinkLink)
    finally:
        drone.destroy_node()


@pytest.mark.usefixtures("ros")
def test_links_are_not_polled_after_the_mission_ends():
    link = RecordingLink()
    drone = Drone("test_drone", {OnlyStep.WAIT: lambda _drone: End.DONE}, [link])

    try:
        drone.tick()
        drone.tick()

        assert drone.step is End.DONE
        assert link.polls == 1
    finally:
        drone.destroy_node()
