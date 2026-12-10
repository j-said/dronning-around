"""Seam for external channels of a Drone: MAVLink, extra ROS 2 topics, simulator."""

from typing import TYPE_CHECKING, Protocol

# Adapters inherit Link; offline tools import them without ROS 2
if TYPE_CHECKING:
    from rclpy.node import Node


class Link(Protocol):
    def attach(self, node: "Node") -> None:
        """Once, when the Drone node is created: subscriptions, logger."""
        ...

    def poll(self) -> None:
        """Every Drone tick, before the step handler runs."""
        ...

    def close(self) -> None:
        """Once, after the mission has ended."""
        ...
