"""/scan for a Drone mission: latest LiDAR sweep as a Scan."""

import time
from typing import cast

import numpy as np
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan

from fpv.links.link import Link
from fpv.navigation.safety import Scan


class ScanLink(Link):
    def __init__(self) -> None:
        self.scan: Scan | None = None
        self.received_at = 0.0

    def attach(self, node: Node) -> None:
        node.create_subscription(
            LaserScan, "/scan", self.on_scan, qos_profile_sensor_data
        )

    def poll(self) -> None:
        pass

    def close(self) -> None:
        pass

    def on_scan(self, message: LaserScan) -> None:
        ranges = np.array(cast(list[float], message.ranges), dtype=np.float64)
        start = cast(float, message.angle_min)
        step = cast(float, message.angle_increment)
        angles = start + np.arange(ranges.size, dtype=np.float64) * step
        self.scan = Scan(
            ranges,
            angles,
            cast(float, message.range_min),
            cast(float, message.range_max),
        )
        self.received_at = time.monotonic()

    def age(self) -> float:
        """s since the last sweep; inf before the first one."""
        return time.monotonic() - self.received_at if self.scan else float("inf")
