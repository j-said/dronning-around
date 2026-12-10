"""ROS messages <-> fpv.planning.grid, and the map link of the flight."""

from typing import cast

import numpy as np
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import OccupancyGrid, Path
from rclpy.node import Node
from rclpy.publisher import Publisher
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

from fpv.links.link import Link
from fpv.planning.grid import Grid, Point

LATCHED = QoSProfile(
    depth=1,
    durability=DurabilityPolicy.TRANSIENT_LOCAL,
    reliability=ReliabilityPolicy.RELIABLE,
)


def grid_from_message(message: OccupancyGrid) -> Grid:
    """slam_toolbox publishes the map unrotated, so origin yaw is ignored."""
    info = message.info
    width, height = cast(int, info.width), cast(int, info.height)
    cells = np.array(cast(list[int], message.data), dtype=np.int8).reshape(
        height, width
    )
    origin = (cast(float, info.origin.position.x), cast(float, info.origin.position.y))
    return Grid(cast(float, info.resolution), origin, cells)


def path_message(points: list[Point], altitude: float, frame: str = "map") -> Path:
    path = Path()
    path.header.frame_id = frame
    poses: list[PoseStamped] = []
    for x, y in points:
        pose = PoseStamped()
        pose.header.frame_id = frame
        pose.pose.position.x = x
        pose.pose.position.y = y
        pose.pose.position.z = altitude
        pose.pose.orientation.w = 1.0
        poses.append(pose)
    path.poses = poses
    return path


class MapLink(Link):
    """/map in, /planned_path out, for a Drone mission."""

    def __init__(self) -> None:
        self.grid: Grid | None = None
        """latest map; a new object on every /map message"""
        self.publisher: Publisher | None = None

    def attach(self, node: Node) -> None:
        node.create_subscription(OccupancyGrid, "/map", self.on_map, LATCHED)
        self.publisher = node.create_publisher(Path, "/planned_path", LATCHED)

    def poll(self) -> None:
        pass

    def close(self) -> None:
        pass

    def on_map(self, message: OccupancyGrid) -> None:
        self.grid = grid_from_message(message)

    def publish_path(self, points: list[Point], altitude: float) -> None:
        if self.publisher is not None:
            self.publisher.publish(path_message(points, altitude))
