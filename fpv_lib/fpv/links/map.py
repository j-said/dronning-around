"""ROS messages <-> fpv.planning.grid, and the map link of the flight."""

from typing import cast

import numpy as np
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import OccupancyGrid, Path
from rclpy.node import Node
from rclpy.publisher import Publisher
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from tf2_ros import (
    Buffer,
    TransformException,  # pyright: ignore[reportAttributeAccessIssue]
    TransformListener,
)

from fpv.frames import Transform2D, yaw_from_quaternion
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
    """/map and map -> odom in, /planned_path out, for a Drone mission."""

    def __init__(self) -> None:
        self.grid: Grid | None = None
        """latest map; a new object on every /map message"""
        self.publisher: Publisher | None = None
        self.tf_buffer: Buffer | None = None
        self.tf_listener: TransformListener | None = None

    def attach(self, node: Node) -> None:
        node.create_subscription(OccupancyGrid, "/map", self.on_map, LATCHED)
        self.publisher = node.create_publisher(Path, "/planned_path", LATCHED)
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, node)

    def poll(self) -> None:
        pass

    def close(self) -> None:
        pass

    def on_map(self, message: OccupancyGrid) -> None:
        self.grid = grid_from_message(message)

    def odom_in_map(self) -> Transform2D | None:
        """Latest map -> odom, None until SLAM publishes it."""
        if self.tf_buffer is None:
            return None
        try:
            stamped = self.tf_buffer.lookup_transform("map", "odom", Time())
        except TransformException:
            return None
        translation = stamped.transform.translation
        q = stamped.transform.rotation
        w, x, y, z = (cast(float, value) for value in (q.w, q.x, q.y, q.z))
        return Transform2D(
            cast(float, translation.x),
            cast(float, translation.y),
            yaw_from_quaternion(w, x, y, z),
        )

    def publish_path(self, points: list[Point], altitude: float) -> None:
        if self.publisher is not None:
            self.publisher.publish(path_message(points, altitude))
