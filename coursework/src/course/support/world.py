"""Wall boxes of a Gazebo world, read from its SDF."""

import math
import xml.etree.ElementTree as ET
from dataclasses import dataclass
from itertools import pairwise
from pathlib import Path

import numpy as np
import numpy.typing as npt
from ament_index_python.packages import get_package_share_directory

type Floats = npt.NDArray[np.float64]

type Pose2D = tuple[float, float, float]


@dataclass(frozen=True)
class Box:
    x: float
    y: float
    yaw: float
    size_x: float
    size_y: float

    def distance(self, x: Floats, y: Floats) -> Floats:
        dx, dy = x - self.x, y - self.y
        along = dx * math.cos(self.yaw) + dy * math.sin(self.yaw)
        across = -dx * math.sin(self.yaw) + dy * math.cos(self.yaw)
        outside_x = np.maximum(np.abs(along) - self.size_x / 2, 0.0)
        outside_y = np.maximum(np.abs(across) - self.size_y / 2, 0.0)
        return np.hypot(outside_x, outside_y)

    def outline(self, step: float) -> list[tuple[float, float]]:
        """Points along the box sides, `step` apart."""
        half_x, half_y = self.size_x / 2, self.size_y / 2
        corners = [
            (-half_x, -half_y),
            (half_x, -half_y),
            (half_x, half_y),
            (-half_x, half_y),
        ]
        cos, sin = math.cos(self.yaw), math.sin(self.yaw)
        points: list[tuple[float, float]] = []
        for (ax, ay), (bx, by) in pairwise([*corners, corners[0]]):
            count = max(1, math.ceil(math.hypot(bx - ax, by - ay) / step))
            for index in range(count):
                u = ax + (bx - ax) * index / count
                v = ay + (by - ay) * index / count
                points.append((self.x + u * cos - v * sin, self.y + u * sin + v * cos))
        return points


def pose_of(element: ET.Element) -> Pose2D:
    pose = element.find("pose")
    if pose is None or pose.text is None:
        return (0.0, 0.0, 0.0)
    values = [float(value) for value in pose.text.split()]
    yaw = math.radians(values[5]) if pose.get("degrees") == "true" else values[5]
    return (values[0], values[1], yaw)


def compose(parent: Pose2D, child: Pose2D) -> Pose2D:
    x, y, yaw = parent
    child_x, child_y, child_yaw = child
    return (
        x + child_x * math.cos(yaw) - child_y * math.sin(yaw),
        y + child_x * math.sin(yaw) + child_y * math.cos(yaw),
        yaw + child_yaw,
    )


def world_walls(world: str) -> list[Box]:
    """Box collisions of ardupilot_gz_gazebo/worlds/<world>.sdf."""
    worlds = Path(get_package_share_directory("ardupilot_gz_gazebo"), "worlds")
    walls: list[Box] = []
    for model in ET.parse(worlds / f"{world}.sdf").getroot().iter("model"):
        for link in model.findall("link"):
            for collision in link.findall("collision"):
                size = collision.findtext("geometry/box/size")
                if size is None:
                    continue
                pose = compose(
                    compose(pose_of(model), pose_of(link)), pose_of(collision)
                )
                size_x, size_y = (float(value) for value in size.split()[:2])
                walls.append(Box(*pose, size_x, size_y))
    return walls
