"""Checks /map against the world walls and map -> odom; saves logs/course/map_*.png."""

import math
import sys
import time
import xml.etree.ElementTree as ET
from dataclasses import dataclass
from datetime import datetime
from pathlib import Path
from typing import Any, cast

import numpy as np
import numpy.typing as npt
import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from matplotlib.axes import Axes
from matplotlib.figure import Figure
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from tf2_ros import (
    Buffer,
    TransformException,  # pyright: ignore[reportAttributeAccessIssue]
    TransformListener,
)

from fpv.drone import Position
from fpv.frames import task_offset_to_odometry

COURSEWORK = Path(__file__).resolve().parents[2]
VARIANT = COURSEWORK / "config" / "variant_21.yaml"
OUTPUT = COURSEWORK.parent / "logs" / "course"

type Floats = npt.NDArray[np.float64]
type Cells = npt.NDArray[np.int16]

OCCUPIED = 65  # occupancy probability, %
WAIT_TIMEOUT = 20.0  # s
WALL_MARGIN = 0.15  # m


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


def world_walls(path: Path) -> list[Box]:
    walls: list[Box] = []
    for model in ET.parse(path).getroot().iter("model"):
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


class Snapshot(Node):
    def __init__(self) -> None:
        super().__init__("course_map_snapshot")
        self.map: OccupancyGrid | None = None
        self.odometry: Odometry | None = None
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        map_qos = QoSProfile(
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE,
        )
        self.create_subscription(OccupancyGrid, "/map", self.on_map, map_qos)
        self.create_subscription(Odometry, "/odometry", self.on_odometry, 10)

    def on_map(self, message: OccupancyGrid) -> None:
        self.map = message

    def on_odometry(self, message: Odometry) -> None:
        self.odometry = message

    def transform(self, target: str, source: str) -> tuple[float, float, float] | None:
        try:
            stamped = self.tf_buffer.lookup_transform(
                target, source, Time(), timeout=Duration(seconds=0.1)
            )
        except TransformException:
            return None
        translation = stamped.transform.translation
        q = stamped.transform.rotation
        w, x, y, z = (cast(float, value) for value in (q.w, q.x, q.y, q.z))
        yaw = math.atan2(2 * (w * z + x * y), 1 - 2 * (y**2 + z**2))
        return cast(float, translation.x), cast(float, translation.y), yaw


def cell_centres(grid: OccupancyGrid) -> tuple[Cells, Floats, Floats]:
    info = grid.info
    width, height = cast(int, info.width), cast(int, info.height)
    resolution = cast(float, info.resolution)
    left, bottom = (
        cast(float, info.origin.position.x),
        cast(float, info.origin.position.y),
    )
    values = np.array(cast(list[int], grid.data), dtype=np.int16).reshape(height, width)
    columns = left + (np.arange(width, dtype=np.float64) + 0.5) * resolution
    rows = bottom + (np.arange(height, dtype=np.float64) + 0.5) * resolution
    x, y = np.meshgrid(columns, rows)
    return values, x, y


def report(node: Snapshot) -> int:
    grid = node.map
    odometry = node.odometry
    map_to_odom = node.transform("map", "odom")
    map_to_base = node.transform("map", "base_link")
    log = node.get_logger()

    if grid is None or odometry is None or map_to_odom is None or map_to_base is None:
        log.error(
            f"Missing data: map={grid is not None}, "
            f"odometry={odometry is not None}, map->odom={map_to_odom is not None}, "
            f"map->base_link={map_to_base is not None}"
        )
        return 1

    info = grid.info
    values, x, y = cell_centres(grid)
    occupied = values >= OCCUPIED
    free = (values >= 0) & ~occupied
    log.info(
        f"Map {info.width} x {info.height} cells, {info.resolution:.3f} m, "
        f"origin ({info.origin.position.x:.2f}, {info.origin.position.y:.2f}); "
        f"free {free.sum()}, occupied {occupied.sum()}, unknown {(values < 0).sum()}"
    )

    variant = cast(dict[str, Any], yaml.safe_load(VARIANT.read_text()))
    worlds = Path(get_package_share_directory("ardupilot_gz_gazebo"), "worlds")
    walls = world_walls(worlds / f"{variant['world']}.sdf")
    distances = [wall.distance(x[occupied], y[occupied]) for wall in walls]
    to_wall = np.min(np.stack(distances), axis=0)
    near = int(np.count_nonzero(to_wall <= WALL_MARGIN))
    on_walls = near / to_wall.size if to_wall.size else 0.0
    log.info(
        f"Occupied cells within {WALL_MARGIN:.2f} m of a world wall: {on_walls:.1%}"
    )

    position = odometry.pose.pose.position
    drone_x, drone_y = cast(float, position.x), cast(float, position.y)
    mismatch = math.hypot(map_to_base[0] - drone_x, map_to_base[1] - drone_y)
    log.info(
        f"map->odom: x={map_to_odom[0]:.3f}, y={map_to_odom[1]:.3f}, "
        f"yaw={math.degrees(map_to_odom[2]):.2f} deg; "
        f"base_link in map vs /odometry: {mismatch:.3f} m"
    )

    offsets = cast(list[list[float]], variant["route"])
    altitude = float(variant["altitude"])
    start_x, start_y = cast(list[float], variant["start"])
    home: Position = (start_x, start_y, 0.0)
    route = [task_offset_to_odometry(home, dx, dy, altitude) for dx, dy in offsets]
    for index, (point_x, point_y, _) in enumerate(route, start=1):
        clearance = min(
            float(wall.distance(np.array(point_x), np.array(point_y))) for wall in walls
        )
        log.info(
            f"P{index}: odom ({point_x:.2f}, {point_y:.2f}), "
            f"nearest wall surface {clearance:.2f} m"
        )

    path = save_plot(grid, values, map_to_base, route)
    log.info(f"Saved {path.relative_to(COURSEWORK.parent)}")
    return 0


def save_plot(
    grid: OccupancyGrid,
    values: Cells,
    drone: tuple[float, float, float],
    route: list[tuple[float, float, float]],
) -> Path:
    info = grid.info
    left = info.origin.position.x
    bottom = info.origin.position.y
    extent = (
        left,
        left + info.width * info.resolution,
        bottom,
        bottom + info.height * info.resolution,
    )
    image = np.where(values < 0, 0.75, 1.0 - np.clip(values, 0, 100) / 100.0)

    figure = Figure(figsize=(9, 6))
    axes = cast(Axes, figure.add_subplot())
    axes.set_facecolor("0.75")
    axes.imshow(image, cmap="gray", vmin=0, vmax=1, origin="lower", extent=extent)
    axes.plot([p[0] for p in route], [p[1] for p in route], "o--", color="tab:blue")
    for index, (point_x, point_y, _) in enumerate(route, start=1):
        axes.annotate(
            f"P{index}", (point_x, point_y), textcoords="offset points", xytext=(5, 5)
        )
    axes.plot(drone[0], drone[1], "^", color="tab:red", markersize=10, label="дрон")
    axes.set_xlabel("x, м")
    axes.set_ylabel("y, м")
    axes.set_aspect("equal")
    axes.legend(loc="upper left")
    axes.set_title("Карта SLAM і маршрут R07")

    OUTPUT.mkdir(parents=True, exist_ok=True)
    path = OUTPUT / f"map_{datetime.now():%Y%m%d_%H%M%S}.png"
    figure.savefig(path, dpi=150, bbox_inches="tight")
    return path


def main() -> int:
    rclpy.init()
    node = Snapshot()
    deadline = time.monotonic() + WAIT_TIMEOUT
    try:
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.2)
            ready = node.map is not None and node.odometry is not None
            if ready and node.transform("map", "base_link") is not None:
                break
        return report(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    sys.exit(main())
