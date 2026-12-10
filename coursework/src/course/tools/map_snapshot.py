"""Checks /map against the world walls and map -> odom; saves logs/course/map_*.png."""

import math
import sys
import time
from pathlib import Path
from typing import cast

import numpy as np
import rclpy
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.time import Time
from tf2_ros import (
    Buffer,
    TransformException,  # pyright: ignore[reportAttributeAccessIssue]
    TransformListener,
)

from course.support.output import VARIANT, save_figure
from course.support.plots import map_figure, mark_route
from course.support.variant import Variant
from course.support.world import Box, Floats, world_walls
from fpv.links.map import LATCHED, grid_from_message
from fpv.planning.costmap import OCCUPIED_THRESHOLD, Mask, inflate
from fpv.planning.grid import Grid, Point

WAIT_TIMEOUT = 20.0  # s
WALL_MARGIN = 0.15  # m


class Snapshot(Node):
    def __init__(self) -> None:
        super().__init__("course_map_snapshot")
        self.map: OccupancyGrid | None = None
        self.odometry: Odometry | None = None
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.create_subscription(OccupancyGrid, "/map", self.on_map, LATCHED)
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


def cell_centres(grid: Grid) -> tuple[Floats, Floats]:
    columns = grid.origin[0] + (np.arange(grid.width) + 0.5) * grid.resolution
    rows = grid.origin[1] + (np.arange(grid.height) + 0.5) * grid.resolution
    x, y = np.meshgrid(columns, rows)
    return x, y


def wall_coverage(grid: Grid, occupied: Mask, walls: list[Box]) -> float:
    """Share of wall surface inside the map that has an occupied cell nearby."""
    near = inflate(occupied, WALL_MARGIN / grid.resolution)
    covered = total = 0
    for wall in walls:
        for x, y in wall.outline(grid.resolution):
            cell = grid.to_cell((x, y))
            if grid.contains(cell):
                total += 1
                covered += bool(near[cell])
    return covered / total if total else 0.0


def report(node: Snapshot) -> int:
    message = node.map
    odometry = node.odometry
    map_to_odom = node.transform("map", "odom")
    map_to_base = node.transform("map", "base_link")
    log = node.get_logger()

    if (
        message is None
        or odometry is None
        or map_to_odom is None
        or map_to_base is None
    ):
        log.error(
            f"Missing data: map={message is not None}, "
            f"odometry={odometry is not None}, map->odom={map_to_odom is not None}, "
            f"map->base_link={map_to_base is not None}"
        )
        return 1

    grid = grid_from_message(message)
    occupied = grid.cells >= OCCUPIED_THRESHOLD
    free = (grid.cells >= 0) & ~occupied
    log.info(
        f"Map {grid.width} x {grid.height} cells, {grid.resolution:.3f} m, "
        f"origin ({grid.origin[0]:.2f}, {grid.origin[1]:.2f}); free {free.sum()}, "
        f"occupied {occupied.sum()}, unknown {(grid.cells < 0).sum()}"
    )

    variant = Variant.load(VARIANT)
    walls = world_walls(variant.world)
    x, y = cell_centres(grid)
    distances = [wall.distance(x[occupied], y[occupied]) for wall in walls]
    to_wall = np.min(np.stack(distances), axis=0)
    near = int(np.count_nonzero(to_wall <= WALL_MARGIN))
    on_walls = near / to_wall.size if to_wall.size else 0.0
    log.info(
        f"Within {WALL_MARGIN:.2f} m: occupied cells on a world wall {on_walls:.1%}, "
        f"wall surface in the map covered {wall_coverage(grid, occupied, walls):.1%}"
    )

    position = odometry.pose.pose.position
    drone_x, drone_y = cast(float, position.x), cast(float, position.y)
    mismatch = math.hypot(map_to_base[0] - drone_x, map_to_base[1] - drone_y)
    log.info(
        f"map->odom: x={map_to_odom[0]:.3f}, y={map_to_odom[1]:.3f}, "
        f"yaw={math.degrees(map_to_odom[2]):.2f} deg; "
        f"base_link in map vs /odometry: {mismatch:.3f} m"
    )

    route = variant.route_points()
    for index, (point_x, point_y) in enumerate(route, start=1):
        clearance = min(
            float(wall.distance(np.array(point_x), np.array(point_y))) for wall in walls
        )
        log.info(
            f"P{index}: odom ({point_x:.2f}, {point_y:.2f}), "
            f"nearest wall surface {clearance:.2f} m"
        )

    path = save_plot(grid, map_to_base, route)
    log.info(f"Saved {path}")
    return 0


def save_plot(
    grid: Grid, drone: tuple[float, float, float], route: list[Point]
) -> Path:
    figure, axes = map_figure(grid)
    axes.plot([p[0] for p in route], [p[1] for p in route], "--", color="tab:blue")
    mark_route(axes, route)
    axes.plot(drone[0], drone[1], "^", color="tab:red", markersize=10, label="дрон")
    axes.legend(loc="upper left")
    axes.set_title("Карта SLAM і маршрут R07")
    return save_figure(figure, "map")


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
