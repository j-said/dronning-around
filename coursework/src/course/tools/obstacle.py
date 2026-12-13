"""Box obstacle in the running Gazebo world, for scenarios T3 and T4.

spawn X Y [--name N]          at world point (x, y), e.g. before takeoff (T3)
ahead D [--leg L] [--name N]  on /planned_path, D m ahead of the drone (T4);
                              --leg waits for the path to route point L first
remove [--name N]             remove obstacle N, or all of them

A new obstacle replaces one with the same name; different names coexist.
"""

import argparse
import math
import subprocess
import sys
import time
from typing import cast

import rclpy
from nav_msgs.msg import Odometry
from nav_msgs.msg import Path as PathMessage
from rclpy.node import Node

from course.support.obstacles import box_sdf, point_ahead
from course.support.output import VARIANT
from course.support.variant import Variant
from fpv.links.map import LATCHED
from fpv.planning.grid import Point

PREFIX = "obstacle"
WAIT_TIMEOUT = 20.0  # s
CLEARANCE = 0.5  # m between the box and the drone or a route point


def gz_service(world: str, service: str, request_type: str, request: str) -> bool:
    command = [
        "gz", "service", "-s", f"/world/{world}/{service}",
        "--reqtype", request_type, "--reptype", "gz.msgs.Boolean",
        "--timeout", "3000", "--req", request,
    ]  # fmt: skip
    result = subprocess.run(command, capture_output=True, text=True, check=False)
    return "data: true" in result.stdout


def spawn(world: str, name: str, position: Point, size: float) -> bool:
    sdf = box_sdf(name, position, size).replace('"', '\\"')
    return gz_service(world, "create", "gz.msgs.EntityFactory", f'sdf: "{sdf}"')


def remove(world: str, name: str) -> bool:
    request = f'name: "{name}" type: MODEL'
    return gz_service(world, "remove", "gz.msgs.Entity", request)


def spawned(world: str) -> list[str]:
    result = subprocess.run(
        ["gz", "model", "--list", "-w", world],
        capture_output=True,
        text=True,
        check=False,
    )
    models = (line.strip(" -") for line in result.stdout.splitlines())
    return [model for model in models if model.startswith(PREFIX)]


def model_name(name: str | None) -> str:
    return PREFIX if not name else f"{PREFIX}_{name}"


class Watcher(Node):
    def __init__(self) -> None:
        super().__init__("course_obstacle")
        self.path: list[Point] | None = None
        self.position: Point | None = None
        self.create_subscription(PathMessage, "/planned_path", self.on_path, LATCHED)
        self.create_subscription(Odometry, "/odometry", self.on_odometry, 10)

    def on_path(self, message: PathMessage) -> None:
        poses = message.poses
        self.path = [
            (cast(float, pose.pose.position.x), cast(float, pose.pose.position.y))
            for pose in poses
        ]

    def on_odometry(self, message: Odometry) -> None:
        position = message.pose.pose.position
        self.position = (cast(float, position.x), cast(float, position.y))


def place_ahead(
    distance: float, size: float, route: list[Point], leg: int | None
) -> Point | None:
    """leg: wait until /planned_path leads to route point `leg` (from 1)."""
    goal = route[leg - 1] if leg is not None else None
    rclpy.init()
    node = Watcher()
    try:
        deadline = None if goal is not None else time.monotonic() + WAIT_TIMEOUT
        if goal is not None:
            print(f"Waiting for a path to P{leg}")
        while deadline is None or time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
            path, position = node.path, node.position
            if path and position and (goal is None or math.dist(path[-1], goal) < 0.05):
                break
        path, position = node.path, node.position
        if not path or position is None:
            print("No /planned_path or /odometry", file=sys.stderr)
            return None
        point = point_ahead(path, position, distance)
        if point is None:
            print(f"The path ends sooner than {distance} m ahead", file=sys.stderr)
            return None
        for other in [position, *route]:
            if math.dist(point, other) < size / 2 + CLEARANCE:
                print(f"({point[0]:.2f}, {point[1]:.2f}) is too close to {other}")
                return None
        return point
    finally:
        node.destroy_node()
        rclpy.shutdown()


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest="command", required=True)
    at = commands.add_parser("spawn")
    at.add_argument("x", type=float)
    at.add_argument("y", type=float)
    ahead = commands.add_parser("ahead")
    ahead.add_argument("distance", type=float)
    ahead.add_argument("--leg", type=int, help="wait for the path to this route point")
    for command in (at, ahead):
        command.add_argument("--size", type=float, default=0.6)
    clear = commands.add_parser("remove")
    for command in (at, ahead, clear):
        command.add_argument("--name", help="to keep several obstacles")
    arguments = parser.parse_args()

    variant = Variant.load(VARIANT)
    name = cast(str | None, arguments.name)
    match arguments.command:
        case "remove":
            names = [model_name(name)] if name else spawned(variant.world)
            removed = [each for each in names if remove(variant.world, each)]
            print(f"Removed: {', '.join(removed)}" if removed else "Nothing removed")
            return 0 if removed else 1
        case "spawn":
            point: Point | None = (float(arguments.x), float(arguments.y))
        case _:
            leg = cast(int | None, arguments.leg)
            point = place_ahead(
                float(arguments.distance),
                float(arguments.size),
                variant.route_points(),
                leg,
            )
    if point is None:
        return 1
    size = float(arguments.size)
    model = model_name(name)
    remove(variant.world, model)
    if not spawn(variant.world, model, point, size):
        print("Gazebo did not create the obstacle", file=sys.stderr)
        return 1
    print(f"Obstacle {model} {size} m at ({point[0]:.2f}, {point[1]:.2f})")
    return 0


if __name__ == "__main__":
    sys.exit(main())
