"""Plans the variant route on the current /map without flying."""

import argparse
import sys
import time
from contextlib import suppress
from pathlib import Path
from typing import cast

import numpy as np
import rclpy
from nav_msgs.msg import OccupancyGrid, Odometry
from nav_msgs.msg import Path as PathMessage
from rclpy.node import Node

from course.support.output import VARIANT, save_figure
from course.support.plots import map_figure, map_shade, mark_route
from course.support.variant import Variant
from fpv.links.map import LATCHED, grid_from_message, path_message
from fpv.planning.costmap import CostMap
from fpv.planning.grid import Grid, Point
from fpv.planning.planner import Planner
from fpv.planning.route import Leg, joined_waypoints, plan_route

WAIT_TIMEOUT = 20.0  # s


class Preview(Node):
    def __init__(self) -> None:
        super().__init__("course_plan_preview")
        self.map: OccupancyGrid | None = None
        self.odometry: Odometry | None = None
        self.create_subscription(OccupancyGrid, "/map", self.on_map, LATCHED)
        self.create_subscription(Odometry, "/odometry", self.on_odometry, 10)
        self.publisher = self.create_publisher(PathMessage, "/planned_path", LATCHED)

    def on_map(self, message: OccupancyGrid) -> None:
        self.map = message

    def on_odometry(self, message: Odometry) -> None:
        self.odometry = message


def report(node: Preview, legs: list[Leg]) -> None:
    log = node.get_logger()
    log.info("leg     length,m  cells  straight  diagonal  turns  expanded  time,ms")
    for leg in legs:
        plan = leg.plan
        if plan is None:
            log.warning(f"{leg.name:<7} no path: {leg.error}")
            continue
        log.info(
            f"{leg.name:<7} {plan.length:8.2f}  {len(plan.cells):5d}  "
            f"{plan.straight_moves:8d}  {plan.diagonal_moves:8d}  {plan.turns:5d}  "
            f"{plan.expanded:8d}  {plan.planning_time * 1000:7.1f}"
        )
    plans = [leg.plan for leg in legs if leg.plan is not None]
    log.info(
        f"total   {sum(p.length for p in plans):8.2f}  "
        f"{sum(len(p.cells) for p in plans):5d}  "
        f"{sum(p.straight_moves for p in plans):8d}  "
        f"{sum(p.diagonal_moves for p in plans):8d}  "
        f"{sum(p.turns for p in plans):5d}  "
        f"{sum(p.expanded for p in plans):8d}  "
        f"{sum(p.planning_time for p in plans) * 1000:7.1f}"
    )


def save_plot(grid: Grid, variant: Variant, legs: list[Leg], start: Point) -> Path:
    route = variant.route_points()
    grid = grid.padded_to([start, *route], 1.0)
    costmap = CostMap.build(grid, variant.safe_distance, variant.unknown_cost)
    shade = np.where(costmap.blocked & ~costmap.occupied, 0.55, map_shade(grid))
    figure, axes = map_figure(grid, shade)
    for index, leg in enumerate(legs):
        if leg.plan is None:
            continue
        raw = [grid.to_world(cell) for cell in leg.plan.cells]
        axes.plot(
            *zip(*raw, strict=True),
            color="tab:orange",
            linewidth=0.8,
            label="сирий шлях" if index == 0 else None,
        )
        axes.plot(
            *zip(*leg.plan.waypoints, strict=True),
            ".-",
            color="tab:blue",
            label="після скорочення" if index == 0 else None,
        )
    mark_route(axes, route)
    axes.plot(*start, "^", color="tab:red", markersize=10, label="старт")
    axes.legend(loc="upper left")
    axes.set_title(
        f"Алгоритм {variant.algorithm}, безпечна відстань {variant.safe_distance} м"
    )
    return save_figure(figure, "plan")


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--once",
        action="store_true",
        help="exit after saving, do not hold /planned_path",
    )
    once = bool(parser.parse_args().once)
    variant = Variant.load(VARIANT)
    planner = Planner(variant.planner_settings())
    rclpy.init()
    node = Preview()
    log = node.get_logger()
    try:
        deadline = time.monotonic() + WAIT_TIMEOUT
        while time.monotonic() < deadline and (
            node.map is None or node.odometry is None
        ):
            rclpy.spin_once(node, timeout_sec=0.2)
        if node.map is None or node.odometry is None:
            log.error(
                f"No data: map={node.map is not None}, "
                f"odometry={node.odometry is not None}"
            )
            return 1

        position = node.odometry.pose.pose.position
        start = (cast(float, position.x), cast(float, position.y))
        grid = grid_from_message(node.map)
        legs = plan_route(planner, grid, start, variant.route_points())
        report(node, legs)

        node.publisher.publish(
            path_message(joined_waypoints(start, legs), variant.altitude)
        )
        saved = save_plot(grid, variant, legs, start)
        if once:
            log.info(f"Saved {saved}")
        else:
            log.info(f"Saved {saved}; /planned_path is up, Ctrl+C to stop")
            with suppress(KeyboardInterrupt):
                rclpy.spin(node)
        return 0 if all(leg.plan is not None for leg in legs) else 1
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    sys.exit(main())
