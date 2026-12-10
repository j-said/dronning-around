"""Course flight: take off, fly the variant route with replanning on /map, land."""

import sys

from course.support.output import OUTPUT, VARIANT
from course.support.variant import Variant
from fpv.drone import run
from fpv.links.flight_log import FlightLog
from fpv.links.map import MapLink
from fpv.missions.chain import chain
from fpv.missions.follow_route import follow_route
from fpv.missions.landing import landing
from fpv.missions.takeoff import takeoff
from fpv.missions.wait import wait
from fpv.navigation.navigator import Navigator
from fpv.planning.planner import Planner

SCAN_PAUSE = 3.0  # s in the air before planning, for SLAM to map the climb


def main() -> int:
    variant = Variant.load(VARIANT)
    navigator = Navigator(
        Planner(variant.planner_settings()),
        variant.route_points(),
        tolerance=variant.tolerance,
        off_path=variant.safe_distance / 2,
    )
    mission = chain(
        takeoff(variant.altitude),
        wait(SCAN_PAUSE),
        follow_route(navigator, variant.max_speed),
        landing(),
    )
    return run("course_fly_route", mission, MapLink(), FlightLog(OUTPUT))


if __name__ == "__main__":
    sys.exit(main())
