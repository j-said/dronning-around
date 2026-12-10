"""Lab 2, task 4: fly to a point and land."""

import sys

from fpv.drone import Position, run
from fpv.frames import task_offset_to_odometry
from fpv.missions.chain import chain
from fpv.missions.fly_to import fly_to
from fpv.missions.landing import landing
from fpv.missions.takeoff import takeoff
from fpv.missions.wait import wait

# Variant 21
DELTA_X = 7.0
DELTA_Y = -0.4
ALTITUDE = 2.0


def target(home: Position) -> Position:
    return task_offset_to_odometry(home, DELTA_X, DELTA_Y, ALTITUDE)


MISSION = chain(
    takeoff(ALTITUDE),
    wait(3.0),
    fly_to(target, tolerance=0.2),
    landing(),
)

if __name__ == "__main__":
    sys.exit(run("lab_2_go_to", MISSION))
