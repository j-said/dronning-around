"""Flight record: flight_<time>.csv every tick, events_<time>.csv per event.

Rows are dicts keyed by TRACK_COLUMNS / EVENT_COLUMNS without "time", which is
added here; a missing column is left empty, an unknown one is an error.
Positions are in the map frame.
"""

import csv
import time
from datetime import datetime
from pathlib import Path
from typing import IO, TYPE_CHECKING

from fpv.links.link import Link

if TYPE_CHECKING:
    from rclpy.node import Node

type Value = float | int | str

TRACK_COLUMNS = [
    "time",
    "x",
    "y",
    "z",
    "speed",
    "goal",
    "mode",
    "target_x",
    "target_y",
    "lidar_min",
]
EVENT_COLUMNS = [
    "time",
    "x",
    "y",
    "goal",
    "event",
    "detail",
    "length",
    "expanded",
    "diagonal",
    "straight",
    "turns",
    "planning_ms",
    "error",
]


class FlightLog(Link):
    def __init__(self, directory: Path) -> None:
        self.started = time.monotonic()
        directory.mkdir(parents=True, exist_ok=True)
        stamp = f"{datetime.now():%Y%m%d_%H%M%S}"
        self.track_path = directory / f"flight_{stamp}.csv"
        self.events_path = directory / f"events_{stamp}.csv"
        self.track = create(self.track_path, TRACK_COLUMNS)
        self.events = create(self.events_path, EVENT_COLUMNS)

    def attach(self, node: "Node") -> None:
        node.get_logger().info(
            f"Flight log: {self.track_path}, {self.events_path.name}"
        )

    def poll(self) -> None:
        pass

    def close(self) -> None:
        self.track.close()
        self.events.close()

    def record(self, row: dict[str, Value]) -> None:
        self.write(self.track, TRACK_COLUMNS, row)

    def event(self, row: dict[str, Value]) -> None:
        self.write(self.events, EVENT_COLUMNS, row)

    def write(self, file: IO[str], columns: list[str], row: dict[str, Value]) -> None:
        stamp = f"{time.monotonic() - self.started:.2f}"
        csv.DictWriter(file, columns).writerow({**row, "time": stamp})
        file.flush()


def create(path: Path, columns: list[str]) -> IO[str]:
    file = path.open("w", newline="")
    csv.writer(file).writerow(columns)
    return file
