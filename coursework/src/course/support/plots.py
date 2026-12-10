"""Map figures shared by the coursework tools."""

from typing import cast

import numpy as np
import numpy.typing as npt
from matplotlib.axes import Axes
from matplotlib.figure import Figure

from fpv.planning.grid import Grid, Point

type Shade = npt.NDArray[np.float64]

UNKNOWN_SHADE = 0.75


def map_shade(grid: Grid) -> Shade:
    """1 free .. 0 occupied, unknown grey."""
    return np.where(
        grid.cells < 0, UNKNOWN_SHADE, 1.0 - np.clip(grid.cells, 0, 100) / 100.0
    )


def map_figure(grid: Grid, shade: Shade | None = None) -> tuple[Figure, Axes]:
    extent = (
        grid.origin[0],
        grid.origin[0] + grid.width * grid.resolution,
        grid.origin[1],
        grid.origin[1] + grid.height * grid.resolution,
    )
    figure = Figure(figsize=(10, 7))
    axes = cast(Axes, figure.add_subplot())
    axes.set_facecolor(str(UNKNOWN_SHADE))
    axes.imshow(
        map_shade(grid) if shade is None else shade,
        cmap="gray",
        vmin=0,
        vmax=1,
        origin="lower",
        extent=extent,
    )
    axes.set_xlabel("x, м")
    axes.set_ylabel("y, м")
    axes.set_aspect("equal")
    return figure, axes


def mark_route(axes: Axes, route: list[Point]) -> None:
    for index, (x, y) in enumerate(route, start=1):
        axes.plot(x, y, "o", color="tab:green")
        axes.annotate(f"P{index}", (x, y), textcoords="offset points", xytext=(5, 5))
