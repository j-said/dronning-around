"""Where the coursework reads its config and writes its results."""

from datetime import datetime
from pathlib import Path

from matplotlib.figure import Figure

COURSEWORK = Path(__file__).resolve().parents[3]
REPOSITORY = COURSEWORK.parent
VARIANT = COURSEWORK / "config" / "variant_21.yaml"
OUTPUT = REPOSITORY / "logs" / "course"


def output_path(prefix: str, suffix: str) -> Path:
    """logs/course/<prefix>_<timestamp><suffix>, directory created."""
    OUTPUT.mkdir(parents=True, exist_ok=True)
    return OUTPUT / f"{prefix}_{datetime.now():%Y%m%d_%H%M%S}{suffix}"


def save_figure(figure: Figure, prefix: str) -> Path:
    """Saves the figure as a PNG; returns its path relative to the repository."""
    path = output_path(prefix, ".png")
    figure.savefig(path, dpi=150, bbox_inches="tight")
    return path.relative_to(REPOSITORY)
