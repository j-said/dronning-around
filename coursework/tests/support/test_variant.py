from pathlib import Path

import pytest

from course.support.variant import Variant
from fpv.planning.search import Algorithm

CONFIG = Path(__file__).resolve().parents[2] / "config" / "variant_21.yaml"

VALID = """
variant: 21
route: [[4.6, -0.4], [7.0, -1.1], [8.2, 0.2], [6.4, 1.4], [4.6, 0.5]]
planner: {algorithm: C, smoothing: until_stable, unknown_cost: 2.0}
safe_distance: 0.6
max_speed: 0.5
tolerance: 0.2
critical_distance: 0.4
no_path_timeout: 15
altitude: 1.5
world: maze
start: [-2.4, 1.2]
"""


def write(tmp_path: Path, text: str) -> Path:
    path = tmp_path / "variant.yaml"
    path.write_text(text)
    return path


def test_repository_config_is_variant_21():
    variant = Variant.load(CONFIG)

    assert variant.number == 21
    assert variant.algorithm is Algorithm.WEIGHTED_A_STAR
    assert variant.safe_distance == 0.6
    assert variant.max_speed == 0.5
    assert len(variant.route) == 5


def test_route_points_are_offsets_from_the_start(tmp_path: Path):
    variant = Variant.load(write(tmp_path, VALID))

    points = variant.route_points()

    assert points[0] == pytest.approx((-2.4 + 4.6, 1.2 - 0.4))
    assert points[-1] == pytest.approx((-2.4 + 4.6, 1.2 + 0.5))


@pytest.mark.parametrize(
    ("old", "new", "message"),
    [
        (
            "route: [[4.6, -0.4], [7.0, -1.1], [8.2, 0.2], [6.4, 1.4], [4.6, 0.5]]",
            "route: [[4.6, -0.4], [7.0, -1.1], [8.2, 0.2]]",
            "at least 4",
        ),
        ("safe_distance: 0.6", "safe_distance: 0.2", "safe_distance"),
        ("max_speed: 0.5", "max_speed: 1.2", "max_speed"),
        ("max_speed: 0.5", "max_speed: 0.2", "max_speed"),
        ("algorithm: C", "algorithm: E", "algorithm"),
        ("smoothing: until_stable", "smoothing: twice", "smoothing"),
        ("tolerance: 0.2", "tolerance: 0", "tolerance"),
        ("critical_distance: 0.4", "critical_distance: 0.7", "critical_distance"),
        ("no_path_timeout: 15", "no_path_timeout: 0", "no_path_timeout"),
        ("unknown_cost: 2.0", "unknown_cost: 0.5", "unknown_cost"),
    ],
)
def test_values_outside_the_guidelines_are_rejected(
    tmp_path: Path, old: str, new: str, message: str
):
    with pytest.raises(ValueError, match=message):
        Variant.load(write(tmp_path, VALID.replace(old, new)))


def test_missing_key_names_the_key(tmp_path: Path):
    with pytest.raises(ValueError, match="start"):
        Variant.load(write(tmp_path, VALID.replace("start: [-2.4, 1.2]", "")))
