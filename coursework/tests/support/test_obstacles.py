import pytest

from course.support.obstacles import box_sdf, point_ahead

PATH = [(0.0, 0.0), (4.0, 0.0), (4.0, 3.0)]


def test_point_ahead_follows_the_path_around_corners():
    assert point_ahead(PATH, (1.0, 0.2), 2.0) == pytest.approx((3.0, 0.0))
    assert point_ahead(PATH, (3.0, 0.0), 2.0) == pytest.approx((4.0, 1.0))


def test_point_ahead_past_the_end_is_none():
    assert point_ahead(PATH, (4.0, 2.0), 2.0) is None


def test_box_sdf_names_and_places_the_model():
    sdf = box_sdf("obstacle", (1.5, -2.0), 0.6)
    assert '<model name="obstacle">' in sdf
    assert "<pose>1.5 -2.0 1.25 0 0 0</pose>" in sdf
    assert sdf.count("<size>0.6 0.6 2.5</size>") == 2
