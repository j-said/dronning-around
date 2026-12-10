import math

import pytest

from fpv.frames import Transform2D, task_offset_to_odometry, yaw_from_quaternion


def test_task_frame_is_turned_half_a_turn_by_default():
    # Lab 2, variant 21: x_target = x0 - dx in the task frame
    target = task_offset_to_odometry((1.0, 2.0, 0.1), 7.0, -0.4, 2.0)

    assert target == pytest.approx((8.0, 1.6, 2.1))


def test_without_rotation_formulas_3_and_4_apply_as_written():
    target = task_offset_to_odometry((1.0, 2.0, 0.0), 4.6, -0.4, 2.0, yaw=0.0)

    assert target == pytest.approx((1.0 - 4.6, 2.0 + 0.4, 2.0))


def test_quarter_turn_swaps_axes():
    target = task_offset_to_odometry((0.0, 0.0, 0.0), 1.0, 0.0, 0.0, yaw=math.pi / 2)

    assert target == pytest.approx((0.0, -1.0, 0.0))


def test_zero_offset_stays_above_home():
    assert task_offset_to_odometry((3.0, -1.0, 0.5), 0.0, 0.0, 1.5) == pytest.approx(
        (3.0, -1.0, 2.0)
    )


def test_transform_and_its_inverse():
    transform = Transform2D(1.0, -2.0, math.pi / 2)

    assert transform.apply((1.0, 0.0)) == pytest.approx((1.0, -1.0))
    assert transform.inverse().apply(transform.apply((0.3, 0.7))) == pytest.approx(
        (0.3, 0.7)
    )


def test_yaw_from_quaternion():
    half = math.radians(30) / 2
    assert yaw_from_quaternion(math.cos(half), 0, 0, math.sin(half)) == pytest.approx(
        math.radians(30)
    )
