"""Task frame of the course assignments and the /odometry frame."""

import math

from fpv.drone import Position

# Rotation of the task frame relative to /odometry about the Z axis: the assignment
# writes x_target = x0 - dx, y_target = y0 - dy (formulas 3-4) in the task frame
TASK_FRAME_YAW = math.radians(180.0)


def task_offset_to_odometry(
    home: Position,
    delta_x: float,
    delta_y: float,
    altitude: float,
    yaw: float = TASK_FRAME_YAW,
) -> Position:
    """Point (delta_x, delta_y) from home in the task frame, altitude above home."""
    x0, y0, z0 = home
    cos_yaw = math.cos(yaw)
    sin_yaw = math.sin(yaw)

    return (
        x0 - delta_x * cos_yaw + delta_y * sin_yaw,
        y0 - delta_x * sin_yaw - delta_y * cos_yaw,
        z0 + altitude,
    )
