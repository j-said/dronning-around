"""Task frame of the course assignments and the /odometry frame."""

import math
from dataclasses import dataclass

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


@dataclass(frozen=True)
class Transform2D:
    """Pose of frame B in frame A: maps points from B to A."""

    x: float = 0.0
    y: float = 0.0
    yaw: float = 0.0

    def apply(self, point: tuple[float, float]) -> tuple[float, float]:
        cos_yaw, sin_yaw = math.cos(self.yaw), math.sin(self.yaw)
        return (
            self.x + point[0] * cos_yaw - point[1] * sin_yaw,
            self.y + point[0] * sin_yaw + point[1] * cos_yaw,
        )

    def inverse(self) -> "Transform2D":
        cos_yaw, sin_yaw = math.cos(self.yaw), math.sin(self.yaw)
        return Transform2D(
            -self.x * cos_yaw - self.y * sin_yaw,
            self.x * sin_yaw - self.y * cos_yaw,
            -self.yaw,
        )


def yaw_from_quaternion(w: float, x: float, y: float, z: float) -> float:
    return math.atan2(2 * (w * z + x * y), 1 - 2 * (y**2 + z**2))
