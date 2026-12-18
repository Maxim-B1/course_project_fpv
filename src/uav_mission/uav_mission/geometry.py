"""Спільні геометричні функції."""
import math
from typing import Sequence, Tuple

Point = Tuple[float, float]


def distance(a: Point, b: Point) -> float:
    """Евклідова відстань; для контрольної точки це похибка за формулою (8)."""
    return math.hypot(a[0] - b[0], a[1] - b[1])


def path_length(points: Sequence[Point]) -> float:
    return sum(distance(a, b) for a, b in zip(points, points[1:]))


def normalize_angle(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


def rotate(vector: Point, angle: float) -> Point:
    cos_a, sin_a = math.cos(angle), math.sin(angle)
    return cos_a * vector[0] - sin_a * vector[1], sin_a * vector[0] + cos_a * vector[1]


def yaw_from_quaternion(x: float, y: float, z: float, w: float) -> float:
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def ned_to_enu(north: float, east: float, yaw_ned: float) -> Tuple[float, float, float]:
    """ArduPilot (NED) -> ROS (ENU): x на схід, y на північ, yaw проти годинникової."""
    return east, north, normalize_angle(math.pi / 2.0 - yaw_ned)
