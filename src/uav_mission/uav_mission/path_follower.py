"""Формування команд швидкості для проходження шляху."""
import math
from typing import List, Sequence

from uav_mission.config import MissionConfig
from uav_mission.geometry import Point, distance


class PathFollower:
    """Веде дрон вершинами шляху, сповільнюючи його перед кожною вершиною (FR-7)."""

    def __init__(self, config: MissionConfig):
        self.config = config
        self._path: List[Point] = []

    def set_path(self, path: Sequence[Point]) -> None:
        self._path = list(path[1:])  # перша точка - поточне положення

    def cancel(self) -> None:
        self._path = []

    def remaining_path(self, position: Point) -> List[Point]:
        return [position] + self._path if self._path else []

    def goal_reached(self, position: Point) -> bool:
        return len(self._path) == 1 and distance(position, self._path[0]) <= self.config.accept_radius_m

    def velocity(self, position: Point) -> Point:
        """Вектор швидкості в системі координат карти."""
        while len(self._path) > 1 and distance(position, self._path[0]) <= self.config.intermediate_radius_m:
            self._path.pop(0)
        if not self._path or self.goal_reached(position):
            return 0.0, 0.0
        target = self._path[0]
        dist = distance(position, target)
        speed = self._speed(dist)
        angle = math.atan2(target[1] - position[1], target[0] - position[0])
        return speed * math.cos(angle), speed * math.sin(angle)

    def _speed(self, dist: float) -> float:
        config = self.config
        ratio = min(1.0, dist / config.slowdown_radius_m)
        return min(config.max_speed_mps, max(config.min_approach_speed_mps, config.max_speed_mps * ratio))
