"""Карта зайнятості: перетворення координат, відступи, накладання скану."""
import math
from dataclasses import dataclass
from typing import List, Sequence, Tuple

import numpy as np

from uav_mission.geometry import Point

Cell = Tuple[int, int]  # (row, col)


@dataclass(frozen=True)
class LaserScanData:
    """Скан LiDAR, незалежний від типів ROS."""
    ranges: Sequence[float]
    angle_min: float
    angle_increment: float
    range_min: float
    range_max: float

    def valid_beams(self) -> Tuple[np.ndarray, np.ndarray]:
        """Кути й дальності коректних променів (без inf, NaN і значень поза межами)."""
        ranges = np.asarray(self.ranges, dtype=float)
        angles = self.angle_min + np.arange(ranges.size) * self.angle_increment
        ok = np.isfinite(ranges) & (ranges >= self.range_min) & (ranges < self.range_max)
        return angles[ok], ranges[ok]


class GridMap:
    """Обгортка над nav_msgs/OccupancyGrid: 0 - вільно, 100 - зайнято, -1 - невідомо."""

    def __init__(self, cells: np.ndarray, resolution: float, origin: Point = (0.0, 0.0)):
        cells = np.asarray(cells, dtype=np.int16)
        if cells.ndim != 2 or cells.size == 0:
            raise ValueError("Карта має бути непорожньою двовимірною матрицею")
        if resolution <= 0:
            raise ValueError("Розмір клітини має бути додатним")
        self.cells = cells
        self.resolution = float(resolution)
        self.origin = (float(origin[0]), float(origin[1]))

    def world_to_cell(self, point: Point) -> Cell:
        """Формули (5)-(6)."""
        col = math.floor((point[0] - self.origin[0]) / self.resolution)
        row = math.floor((point[1] - self.origin[1]) / self.resolution)
        return row, col

    def cell_to_world(self, cell: Cell) -> Point:
        """Координати центра клітини."""
        return (self.origin[0] + (cell[1] + 0.5) * self.resolution,
                self.origin[1] + (cell[0] + 0.5) * self.resolution)

    def contains(self, cell: Cell) -> bool:
        return 0 <= cell[0] < self.cells.shape[0] and 0 <= cell[1] < self.cells.shape[1]

    def expanded_to(self, points: Sequence[Point], margin: float = 1.0) -> "GridMap":
        """Доповнює карту невідомими клітинами, щоб вона охоплювала всі точки."""
        rows, cols = self.cells.shape
        pad = math.ceil(margin / self.resolution)
        indices = [self.world_to_cell(p) for p in points]
        top = max(0, -min((r - pad for r, _ in indices), default=0))
        left = max(0, -min((c - pad for _, c in indices), default=0))
        bottom = max(0, max((r + pad for r, _ in indices), default=0) - rows + 1)
        right = max(0, max((c + pad for _, c in indices), default=0) - cols + 1)
        if not (top or left or bottom or right):
            return self
        cells = np.pad(self.cells, ((top, bottom), (left, right)), constant_values=-1)
        origin = (self.origin[0] - left * self.resolution, self.origin[1] - top * self.resolution)
        return GridMap(cells, self.resolution, origin)

    def with_scan(self, scan: LaserScanData, pose: Tuple[float, float, float]) -> "GridMap":
        """Копія карти з точками свіжого скану: нову перешкоду видно раніше за оновлення SLAM."""
        angles, ranges = scan.valid_beams()
        x = pose[0] + ranges * np.cos(pose[2] + angles)
        y = pose[1] + ranges * np.sin(pose[2] + angles)
        cols = np.floor((x - self.origin[0]) / self.resolution).astype(int)
        rows = np.floor((y - self.origin[1]) / self.resolution).astype(int)
        inside = (rows >= 0) & (rows < self.cells.shape[0]) & (cols >= 0) & (cols < self.cells.shape[1])
        cells = self.cells.copy()
        cells[rows[inside], cols[inside]] = 100
        return GridMap(cells, self.resolution, self.origin)

    def clearance(self, occ_threshold: int, max_distance: float) -> np.ndarray:
        """Відстань від кожної клітини до найближчої зайнятої, м (inf, якщо далі max_distance)."""
        field = np.full(self.cells.shape, np.inf)
        occupied = np.argwhere(self.cells >= occ_threshold)
        if occupied.size == 0:
            return field
        for dist, dr, dc in _disk_offsets(max_distance / self.resolution):
            rows, cols = occupied[:, 0] + dr, occupied[:, 1] + dc
            inside = (rows >= 0) & (rows < field.shape[0]) & (cols >= 0) & (cols < field.shape[1])
            field[rows[inside], cols[inside]] = dist * self.resolution
        return field


def _disk_offsets(radius_cells: float) -> List[Tuple[float, int, int]]:
    """Зміщення в крузі від найдальшого до найближчого: ближча перешкода пишеться останньою."""
    n = math.ceil(radius_cells)
    offsets = [(math.hypot(r, c), r, c) for r in range(-n, n + 1) for c in range(-n, n + 1)]
    return sorted((o for o in offsets if o[0] <= radius_cells + 1e-9), reverse=True)
