"""Контроль безпеки: LiDAR, свіжість даних, блокування шляху."""
import math
from dataclasses import dataclass
from typing import Mapping, Optional, Sequence

import numpy as np

from uav_mission.config import SafetyConfig
from uav_mission.geometry import Point, distance
from uav_mission.grid_map import GridMap, LaserScanData


@dataclass(frozen=True)
class ObstacleCheck:
    critical: bool
    stop: bool
    nearest_m: float
    ahead_m: float


class SafetyMonitor:
    def __init__(self, config: SafetyConfig, safe_distance_m: float, occ_threshold: int):
        self.config = config
        self.occ_threshold = occ_threshold
        # Карта між оновленнями зміщується на 1-2 клітини, тому для вже
        # прокладеного шляху допускаємо невелике зменшення відступу.
        self.min_path_clearance_m = safe_distance_m - config.path_clearance_tolerance_m

    def stale_source(self, ages: Mapping[str, Optional[float]]) -> Optional[str]:
        """Назва джерела, дані якого відсутні або застарілі; None, якщо все гаразд."""
        for name, age in ages.items():
            limit = self.config.map_timeout_s if name == "map" else self.config.sensor_timeout_s
            if age is None or age > limit:
                return name
        return None

    def check_obstacles(self, scan: LaserScanData, heading: Optional[float]) -> ObstacleCheck:
        """heading - напрямок руху відносно корпусу дрона, None - дрон висить."""
        angles, ranges = scan.valid_beams()
        nearest = float(ranges.min()) if ranges.size else math.inf
        ahead = math.inf
        if heading is not None and ranges.size:
            offset = np.abs(np.angle(np.exp(1j * (angles - heading))))
            sector = ranges[offset <= math.radians(self.config.lidar_sector_deg)]
            ahead = float(sector.min()) if sector.size else math.inf
        return ObstacleCheck(
            critical=nearest <= self.config.critical_distance_m,
            stop=ahead <= self.config.lidar_stop_distance_m,
            nearest_m=nearest,
            ahead_m=ahead,
        )

    def path_blocked(self, grid: GridMap, path: Sequence[Point]) -> bool:
        """Чи наближається залишок шляху до перешкоди більше, ніж дозволено."""
        if len(path) < 2:
            return False
        clearance = grid.clearance(self.occ_threshold, self.min_path_clearance_m)
        start_cell = grid.world_to_cell(path[0])
        # Якщо дрон уже в зоні відступу, шлях назовні не вважається заблокованим.
        previous = clearance[start_cell] if grid.contains(start_cell) else math.inf
        for a, b in zip(path, path[1:]):
            steps = max(1, math.ceil(distance(a, b) / (grid.resolution * 0.5)))
            for i in range(1, steps + 1):
                t = i / steps
                cell = grid.world_to_cell((a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1])))
                value = clearance[cell] if grid.contains(cell) else math.inf
                if value < self.min_path_clearance_m and value < previous:
                    return True
                previous = value
        return False
