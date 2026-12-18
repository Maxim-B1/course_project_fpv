"""Показники експерименту (таблиця 7) та їх збереження."""
import csv
import math
from dataclasses import asdict, dataclass, field
from pathlib import Path
from typing import List, Optional

from uav_mission.geometry import Point, distance
from uav_mission.planner import PlanResult


@dataclass
class MissionMetrics:
    scenario: str
    algorithm: str
    safe_distance_m: float
    max_speed_mps: float
    accept_radius_m: float
    smoothing_mode: str
    planned_length_m: float = 0.0
    actual_distance_m: float = 0.0
    planning_time_ms: float = 0.0
    expanded_cells: int = 0
    replans: int = 0
    ortho_steps: int = 0
    diag_steps: int = 0
    turns: int = 0
    mission_time_s: float = 0.0
    min_obstacle_distance_m: float = math.inf
    max_speed_observed_mps: float = 0.0
    waypoint_errors_m: List[float] = field(default_factory=list)
    success: bool = False
    reason: str = ""
    _last_position: Optional[Point] = field(default=None, repr=False)

    def add_plan(self, plan: PlanResult, is_replan: bool) -> None:
        """Початкові маршрути ділянок дають довжину й переходи; перебудови - лише час і клітини."""
        self.planning_time_ms += plan.time_ms
        self.expanded_cells += plan.expanded_cells
        if is_replan:
            self.replans += 1
            return
        self.planned_length_m += plan.length_m
        self.ortho_steps += plan.ortho_steps
        self.diag_steps += plan.diag_steps
        self.turns += plan.turns

    def add_position(self, position: Point, speed: float) -> None:
        if self._last_position is None:
            self._last_position = position
        step = distance(position, self._last_position)
        if step >= 0.02:  # відсікаємо шум одометрії під час зависання
            self.actual_distance_m += step
            self._last_position = position
        self.max_speed_observed_mps = max(self.max_speed_observed_mps, speed)

    def as_row(self) -> dict:
        row = {k: v for k, v in asdict(self).items() if not k.startswith("_")}
        errors = row.pop("waypoint_errors_m")
        row["mean_waypoint_error_m"] = sum(errors) / len(errors) if errors else math.nan
        row["waypoint_errors_m"] = ";".join(f"{e:.3f}" for e in errors)
        row["success"] = "так" if self.success else "ні"
        return {k: f"{v:.3f}" if isinstance(v, float) else v for k, v in row.items()}


def append_csv(path, row: dict) -> None:
    """Дописує рядок; заголовок створюється разом із файлом."""
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    is_new = not path.exists()
    with path.open("a", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, fieldnames=list(row))
        if is_new:
            writer.writeheader()
        writer.writerow(row)
