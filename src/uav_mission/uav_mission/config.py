"""Завантаження та перевірка конфігурації місії (NFR-2)."""
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Dict, Mapping, Optional, Tuple

import yaml

Point = Tuple[float, float]

SMOOTHING_MODES = ("none", "single", "until_converged")


class ConfigError(ValueError):
    """Конфігурація відсутня, неповна або порушує обмеження завдання."""


@dataclass(frozen=True)
class MissionConfig:
    variant: int
    route_code: str
    waypoints: Tuple[Point, ...]
    axis_signs: Tuple[float, float]
    target_altitude_m: float
    accept_radius_m: float
    intermediate_radius_m: float
    max_speed_mps: float
    min_approach_speed_mps: float
    slowdown_radius_m: float
    control_rate_hz: float
    waypoint_hold_s: float


@dataclass(frozen=True)
class PlannerConfig:
    algorithm: str
    safe_distance_m: float
    occ_threshold: int
    allow_unknown: bool
    unknown_cost_mult: float
    smoothing_mode: str


@dataclass(frozen=True)
class SafetyConfig:
    lidar_stop_distance_m: float
    lidar_sector_deg: float
    critical_distance_m: float
    path_clearance_tolerance_m: float
    sensor_timeout_s: float
    map_timeout_s: float
    readiness_timeout_s: float
    service_timeout_s: float
    takeoff_timeout_s: float
    segment_timeout_s: float
    mission_timeout_s: float
    replan_timeout_s: float
    landing_timeout_s: float


@dataclass(frozen=True)
class AppConfig:
    mission: MissionConfig
    planner: PlannerConfig
    safety: SafetyConfig
    scenarios: Mapping[str, Any]


def _section(cls, data: Dict[str, Any], name: str):
    if not isinstance(data.get(name), dict):
        raise ConfigError(f"У конфігурації немає розділу '{name}'")
    expected = set(cls.__dataclass_fields__)
    actual = set(data[name])
    if expected - actual:
        raise ConfigError(f"Розділ '{name}': бракує {sorted(expected - actual)}")
    if actual - expected:
        raise ConfigError(f"Розділ '{name}': невідомі параметри {sorted(actual - expected)}")
    return cls(**data[name])


def parse_config(data: Dict[str, Any], overrides: Optional[Dict[str, Dict[str, Any]]] = None) -> AppConfig:
    """Будує AppConfig зі словника; overrides перекриває окремі параметри експерименту."""
    merged = {key: dict(val) if isinstance(val, dict) else val for key, val in (data or {}).items()}
    for section, values in (overrides or {}).items():
        merged.setdefault(section, {}).update(values)
    if isinstance(merged.get("mission"), dict):
        mission = merged["mission"]
        mission["waypoints"] = tuple((float(x), float(y)) for x, y in mission.get("waypoints", ()))
        mission["axis_signs"] = tuple(float(s) for s in mission.get("axis_signs", (1.0, 1.0)))
    config = AppConfig(
        mission=_section(MissionConfig, merged, "mission"),
        planner=_section(PlannerConfig, merged, "planner"),
        safety=_section(SafetyConfig, merged, "safety"),
        scenarios=merged.get("scenarios", {}),
    )
    _validate(config)
    return config


def _validate(config: AppConfig) -> None:
    mission, planner, safety = config.mission, config.planner, config.safety
    if len(mission.waypoints) < 4:
        raise ConfigError("Маршрут повинен містити щонайменше 4 контрольні точки (FR-4)")
    if not 0.30 <= mission.max_speed_mps <= 1.00:
        raise ConfigError("Гранична швидкість має бути в межах 0.3-1.0 м/с")
    if planner.safe_distance_m < 0.30:
        raise ConfigError("Безпечний відступ не може бути меншим за 0.3 м")
    if mission.accept_radius_m <= 0:
        raise ConfigError("Допустима похибка точки має бути додатною")
    if len(mission.axis_signs) != 2 or any(abs(s) != 1.0 for s in mission.axis_signs):
        raise ConfigError("axis_signs має містити два значення: 1 або -1")
    if planner.smoothing_mode not in SMOOTHING_MODES:
        raise ConfigError(f"Невідомий режим згладжування: {planner.smoothing_mode}")
    if safety.critical_distance_m >= safety.lidar_stop_distance_m:
        raise ConfigError("Критична відстань має бути меншою за відстань зупинки")


def load_config(path, overrides: Optional[Dict[str, Dict[str, Any]]] = None) -> AppConfig:
    path = Path(path)
    if not path.is_file():
        raise ConfigError(f"Файл конфігурації не знайдено: {path}")
    with path.open(encoding="utf-8") as stream:
        return parse_config(yaml.safe_load(stream), overrides)


def absolute_waypoints(start: Point, mission: MissionConfig) -> Tuple[Point, ...]:
    """Абсолютні координати точок (формули 3-4); знаки осей задає axis_signs."""
    sx, sy = mission.axis_signs
    return tuple((start[0] + sx * dx, start[1] + sy * dy) for dx, dy in mission.waypoints)
