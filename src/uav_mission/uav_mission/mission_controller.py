"""Автомат станів місії. Не залежить від ROS, тому тестується без симулятора."""
import math
from dataclasses import dataclass, field
from enum import Enum
from typing import Callable, List, Mapping, Optional, Tuple

from uav_mission.config import AppConfig, absolute_waypoints
from uav_mission.geometry import Point, distance, normalize_angle
from uav_mission.grid_map import GridMap, LaserScanData
from uav_mission.metrics import MissionMetrics
from uav_mission.path_follower import PathFollower
from uav_mission.planner import GridPlanner
from uav_mission.safety_monitor import SafetyMonitor


class State(Enum):
    WAIT_READY = "очікування готовності"
    PREPARE = "режим GUIDED та arm"
    TAKEOFF = "зліт"
    PLAN = "планування"
    FOLLOW = "рух за шляхом"
    HOLD_POINT = "фіксація точки"
    LAND = "посадка"
    FAILSAFE_LAND = "аварійна посадка"
    DONE = "місію завершено"
    FAILED = "місію перервано"


FINAL_STATES = (State.DONE, State.FAILED)
FLIGHT_STATES = (State.TAKEOFF, State.PLAN, State.FOLLOW, State.HOLD_POINT)


@dataclass(frozen=True)
class Observation:
    """Знімок вхідних даних на один такт керування."""
    now: float
    pose: Optional[Tuple[float, float, float]] = None  # x, y, yaw у системі карти
    altitude: float = 0.0
    speed: float = 0.0
    armed: Optional[bool] = None
    scan: Optional[LaserScanData] = None
    grid: Optional[GridMap] = None
    ages: Mapping[str, Optional[float]] = field(default_factory=dict)


@dataclass
class Action:
    """Вихід автомата: швидкість, виклик сервісу, новий шлях."""
    velocity: Optional[Point] = None
    request: Optional[str] = None
    path: Optional[List[Point]] = None


class MissionController:
    def __init__(self, config: AppConfig, scenario: str, log: Callable[[str], None] = print,
                 check_only: bool = False):
        self.config = config
        self.check_only = check_only  # T1: лише перевірка готовності
        self.log = log
        self.planner = GridPlanner(config.planner)
        self.follower = PathFollower(config.mission)
        self.safety = SafetyMonitor(config.safety, config.planner.safe_distance_m, config.planner.occ_threshold)
        self.metrics = MissionMetrics(
            scenario=scenario, algorithm=config.planner.algorithm,
            safe_distance_m=config.planner.safe_distance_m, max_speed_mps=config.mission.max_speed_mps,
            accept_radius_m=config.mission.accept_radius_m, smoothing_mode=config.planner.smoothing_mode)
        self.state = State.WAIT_READY
        self.targets: Tuple[Point, ...] = ()
        self.target_index = 0
        self.start: Optional[Point] = None
        self._now = 0.0
        self._state_since: Optional[float] = None
        self._segment_since = 0.0
        self._takeoff_at: Optional[float] = None
        self._replanning = False
        self._pending: Optional[str] = None
        self._to_request: List[str] = []

    # ---------- публічний інтерфейс ----------
    def on_service_result(self, name: str, success: bool, message: str = "") -> None:
        """Відповідь сервісу автопілота (guided, arm, takeoff, land)."""
        if name != self._pending:
            return
        self._pending = None
        if success:
            self.log(f"Сервіс {name}: виконано")
            if self._to_request:
                self._to_request.pop(0)
        elif self.state in (State.PREPARE, State.TAKEOFF):
            self._fail(f"відмова сервісу {name}: {message}")
        else:
            self.log(f"Сервіс {name}: відмова ({message}), повторюю")

    def abort(self, reason: str) -> None:
        """Зовнішнє переривання місії (Ctrl+C)."""
        if self.state not in FINAL_STATES:
            self._fail(reason)

    def step(self, obs: Observation) -> Action:
        if self._state_since is None:
            self._state_since = obs.now
        self._now = obs.now
        self._collect(obs)
        if self.state in FLIGHT_STATES:
            reason = self._flight_fault(obs)
            if reason:
                self._fail(reason)
        handler = {
            State.WAIT_READY: self._wait_ready, State.PREPARE: self._prepare, State.TAKEOFF: self._takeoff,
            State.PLAN: self._plan, State.FOLLOW: self._follow, State.HOLD_POINT: self._hold_point,
            State.LAND: self._land, State.FAILSAFE_LAND: self._land,
        }.get(self.state)
        return handler(obs) if handler else Action()

    # ---------- допоміжні ----------
    def _enter(self, state: State) -> None:
        self.log(f"Стан: {self.state.value} -> {state.value}")
        self.state = state
        self._state_since = self._now
        self._pending = None
        self._to_request = {State.PREPARE: ["guided", "arm"], State.TAKEOFF: ["takeoff"],
                            State.LAND: ["land"], State.FAILSAFE_LAND: ["land"]}.get(state, [])

    def _elapsed(self) -> float:
        return self._now - self._state_since

    def _fail(self, reason: str) -> None:
        self.log(f"ПОМИЛКА: {reason}")
        self.metrics.reason = self.metrics.reason or reason
        self.follower.cancel()
        in_air = self.state in FLIGHT_STATES + (State.LAND,)
        self._enter(State.FAILSAFE_LAND if in_air else State.FAILED)

    def _request_next(self) -> Optional[str]:
        if self._pending or not self._to_request:
            return None
        self._pending = self._to_request[0]
        return self._pending

    def _collect(self, obs: Observation) -> None:
        if self._takeoff_at is None or self.state in FINAL_STATES:
            return
        self.metrics.mission_time_s = obs.now - self._takeoff_at
        if self.state in (State.PLAN, State.FOLLOW, State.HOLD_POINT):
            if obs.pose:
                self.metrics.add_position(obs.pose[:2], obs.speed)
            if obs.scan:
                nearest = self.safety.check_obstacles(obs.scan, None).nearest_m
                self.metrics.min_obstacle_distance_m = min(self.metrics.min_obstacle_distance_m, nearest)

    def _flight_fault(self, obs: Observation) -> Optional[str]:
        source = self.safety.stale_source(obs.ages)
        if source:
            return f"втрачено дані: {source}"
        # Під час зльоту прапорець armed може прийти на такт пізніше за відповідь сервісу.
        if obs.armed is False and (self.state is not State.TAKEOFF or self._elapsed() > 2.0):
            return "неочікуване роззброєння"
        if self.safety.check_obstacles(obs.scan, None).critical:
            return "перешкода ближче за критичну відстань"
        if self._takeoff_at is not None and obs.now - self._takeoff_at > self.config.safety.mission_timeout_s:
            return "перевищено час місії"
        return None

    # ---------- обробники станів ----------
    def _wait_ready(self, obs: Observation) -> Action:
        source = self.safety.stale_source(obs.ages)
        if source is None and obs.pose and obs.scan and obs.grid:
            self.log("Автопілот, одометрія, LiDAR, карта й TF готові")
            if self.check_only:
                self.metrics.success = True
                self._enter(State.DONE)
            else:
                self._enter(State.PREPARE)
        elif self._elapsed() > self.config.safety.readiness_timeout_s:
            self._fail(f"система не готова, немає даних: {source}")
        return Action()

    def _prepare(self, obs: Observation) -> Action:
        if not self._to_request:
            self.start = obs.pose[:2]
            self.targets = absolute_waypoints(self.start, self.config.mission)
            self._enter(State.TAKEOFF)
            self._takeoff_at = obs.now
            return Action(request=self._request_next())
        if self._elapsed() > self.config.safety.service_timeout_s:
            self._fail(f"немає відповіді сервісу {self._to_request[0]}")
            return Action()
        return Action(request=self._request_next())

    def _takeoff(self, obs: Observation) -> Action:
        if not self._to_request and obs.altitude >= 0.95 * self.config.mission.target_altitude_m:
            self.log(f"Висоту {obs.altitude:.2f} м набрано")
            self._start_segment(obs.now)
            return Action(velocity=(0.0, 0.0))
        if self._elapsed() > self.config.safety.takeoff_timeout_s:
            self._fail("перевищено час зльоту")
            return Action()
        return Action(request=self._request_next())

    def _start_segment(self, now: float) -> None:
        self._segment_since = now
        self._replanning = False
        self._enter(State.PLAN)

    def _live_grid(self, obs: Observation) -> GridMap:
        return obs.grid.expanded_to((obs.pose[:2],) + self.targets).with_scan(obs.scan, obs.pose)

    def _plan(self, obs: Observation) -> Action:
        """Дрон висить, поки немає нового безпечного шляху (розділ 8.4)."""
        position, goal = obs.pose[:2], self.targets[self.target_index]
        plan = self.planner.plan(self._live_grid(obs), position, goal)
        if plan is None:
            if self._elapsed() > self.config.safety.replan_timeout_s:
                self._fail(f"немає безпечного шляху до точки {self.target_index + 1}")
            return Action(velocity=(0.0, 0.0))
        self.metrics.add_plan(plan, self._replanning)
        self.follower.set_path(plan.path)
        kind = "Перебудовано шлях" if self._replanning else "Шлях"
        self.log(f"{kind} до точки {self.target_index + 1} ({goal[0]:.2f}; {goal[1]:.2f}): "
                 f"{plan.length_m:.2f} м, {plan.time_ms:.1f} мс, {plan.expanded_cells} клітин")
        self._enter(State.FOLLOW)
        return Action(velocity=(0.0, 0.0), path=plan.path)

    def _follow(self, obs: Observation) -> Action:
        position = obs.pose[:2]
        if self.follower.goal_reached(position):
            self._enter(State.HOLD_POINT)
            return Action(velocity=(0.0, 0.0))
        if obs.now - self._segment_since > self.config.safety.segment_timeout_s:
            self._fail(f"перевищено час ділянки {self.target_index + 1}")
            return Action(velocity=(0.0, 0.0))
        velocity = self.follower.velocity(position)
        heading = normalize_angle(math.atan2(velocity[1], velocity[0]) - obs.pose[2])
        check = self.safety.check_obstacles(obs.scan, heading)
        blocked = self.safety.path_blocked(self._live_grid(obs), self.follower.remaining_path(position))
        if check.stop or blocked:
            cause = f"перешкода попереду на {check.ahead_m:.2f} м" if check.stop else "шлях заблоковано"
            self.log(f"Зупинка: {cause}")
            self.follower.cancel()
            self._replanning = True
            self._enter(State.PLAN)
            return Action(velocity=(0.0, 0.0), path=[])
        return Action(velocity=velocity)

    def _hold_point(self, obs: Observation) -> Action:
        """Нульова команда, фіксація похибки й лише потім наступна ціль (розділ 8.3)."""
        if self._elapsed() >= self.config.mission.waypoint_hold_s:
            error = distance(obs.pose[:2], self.targets[self.target_index])
            self.metrics.waypoint_errors_m.append(error)
            self.log(f"Точка {self.target_index + 1} досягнута, похибка {error:.3f} м")
            self.target_index += 1
            if self.target_index == len(self.targets):
                self._enter(State.LAND)
            else:
                self._start_segment(obs.now)
        return Action(velocity=(0.0, 0.0))

    def _land(self, obs: Observation) -> Action:
        """Посадка завершена, коли автопілот сам вимкнув мотори на землі."""
        if obs.armed is False:
            if self.state is State.LAND:
                self.metrics.success = True
                self._enter(State.DONE)
            else:
                self._enter(State.FAILED)
        elif self._elapsed() > self.config.safety.landing_timeout_s:
            self.metrics.reason = self.metrics.reason or "перевищено час посадки"
            self._enter(State.FAILED)
        return Action(request=self._request_next())
