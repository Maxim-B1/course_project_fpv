"""Повна місія з кінематичною моделлю дрона замість симулятора."""
import math

import numpy as np
import pytest

from conftest import add_box, empty_grid
from uav_mission.config import parse_config
from uav_mission.grid_map import LaserScanData
from uav_mission.mission_controller import MissionController, Observation, State

START = (2.0, 5.0)
AGES = {"odometry": 0.0, "lidar": 0.0, "map": 0.0, "tf": 0.0}


class FakeDrone:
    """Ідеальний дрон: миттєво виконує команди, LiDAR трасує карту."""

    def __init__(self, config, grid=None, check_only=False):
        self.grid = grid or empty_grid(14.0, 0.1)
        self.log = []
        self.controller = MissionController(config, "TEST", self.log.append, check_only)
        self.now, self.x, self.y, self.altitude = 0.0, *START, 0.0
        self.armed, self.landing, self.climbing = False, False, False
        self.refuse, self.silent, self.ages = set(), set(), dict(AGES)
        self.velocities, self.requests, self.paths = [], [], []

    def scan(self):
        angles = np.arange(120) * 2 * math.pi / 120
        radii = np.arange(0.2, 6.0, 0.05)[:, None]
        cols = np.floor((self.x + radii * np.cos(angles) - self.grid.origin[0]) / self.grid.resolution).astype(int)
        rows = np.floor((self.y + radii * np.sin(angles) - self.grid.origin[1]) / self.grid.resolution).astype(int)
        height, width = self.grid.cells.shape
        inside = (rows >= 0) & (rows < height) & (cols >= 0) & (cols < width)
        hit = inside & (self.grid.cells[rows.clip(0, height - 1), cols.clip(0, width - 1)] == 100)
        ranges = np.where(hit.any(axis=0), radii[hit.argmax(axis=0), 0], math.inf)
        return LaserScanData(ranges, 0.0, 2 * math.pi / 120, 0.12, 12.0)

    def observation(self):
        return Observation(self.now, (self.x, self.y, 0.0), self.altitude, 0.0, self.armed,
                           self.scan(), self.grid, self.ages)

    def tick(self, dt=0.25):
        action = self.controller.step(self.observation())
        self.now += dt
        if action.path is not None:
            self.paths.append(action.path)
        if action.velocity is not None:
            self.velocities.append(action.velocity)
            self.x += action.velocity[0] * dt
            self.y += action.velocity[1] * dt
        if self.climbing:
            self.altitude = min(2.0, self.altitude + 1.0 * dt)
        if self.landing:
            self.altitude = max(0.0, self.altitude - 1.0 * dt)
            self.armed = self.armed and self.altitude > 0
        if action.request:
            self.serve(action.request)
        return self.controller.state

    def serve(self, name):
        self.requests.append(name)
        if name in self.silent:
            return
        if name in self.refuse:
            self.controller.on_service_result(name, False, "тест")
            return
        if name == "arm":
            self.armed = True
        self.climbing = name == "takeoff" or (self.climbing and name != "land")
        self.landing = self.landing or name == "land"
        self.controller.on_service_result(name, True)

    def run_until(self, *states, limit=2000):
        for _ in range(limit):
            if self.tick() in states:
                return self.controller.state
        raise AssertionError(f"Не досягнуто {states}, стан {self.controller.state}")


@pytest.fixture
def drone(config):
    return FakeDrone(config)


def test_full_mission(drone):
    assert drone.run_until(State.DONE, State.FAILED) is State.DONE
    metrics = drone.controller.metrics
    assert metrics.success and len(metrics.waypoint_errors_m) == 5 and metrics.replans == 0
    assert max(metrics.waypoint_errors_m) <= 0.2
    assert drone.requests == ["guided", "arm", "takeoff", "land"]
    assert max(math.hypot(*v) for v in drone.velocities) <= 0.7 + 1e-9
    count = len(drone.velocities)
    drone.tick()
    assert len(drone.velocities) == count  # NFR-4: після завершення команд немає


def test_static_obstacle_is_avoided(config):
    drone = FakeDrone(config, add_box(empty_grid(14.0, 0.1), 4.4, 4.4, 4.8, 4.8))
    assert drone.run_until(State.DONE, State.FAILED) is State.DONE
    assert drone.controller.metrics.min_obstacle_distance_m > 0.6


def test_dynamic_obstacle_causes_stop_and_replanning(drone):
    drone.run_until(State.FOLLOW)
    for _ in range(3):
        drone.tick()
    add_box(drone.grid, 4.4, 4.4, 4.8, 4.8)
    drone.run_until(State.PLAN)
    assert drone.velocities[-1] == (0.0, 0.0) and drone.paths[-1] == []
    assert drone.run_until(State.DONE, State.FAILED) is State.DONE
    assert drone.controller.metrics.replans >= 1


def test_no_route_after_blocking_lands_safely(raw_config):
    raw_config["planner"]["allow_unknown"] = False
    drone = FakeDrone(parse_config(raw_config))
    drone.run_until(State.FOLLOW)
    add_box(drone.grid, 5.0, 0.0, 5.2, 13.9)
    assert drone.run_until(State.FAILED) is State.FAILED
    assert "немає безпечного шляху" in drone.controller.metrics.reason
    assert drone.requests[-1] == "land" and drone.altitude == 0


@pytest.mark.parametrize("source", list(AGES))
def test_lost_data_causes_failsafe(drone, source):
    drone.run_until(State.FOLLOW)
    drone.ages[source] = None
    assert drone.tick() is State.FAILSAFE_LAND
    assert drone.run_until(State.FAILED) and source in drone.controller.metrics.reason


def test_unexpected_disarm(drone):
    drone.run_until(State.FOLLOW)
    drone.armed = False
    assert drone.run_until(State.FAILED) and "роззброєння" in drone.controller.metrics.reason


def test_critical_distance_lands(drone):
    drone.run_until(State.FOLLOW)
    add_box(drone.grid, drone.x + 0.3, drone.y, drone.x + 0.4, drone.y + 0.1)
    assert drone.tick() is State.FAILSAFE_LAND


@pytest.mark.parametrize("service", ["guided", "arm", "takeoff"])
def test_refused_service(drone, service):
    drone.refuse.add(service)
    assert drone.run_until(State.FAILED)
    assert f"відмова сервісу {service}" in drone.controller.metrics.reason


def test_service_without_answer(drone):
    drone.silent.add("guided")
    assert drone.run_until(State.FAILED) and "немає відповіді" in drone.controller.metrics.reason


def test_refused_landing_is_repeated(drone):
    drone.run_until(State.FOLLOW)
    drone.refuse.add("land")
    drone.controller.abort("тест")
    for _ in range(3):
        drone.tick()
    drone.refuse.clear()
    assert drone.run_until(State.FAILED) and drone.requests.count("land") >= 3


@pytest.mark.parametrize("key, reason", [
    ("takeoff_timeout_s", "час зльоту"), ("segment_timeout_s", "час ділянки"),
    ("mission_timeout_s", "час місії"), ("landing_timeout_s", "час посадки")])
def test_timeouts(raw_config, key, reason):
    raw_config["safety"][key] = 1.0
    drone = FakeDrone(parse_config(raw_config))
    assert drone.run_until(State.FAILED) and reason in drone.controller.metrics.reason


def test_readiness(config):
    ready = FakeDrone(config, check_only=True)
    assert ready.run_until(State.DONE, State.FAILED) is State.DONE and ready.requests == []
    broken = FakeDrone(config)
    broken.ages["map"] = None
    assert broken.run_until(State.FAILED) and "map" in broken.controller.metrics.reason


def test_late_answer_is_ignored(drone):
    drone.run_until(State.FOLLOW)
    drone.controller.on_service_result("arm", False, "запізніла")
    assert drone.controller.state is State.FOLLOW
