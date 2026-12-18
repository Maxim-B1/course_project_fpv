import csv
import json
import math

import numpy as np
import pytest

from conftest import add_box, empty_grid, scan_of
from uav_mission.metrics import MissionMetrics
from uav_mission.path_follower import PathFollower
from uav_mission.planner import PlanResult
from uav_mission.run_recorder import RunRecorder
from uav_mission.safety_monitor import SafetyMonitor


@pytest.fixture
def follower(config):
    return PathFollower(config.mission)


@pytest.fixture
def monitor(config):
    return SafetyMonitor(config.safety, config.planner.safe_distance_m, config.planner.occ_threshold)


def test_speed_is_limited_and_decreases(follower):
    follower.set_path([(0, 0), (5, 0)])
    speeds = [math.hypot(*follower.velocity((x, 0.0))) for x in (0.0, 3.9, 4.5, 4.75)]
    assert speeds == pytest.approx([0.7, 0.7, 0.35, 0.175])
    assert follower.velocity((4.85, 0.0)) == (0.0, 0.0) and follower.goal_reached((4.85, 0.0))


def test_goal_tolerance_boundary(follower):
    follower.set_path([(0, 0), (1, 0)])
    assert follower.goal_reached((0.8001, 0)) and not follower.goal_reached((0.79, 0))


def test_intermediate_vertices_are_switched(follower):
    follower.set_path([(0, 0), (1, 0), (1, 2)])
    assert not follower.goal_reached((1, 0))
    assert follower.velocity((0.9, 0.0))[1] > 0.6
    assert follower.remaining_path((0.9, 0.0)) == [(0.9, 0.0), (1, 2)]


def test_cancel_stops_motion(follower):
    follower.set_path([(0, 0), (5, 0)])
    follower.cancel()
    assert follower.velocity((0, 0)) == (0.0, 0.0)
    assert follower.remaining_path((0, 0)) == [] and not follower.goal_reached((5, 0))


def test_stale_sources(monitor):
    assert monitor.stale_source({"lidar": 0.1, "map": 9.0}) is None
    assert monitor.stale_source({"lidar": 2.1}) == "lidar"
    assert monitor.stale_source({"lidar": 0.1, "odometry": None}) == "odometry"
    assert monitor.stale_source({"map": 10.1}) == "map"


def test_lidar_stop_only_in_motion_sector(monitor):
    scan = scan_of(d90=0.55)
    assert monitor.check_obstacles(scan, math.pi / 2).stop
    assert monitor.check_obstacles(scan, math.radians(65)).stop
    assert not monitor.check_obstacles(scan, 0.0).stop
    assert not monitor.check_obstacles(scan, None).stop
    assert not monitor.check_obstacles(scan_of(d0=0.55), math.radians(-170)).stop


def test_critical_distance_in_any_direction(monitor):
    assert monitor.check_obstacles(scan_of(d180=0.40), 0.0).critical
    assert not monitor.check_obstacles(scan_of(d180=0.41), 0.0).critical
    empty = monitor.check_obstacles(scan_of(math.inf), 0.0)
    assert empty.nearest_m == math.inf and not empty.critical and not empty.stop


def test_path_blocking(monitor):
    path = [(1.0, 5.0), (9.0, 5.0)]
    assert not monitor.path_blocked(empty_grid(), path)
    assert monitor.path_blocked(add_box(empty_grid(), 5.0, 5.0, 5.2, 5.2), path)
    assert monitor.path_blocked(add_box(empty_grid(), 5.0, 5.6, 5.2, 5.8), path)       # 0.6 < 0.65
    assert not monitor.path_blocked(add_box(empty_grid(), 5.0, 5.75, 5.2, 5.9), path)  # 0.7 > 0.65
    assert not monitor.path_blocked(empty_grid(), [(1, 1)])


def test_leaving_margin_is_not_blocking(monitor):
    grid = add_box(empty_grid(), 0.0, 4.0, 0.5, 6.0)
    assert not monitor.path_blocked(grid, [(1.05, 5.0), (5.0, 5.0)])
    assert monitor.path_blocked(grid, [(5.0, 5.0), (0.95, 5.0)])


def make_metrics():
    return MissionMetrics("T2", "C", 0.8, 0.7, 0.2, "until_converged")


def test_metrics_accumulate(tmp_path):
    metrics = make_metrics()
    plan = PlanResult([(0, 0), (1, 0)], [(0, 0)], 50, 10, 2, 1, 1.0, 5.0)
    metrics.add_plan(plan, is_replan=False)
    metrics.add_plan(plan, is_replan=True)
    assert (metrics.replans, metrics.expanded_cells, metrics.planning_time_ms) == (1, 100, 10.0)
    assert (metrics.planned_length_m, metrics.ortho_steps, metrics.turns) == (1.0, 10, 1)
    for x in (0.0, 0.01, 0.5, 1.0):
        metrics.add_position((x, 0.0), x)
    assert metrics.actual_distance_m == pytest.approx(1.0)
    assert metrics.max_speed_observed_mps == 1.0


def test_metrics_row():
    metrics = make_metrics()
    assert metrics.as_row()["mean_waypoint_error_m"] == "nan" and metrics.as_row()["success"] == "ні"
    metrics.waypoint_errors_m, metrics.success = [0.1, 0.2], True
    row = metrics.as_row()
    assert (row["mean_waypoint_error_m"], row["waypoint_errors_m"], row["success"]) == ("0.150", "0.100;0.200", "так")


def test_recorder_writes_all_files(tmp_path):
    for _ in range(2):
        recorder = RunRecorder(tmp_path, "T2")
        recorder.event(1.0, "подія")
        recorder.telemetry(1.0, "FOLLOW", 0.5)
        recorder.path(1.0, [(0.0, 0.0), (1.0, 1.0)])
        recorder.finish(make_metrics(), empty_grid(1.0))
    rows = list(csv.DictReader((tmp_path / "experiments.csv").open(encoding="utf-8")))
    assert len(rows) == 2 and rows[0]["scenario"] == "T2"
    assert "подія" in (recorder.run_dir / "events.log").read_text(encoding="utf-8")
    assert json.loads((recorder.run_dir / "paths.json").read_text())["paths"][0]["points"][1] == [1.0, 1.0]
    assert np.load(recorder.run_dir / "map.npz")["cells"].shape == (10, 10)
