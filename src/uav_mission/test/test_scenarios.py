"""Перешкоди сценаріїв не роблять маршрут непрохідним для жодного значення параметра."""
import pytest

from conftest import add_box, empty_grid
from uav_mission.config import absolute_waypoints, parse_config
from uav_mission.planner import GridPlanner

START = (0.0, 1.5)


@pytest.mark.parametrize("safe_distance", [0.7, 0.8, 0.9])
@pytest.mark.parametrize("scenario", ["T2", "T3", "T4", "T5"])
def test_route_is_feasible(raw_config, scenario, safe_distance):
    config = parse_config(raw_config, {"planner": {"safe_distance_m": safe_distance}})
    grid = empty_grid(14.0, 0.05, (-2.0, -2.0))
    for wall in ((-1.0, -1.0, 10.0, -0.9), (-1.0, -1.0, -0.9, 4.0), (4.9, 2.0, 5.1, 7.0), (9.9, -1.0, 10.0, 7.0)):
        add_box(grid, *wall)  # стіни навколо маршруту зі світу course_maze
    boxes = config.scenarios[scenario]
    for box in boxes.get("static_obstacles", []) + boxes.get("dynamic_obstacles", []):
        half = box["size"] / 2
        add_box(grid, box["x"] - half, box["y"] - half, box["x"] + half, box["y"] + half)
    points = (START,) + absolute_waypoints(START, config.mission)
    planner = GridPlanner(config.planner)
    assert all(planner.plan(grid, a, b) for a, b in zip(points, points[1:]))
