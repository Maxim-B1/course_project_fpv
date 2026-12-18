import math
from dataclasses import replace

import numpy as np
import pytest

from conftest import add_box, empty_grid
from uav_mission.planner import GridPlanner, count_turns, diagonal, manhattan
from uav_mission.smoothing import line_is_free, smooth_path


def planner(config, **changes):
    return GridPlanner(replace(config.planner, **changes))


def wall_with_gap():
    return add_box(empty_grid(), 5.0, 0.0, 5.2, 7.0)


def test_heuristics():
    assert manhattan((0, 0), (3, 4)) == 7
    assert diagonal((0, 0), (3, 4)) == pytest.approx(1 + 3 * math.sqrt(2))


def test_straight_path_in_empty_map(config):
    result = planner(config).plan(empty_grid(), (1.0, 1.0), (9.0, 1.0))
    assert result.path == [(1.0, 1.0), (9.0, 1.0)]
    assert result.length_m == pytest.approx(8.0)
    assert (result.ortho_steps, result.diag_steps, result.turns) == (80, 0, 0)


@pytest.mark.parametrize("algorithm", ["A", "B", "C", "D"])
def test_every_algorithm_keeps_safe_distance(config, algorithm):
    grid = wall_with_gap()
    result = planner(config, algorithm=algorithm).plan(grid, (2.0, 2.0), (8.0, 2.0))
    occupied = [grid.cell_to_world(tuple(c)) for c in np.argwhere(grid.cells == 100)]
    for a, b in zip(result.path, result.path[1:]):
        for t in np.linspace(0, 1, 60):
            x, y = a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1])
            # допуск - половина діагоналі клітини
            assert min(math.hypot(x - ox, y - oy) for ox, oy in occupied) > 0.8 - 0.08


def test_algorithm_properties(config):
    grid = wall_with_gap()
    results = {code: planner(config, algorithm=code).plan(grid, (2.0, 2.0), (8.0, 2.0)) for code in "ABCD"}
    cost = {code: r.ortho_steps + r.diag_steps * math.sqrt(2) for code, r in results.items()}
    assert results["A"].diag_steps == 0
    assert cost["B"] == pytest.approx(cost["D"])                # обидва оптимальні
    assert cost["B"] - 1e-9 <= cost["C"] <= 1.5 * cost["D"]      # межа Weighted A*
    assert results["C"].expanded_cells < results["B"].expanded_cells < results["D"].expanded_cells


def test_diagonal_between_blocked_corners_is_forbidden(config):
    grid = empty_grid(1.0, 0.1)
    grid.cells[:] = 100
    grid.cells[4, 4] = grid.cells[5, 5] = 0
    search = planner(config, safe_distance_m=0.3)
    clearance = np.where(grid.cells == 100, 0.0, np.inf)
    cells, _ = search._search(grid, clearance, clearance == 0, (4, 4), (5, 5))
    assert cells is None


def test_unreachable_goals(config):
    closed = add_box(empty_grid(), 5.0, 0.0, 5.2, 9.9)
    assert planner(config, allow_unknown=False).plan(closed, (2.0, 2.0), (8.0, 2.0)) is None
    assert planner(config).plan(wall_with_gap(), (2.0, 2.0), (4.6, 2.0)) is None  # ціль у зоні відступу


def test_start_inside_margin_moves_away_from_obstacle(config):
    grid = wall_with_gap()
    result = planner(config).plan(grid, (4.6, 2.0), (2.0, 2.0))
    clearance = grid.clearance(65, 0.8)
    inside = [clearance[c] for c in result.cells if np.isfinite(clearance[c])]
    assert len(inside) > 2 and inside == sorted(inside)


def test_unknown_cells_cost_more_or_are_forbidden(config):
    grid = empty_grid()
    grid.cells[0:60, 45:55] = -1
    through = planner(config, unknown_cost_mult=1.0, smoothing_mode="none").plan(grid, (3.0, 5.0), (7.0, 5.0))
    around = planner(config, allow_unknown=False).plan(grid, (3.0, 5.0), (7.0, 5.0))
    assert through.length_m < around.length_m
    assert all(grid.cells[c] == 0 for c in around.cells)
    assert max(y for _, y in around.path) > 5.9  # згладжування не повертає шлях у невідому зону


def test_unknown_algorithm(config):
    with pytest.raises(ValueError, match="Невідомий алгоритм"):
        planner(config, algorithm="Z")


def test_smoothing_modes(config):
    grid = wall_with_gap()
    plans = {m: planner(config, smoothing_mode=m).plan(grid, (2.0, 2.0), (8.0, 2.0))
             for m in ("none", "single", "until_converged")}
    assert len(plans["none"].path) > len(plans["single"].path) >= len(plans["until_converged"].path)
    assert plans["until_converged"].length_m <= plans["none"].length_m
    assert plans["until_converged"].turns <= plans["none"].turns


def test_line_check_and_short_paths():
    blocked = np.zeros((10, 10), bool)
    assert line_is_free((0, 0), (9, 4), blocked) and line_is_free((9, 4), (0, 0), blocked)
    blocked[2, 2] = True
    assert not line_is_free((0, 0), (5, 5), blocked)
    assert not line_is_free((2, 2), (5, 5), blocked)
    assert not line_is_free((1, 2), (2, 3), blocked)  # крізь кут
    assert smooth_path([(0, 0), (1, 1)], blocked, "until_converged") == [(0, 0), (1, 1)]


def test_count_turns():
    assert count_turns([(0, 0), (0, 5), (5, 5), (9, 5)]) == 1
    assert count_turns([(0, 0)]) == 0
