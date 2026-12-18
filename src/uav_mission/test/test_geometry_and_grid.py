import math

import numpy as np
import pytest

from conftest import add_box, empty_grid, scan_of
from uav_mission.geometry import distance, ned_to_enu, normalize_angle, path_length, rotate, yaw_from_quaternion
from uav_mission.grid_map import GridMap, LaserScanData


def test_waypoint_error_formula():
    assert distance((3.0, 4.0), (0.0, 0.0)) == 5.0
    assert path_length([(0, 0), (3, 4), (3, 5)]) == 6.0
    assert path_length([(1, 1)]) == 0


def test_frame_conversions():
    assert ned_to_enu(1.5, 4.0, math.pi / 2) == pytest.approx((4.0, 1.5, 0.0))
    assert ned_to_enu(0, 0, 0)[2] == pytest.approx(math.pi / 2)
    assert rotate((1.0, 0.0), math.pi / 2) == pytest.approx((0.0, 1.0))
    assert yaw_from_quaternion(0, 0, math.sin(0.3), math.cos(0.3)) == pytest.approx(0.6)
    assert normalize_angle(3 * math.pi / 2) == pytest.approx(-math.pi / 2)


def test_world_cell_round_trip_with_negative_origin():
    grid = empty_grid(4.0, 0.05, (-2.0, -1.0))
    assert grid.world_to_cell((-2.0, -1.0)) == (0, 0)
    assert grid.world_to_cell((-2.01, -1.0)) == (0, -1)
    assert not grid.contains((0, -1))
    assert grid.world_to_cell(grid.cell_to_world((7, 33))) == (7, 33)


@pytest.mark.parametrize("cells, resolution", [(np.zeros((0, 0)), 0.1), (np.zeros(5), 0.1), (np.zeros((2, 2)), 0)])
def test_invalid_map_is_rejected(cells, resolution):
    with pytest.raises(ValueError):
        GridMap(cells, resolution)


def test_clearance_is_distance_to_nearest_obstacle():
    grid = empty_grid(5.0, 0.1)
    grid.cells[20, 20] = grid.cells[20, 30] = 100
    field = grid.clearance(65, 0.8)
    assert field[20, 20] == 0
    assert field[20, 24] == pytest.approx(0.4)
    assert field[23, 24] == pytest.approx(0.5)
    assert field[20, 28] == pytest.approx(0.2)
    assert np.isinf(field[40, 40])
    assert np.isinf(empty_grid().clearance(65, 0.8)).all()


def test_expansion_keeps_world_coordinates():
    grid = add_box(empty_grid(2.0, 0.1), 1.0, 1.0, 1.0, 1.0)
    bigger = grid.expanded_to([(-1.0, 4.0)])
    assert bigger.cells[bigger.world_to_cell((1.05, 1.05))] == 100
    assert bigger.cells[bigger.world_to_cell((-1.0, 4.0))] == -1
    assert bigger.expanded_to([(1.0, 1.0)], margin=0.1) is bigger


def test_scan_is_projected_with_pose_and_does_not_change_source():
    grid = empty_grid()
    live = grid.with_scan(LaserScanData([2.0, math.inf, math.nan, 0.05, 12.0], 0.0, 0.1, 0.12, 12.0),
                          (5.0, 5.0, math.pi / 2))
    assert live.cells[live.world_to_cell((5.0, 7.0))] == 100
    assert (live.cells == 100).sum() == 1 and not grid.cells.any()
    assert (grid.with_scan(scan_of(11.0), (5.0, 5.0, 0.0)).cells == 0).all()  # усе поза картою
