"""Спільні дані тестів."""
import copy
import math
from pathlib import Path

import numpy as np
import pytest
import yaml

from uav_mission.config import parse_config
from uav_mission.grid_map import GridMap, LaserScanData

CONFIG_FILE = Path(__file__).parents[1] / "config" / "mission.yaml"


@pytest.fixture
def raw_config():
    return copy.deepcopy(yaml.safe_load(CONFIG_FILE.read_text(encoding="utf-8")))


@pytest.fixture
def config(raw_config):
    return parse_config(raw_config)


def empty_grid(size_m=10.0, resolution=0.1, origin=(0.0, 0.0)):
    n = round(size_m / resolution)
    return GridMap(np.zeros((n, n)), resolution, origin)


def add_box(grid, x0, y0, x1, y1):
    (r0, c0), (r1, c1) = grid.world_to_cell((x0, y0)), grid.world_to_cell((x1, y1))
    grid.cells[max(r0, 0):r1 + 1, max(c0, 0):c1 + 1] = 100
    return grid


def scan_of(distance=10.0, beams=360, **by_degree):
    """Скан зі сталою дальністю; by_degree: d90=1.0 - 1 м під кутом 90 градусів."""
    ranges = [distance] * beams
    for key, value in by_degree.items():
        ranges[int(key[1:])] = value
    return LaserScanData(ranges, 0.0, 2 * math.pi / beams, 0.12, 12.0)
