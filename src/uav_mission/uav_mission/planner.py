"""Планувальник на сітці: A*, Weighted A* та Dijkstra (Додаток В методички)."""
import heapq
import math
import time
from dataclasses import dataclass
from typing import Callable, Dict, List, Optional, Tuple

import numpy as np

from uav_mission.config import PlannerConfig
from uav_mission.geometry import Point, path_length
from uav_mission.grid_map import Cell, GridMap
from uav_mission.smoothing import smooth_path

SQRT2 = math.sqrt(2.0)
STEPS_4 = ((-1, 0, 1.0), (1, 0, 1.0), (0, -1, 1.0), (0, 1, 1.0))
STEPS_8 = STEPS_4 + ((-1, -1, SQRT2), (-1, 1, SQRT2), (1, -1, SQRT2), (1, 1, SQRT2))


def manhattan(a: Cell, b: Cell) -> float:
    return abs(a[0] - b[0]) + abs(a[1] - b[1])


def diagonal(a: Cell, b: Cell) -> float:
    dr, dc = abs(a[0] - b[0]), abs(a[1] - b[1])
    return max(dr, dc) + (SQRT2 - 1.0) * min(dr, dc)


def zero(_a: Cell, _b: Cell) -> float:
    return 0.0


@dataclass(frozen=True)
class SearchSpec:
    """Опис алгоритму: модель сусідства, евристика та її вага."""
    steps: Tuple[Tuple[int, int, float], ...]
    heuristic: Callable[[Cell, Cell], float]
    weight: float


ALGORITHMS: Dict[str, SearchSpec] = {
    "A": SearchSpec(STEPS_4, manhattan, 1.0),   # A*
    "B": SearchSpec(STEPS_8, diagonal, 1.0),    # A*
    "C": SearchSpec(STEPS_8, diagonal, 1.5),    # Weighted A* (варіант 27)
    "D": SearchSpec(STEPS_8, zero, 0.0),        # Dijkstra
}


@dataclass(frozen=True)
class PlanResult:
    path: List[Point]
    cells: List[Cell]
    expanded_cells: int
    ortho_steps: int
    diag_steps: int
    turns: int
    length_m: float
    time_ms: float


class GridPlanner:
    """Будує шлях за картою; алгоритм вибирається кодом A-D у конфігурації (NFR-8)."""

    def __init__(self, config: PlannerConfig):
        if config.algorithm not in ALGORITHMS:
            raise ValueError(f"Невідомий алгоритм '{config.algorithm}', доступні: {sorted(ALGORITHMS)}")
        self.config = config
        self.spec = ALGORITHMS[config.algorithm]

    def plan(self, grid: GridMap, start: Point, goal: Point) -> Optional[PlanResult]:
        """Повертає шлях або None, якщо безпечного шляху немає."""
        started = time.perf_counter()
        grid = grid.expanded_to((start, goal))
        clearance = grid.clearance(self.config.occ_threshold, self.config.safe_distance_m)
        blocked = np.isfinite(clearance)  # усе в межах безпечного відступу
        start_cell, goal_cell = grid.world_to_cell(start), grid.world_to_cell(goal)
        if blocked[goal_cell]:
            return None

        cells, expanded = self._search(grid, clearance, blocked, start_cell, goal_cell)
        if cells is None:
            return None
        diag = sum(a[0] != b[0] and a[1] != b[1] for a, b in zip(cells, cells[1:]))

        # Ділянку виходу із зони відступу (якщо старт у ній) не згладжуємо.
        first_free = next(i for i, cell in enumerate(cells) if not blocked[cell])
        forbidden = blocked if self.config.allow_unknown else blocked | (grid.cells < 0)
        smoothed = cells[:first_free] + smooth_path(cells[first_free:], forbidden, self.config.smoothing_mode)
        path = [start] + [grid.cell_to_world(cell) for cell in smoothed[1:-1]] + [goal]
        return PlanResult(
            path=path,
            cells=cells,
            expanded_cells=expanded,
            ortho_steps=len(cells) - 1 - diag,
            diag_steps=diag,
            turns=count_turns(smoothed),
            length_m=path_length(path),
            time_ms=(time.perf_counter() - started) * 1000.0,
        )

    def _search(self, grid: GridMap, clearance: np.ndarray, blocked: np.ndarray,
                start: Cell, goal: Cell) -> Tuple[Optional[List[Cell]], int]:
        spec, config = self.spec, self.config

        def passable(current: Cell, cell: Cell) -> bool:
            if not grid.contains(cell):
                return False
            if not config.allow_unknown and grid.cells[cell] < 0:
                return False
            if not blocked[cell]:
                return True
            # Із зони відступу можна лише виходити, віддаляючись від перешкоди.
            return bool(blocked[current]) and clearance[cell] > clearance[current]

        queue = [(spec.weight * spec.heuristic(start, goal), 0.0, start)]
        cost = {start: 0.0}
        parent: Dict[Cell, Cell] = {}
        closed = set()
        while queue:
            _, current_cost, current = heapq.heappop(queue)
            if current in closed:
                continue
            closed.add(current)
            if current == goal:
                return _restore(parent, goal), len(closed)
            for dr, dc, step in spec.steps:
                cell = (current[0] + dr, current[1] + dc)
                if cell in closed or not passable(current, cell):
                    continue
                # Заборона діагонального переходу крізь кут перешкоди.
                if dr and dc and not (passable(current, (current[0] + dr, current[1]))
                                      and passable(current, (current[0], current[1] + dc))):
                    continue
                multiplier = config.unknown_cost_mult if grid.cells[cell] < 0 else 1.0
                new_cost = current_cost + step * multiplier
                if new_cost < cost.get(cell, math.inf):
                    cost[cell] = new_cost
                    parent[cell] = current
                    priority = new_cost + spec.weight * spec.heuristic(cell, goal)
                    heapq.heappush(queue, (priority, new_cost, cell))
        return None, len(closed)


def _restore(parent: Dict[Cell, Cell], goal: Cell) -> List[Cell]:
    cells = [goal]
    while cells[-1] in parent:
        cells.append(parent[cells[-1]])
    return cells[::-1]


def count_turns(cells: List[Cell]) -> int:
    """Кількість змін напрямку між послідовними сегментами."""
    turns = 0
    for a, b, c in zip(cells, cells[1:], cells[2:]):
        cross = (b[0] - a[0]) * (c[1] - b[1]) - (b[1] - a[1]) * (c[0] - b[0])
        turns += cross != 0
    return turns
