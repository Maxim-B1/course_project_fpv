"""Згладжування шляху зі збереженням безпечного відступу."""
from typing import List, Tuple

import numpy as np

Cell = Tuple[int, int]


def line_is_free(start: Cell, end: Cell, blocked: np.ndarray) -> bool:
    """Чи вільні всі клітини, яких торкається відрізок (алгоритм Брезенхема із суперпокриттям)."""
    row, col = start
    dr, dc = abs(end[0] - row), abs(end[1] - col)
    step_r = 1 if end[0] >= row else -1
    step_c = 1 if end[1] >= col else -1
    error = dc - dr
    if blocked[row, col]:
        return False
    while (row, col) != end:
        doubled = 2 * error
        move_c, move_r = doubled > -dr, doubled < dc
        if move_c and move_r and (blocked[row + step_r, col] or blocked[row, col + step_c]):
            return False
        if move_c:
            error -= dr
            col += step_c
        if move_r:
            error += dc
            row += step_r
        if blocked[row, col]:
            return False
    return True


def _shorten_once(cells: List[Cell], blocked: np.ndarray) -> List[Cell]:
    """Один прохід: прибирає вершину, якщо її сусідів можна з'єднати прямою."""
    result = [cells[0]]
    for index in range(1, len(cells) - 1):
        if not line_is_free(result[-1], cells[index + 1], blocked):
            result.append(cells[index])
    result.append(cells[-1])
    return result


def smooth_path(cells: List[Cell], blocked: np.ndarray, mode: str) -> List[Cell]:
    """mode: none - вимкнено, single - одна ітерація, until_converged - до припинення змін."""
    if mode == "none" or len(cells) < 3:
        return list(cells)
    current = _shorten_once(cells, blocked)
    while mode == "until_converged":
        shorter = _shorten_once(current, blocked)
        if shorter == current:
            break
        current = shorter
    return current
