"""Планувальники шляху на сітці та реєстр алгоритмів.

Нові алгоритми додаються класом-нащадком GridPlanner і декоратором
@register_planner, без змін у вузлах керування місією та виконання шляху.
"""
import heapq
import math
import time
from abc import ABC, abstractmethod
from dataclasses import dataclass, field
from typing import List, Tuple

from .heuristics import DIAGONAL_COST, get_heuristic

Cell = Tuple[int, int]

NEIGHBORS_4 = ((1, 0), (-1, 0), (0, 1), (0, -1))
NEIGHBORS_8 = NEIGHBORS_4 + ((1, 1), (1, -1), (-1, 1), (-1, -1))


@dataclass
class PlanResult:
    """Результат планування та показники роботи алгоритму."""

    found: bool
    path: List[Cell] = field(default_factory=list)
    cost: float = math.inf
    expanded: int = 0
    time_ms: float = 0.0

    @property
    def hv_moves(self):
        return sum(1 for a, b in zip(self.path, self.path[1:])
                   if a[0] == b[0] or a[1] == b[1])

    @property
    def diag_moves(self):
        return max(len(self.path) - 1, 0) - self.hv_moves


class GridPlanner(ABC):
    """Інтерфейс планувальника: сітка + початок + ціль -> PlanResult."""

    @abstractmethod
    def plan(self, grid, start: Cell, goal: Cell) -> PlanResult:
        raise NotImplementedError


PLANNERS = {}


def register_planner(name):
    def decorator(cls):
        PLANNERS[name] = cls
        return cls
    return decorator


def create_planner(name, **options):
    """Фабрика: створює планувальник за назвою з реєстру."""
    try:
        cls = PLANNERS[name]
    except KeyError:
        raise ValueError(
            f"Невідомий планувальник '{name}'. Доступні: {sorted(PLANNERS)}")
    return cls(**options)


@register_planner("astar")
class AStarPlanner(GridPlanner):
    """A* / Weighted A*: f(n) = g(n) + w * h(n).

    Вартість горизонтального/вертикального кроку 1, діагонального sqrt(2).
    Діагональ заборонена, якщо будь-яка з двох бічних клітин зайнята.
    """

    def __init__(self, neighbors=8, heuristic="diagonal", weight=1.0):
        if neighbors not in (4, 8):
            raise ValueError("neighbors має бути 4 або 8")
        if weight < 0:
            raise ValueError("weight не може бути від'ємним")
        self.neighbors = neighbors
        self.heuristic_name = heuristic
        self.heuristic = get_heuristic(heuristic)
        self.weight = float(weight)

    def plan(self, grid, start, goal):
        t0 = time.perf_counter()
        result = self._search(grid, start, goal)
        result.time_ms = (time.perf_counter() - t0) * 1000.0
        return result

    def _search(self, grid, start, goal):
        if not (grid.is_free(*start) and grid.is_free(*goal)):
            return PlanResult(found=False)
        width = grid.width
        blocked = grid.blocked.ravel().tolist()
        penalty = None if grid.penalty is None else grid.penalty.ravel().tolist()
        offsets = NEIGHBORS_8 if self.neighbors == 8 else NEIGHBORS_4
        h, w = self.heuristic, self.weight

        start_i, goal_i = start[1] * width + start[0], goal[1] * width + goal[0]
        g_score = {start_i: 0.0}
        parent = {start_i: None}
        closed = set()
        counter = 0
        heap = [(w * h(goal[0] - start[0], goal[1] - start[1]), 0, start_i)]
        expanded = 0

        while heap:
            _, _, current = heapq.heappop(heap)
            if current in closed:
                continue
            closed.add(current)
            expanded += 1
            if current == goal_i:
                return PlanResult(True, self._rebuild(parent, current, width),
                                  g_score[current], expanded)
            cx, cy = current % width, current // width
            for dx, dy in offsets:
                nx, ny = cx + dx, cy + dy
                if not (0 <= nx < width and 0 <= ny < grid.height):
                    continue
                ni = ny * width + nx
                if blocked[ni] or ni in closed:
                    continue
                if dx != 0 and dy != 0:
                    if blocked[cy * width + nx] or blocked[ny * width + cx]:
                        continue
                    step = DIAGONAL_COST
                else:
                    step = 1.0
                if penalty is not None:
                    step += penalty[ni]
                new_g = g_score[current] + step
                if new_g < g_score.get(ni, math.inf):
                    g_score[ni] = new_g
                    parent[ni] = current
                    counter += 1
                    f = new_g + w * h(goal[0] - nx, goal[1] - ny)
                    heapq.heappush(heap, (f, counter, ni))
        return PlanResult(found=False, expanded=expanded)

    @staticmethod
    def _rebuild(parent, node, width):
        path = []
        while node is not None:
            path.append((node % width, node // width))
            node = parent[node]
        path.reverse()
        return path


@register_planner("dijkstra")
class DijkstraPlanner(AStarPlanner):
    """Алгоритм Дейкстри: A* з h(n) = 0 (за замовчуванням 8 сусідів)."""

    def __init__(self, neighbors=8, **_ignored):
        super().__init__(neighbors=neighbors, heuristic="zero", weight=0.0)


# Таблиця 10 методички: код алгоритму -> параметри планувальника
VARIANT_PRESETS = {
    "A": dict(name="astar", neighbors=4, heuristic="manhattan", weight=1.0),
    "B": dict(name="astar", neighbors=8, heuristic="diagonal", weight=1.0),
    "C": dict(name="astar", neighbors=8, heuristic="diagonal", weight=1.5),
    "D": dict(name="dijkstra", neighbors=8),
}


def create_planner_from_variant(code):
    """Створює планувальник за кодом алгоритму A/B/C/D з таблиці 10."""
    try:
        preset = dict(VARIANT_PRESETS[code.upper()])
    except KeyError:
        raise ValueError(f"Невідомий код алгоритму '{code}'")
    return create_planner(preset.pop("name"), **preset)
