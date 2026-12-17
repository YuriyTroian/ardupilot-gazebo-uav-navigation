"""Повний конвеєр планування: карта -> розширення -> пошук -> скорочення -> шлях у метрах."""
import time
from dataclasses import dataclass
from typing import List, Optional, Tuple

from .path_tools import count_turns, path_length, polyline_blocked, smooth_path
from .planners import create_planner, create_planner_from_variant


@dataclass
class PlannerSettings:
    variant: str = "B"               # код алгоритму з таблиці 10 (A, B, C, D)
    algorithm: str = ""              # якщо задано, замінює variant (напр. "astar")
    neighbors: int = 8
    heuristic: str = "diagonal"
    weight: float = 1.0
    safety_margin: float = 0.5
    smoothing_mode: str = "until_converged"
    unknown_blocked: bool = False
    unknown_penalty: float = 0.5
    start_search_radius: float = 1.0
    occupied_threshold: int = 50


@dataclass
class PlannedPath:
    waypoints: List[Tuple[float, float]]
    raw_cells: List[Tuple[int, int]]
    length_m: float
    time_ms: float
    expanded: int
    hv_moves: int
    diag_moves: int
    turns: int


class PathPlanningService:
    """Будує безпечний шлях між двома точками світу за поточною картою."""

    def __init__(self, settings: PlannerSettings):
        self.settings = settings
        if settings.algorithm:
            self.planner = create_planner(
                settings.algorithm, neighbors=settings.neighbors,
                heuristic=settings.heuristic, weight=settings.weight)
        else:
            self.planner = create_planner_from_variant(settings.variant)

    def planning_grid(self, grid_map):
        s = self.settings
        return grid_map.to_planning_grid(
            s.safety_margin, s.unknown_blocked, s.unknown_penalty,
            s.occupied_threshold)

    def plan(self, grid_map, start_xy, goal_xy) -> Optional[PlannedPath]:
        """Повертає PlannedPath або None, якщо шляху немає."""
        t0 = time.perf_counter()
        grid = self.planning_grid(grid_map)
        radius = self.settings.start_search_radius / grid.resolution
        start = grid.nearest_free(*grid.world_to_cell(*start_xy), radius)
        goal = grid.nearest_free(*grid.world_to_cell(*goal_xy), radius / 2)
        if start is None or goal is None:
            return None
        result = self.planner.plan(grid, start, goal)
        if not result.found:
            return None
        cells = smooth_path(grid, result.path, self.settings.smoothing_mode)
        waypoints = [grid.cell_to_world(*c) for c in cells]
        waypoints[0] = tuple(start_xy)
        waypoints[-1] = tuple(goal_xy)
        elapsed_ms = (time.perf_counter() - t0) * 1000.0
        return PlannedPath(
            waypoints=waypoints, raw_cells=result.path,
            length_m=path_length(waypoints), time_ms=elapsed_ms,
            expanded=result.expanded, hv_moves=result.hv_moves,
            diag_moves=result.diag_moves, turns=count_turns(waypoints))

    def is_path_blocked(self, grid_map, waypoints, grace_m=0.0) -> bool:
        """Перевіряє, чи шлях досі безпечний на оновленій карті.

        grace_m - радіус навколо першої точки, де розширення перешкод ігнорується
        (дрон уже може перебувати поблизу стіни, і це не привід для перебудови).
        """
        grid = self.planning_grid(grid_map)
        if grace_m > 0 and waypoints:
            col, row = grid.world_to_cell(*waypoints[0])
            r = int(grace_m / grid.resolution)
            grid.blocked[max(row - r, 0):row + r + 1, max(col - r, 0):col + r + 1] = False
        return polyline_blocked(grid, waypoints)
