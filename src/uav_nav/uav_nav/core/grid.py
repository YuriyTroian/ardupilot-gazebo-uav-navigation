"""Модель двовимірної карти: перетворення координат, розширення перешкод."""
import math
from dataclasses import dataclass

import numpy as np

FREE = 0
OCCUPIED = 100
UNKNOWN = -1


@dataclass(frozen=True)
class GridGeometry:
    """Геометрія сітки: розмір клітини, початок координат, розміри."""

    resolution: float
    origin_x: float
    origin_y: float
    width: int
    height: int

    def world_to_cell(self, x, y):
        """Формули (5) і (6): метри -> (col, row)."""
        col = math.floor((x - self.origin_x) / self.resolution)
        row = math.floor((y - self.origin_y) / self.resolution)
        return col, row

    def cell_to_world(self, col, row):
        """Центр клітини в метрах."""
        x = self.origin_x + (col + 0.5) * self.resolution
        y = self.origin_y + (row + 0.5) * self.resolution
        return x, y

    def in_bounds(self, col, row):
        return 0 <= col < self.width and 0 <= row < self.height


class GridMap(GridGeometry):
    """Карта зайнятості (значення 0 / 100 / -1, як у nav_msgs/OccupancyGrid)."""

    def __init__(self, resolution, origin_x, origin_y, data):
        data = np.asarray(data, dtype=np.int8)
        if data.ndim != 2:
            raise ValueError("data має бути двовимірним масивом (row, col)")
        if resolution <= 0:
            raise ValueError("resolution має бути додатнім")
        height, width = data.shape
        super().__init__(resolution, origin_x, origin_y, width, height)
        object.__setattr__(self, "data", data)

    @classmethod
    def from_flat(cls, width, height, resolution, origin_x, origin_y, flat):
        """Створює карту з плоского масиву повідомлення OccupancyGrid."""
        flat = np.asarray(flat, dtype=np.int8)
        if flat.size != width * height:
            raise ValueError("розмір масиву не збігається з width*height")
        return cls(resolution, origin_x, origin_y, flat.reshape(height, width))

    def occupied_mask(self, threshold=50):
        return self.data >= threshold

    def unknown_mask(self):
        return self.data == UNKNOWN

    def to_planning_grid(self, safety_margin, unknown_blocked=False,
                         unknown_penalty=0.0, occupied_threshold=50):
        """Будує сітку планування: зайняті клітини розширено на safety_margin."""
        blocked = self.occupied_mask(occupied_threshold)
        if unknown_blocked:
            blocked = blocked | self.unknown_mask()
        blocked = inflate_mask(blocked, safety_margin / self.resolution)
        penalty = None
        if not unknown_blocked and unknown_penalty > 0:
            penalty = np.where(self.unknown_mask(), float(unknown_penalty), 0.0)
        return PlanningGrid(self.resolution, self.origin_x, self.origin_y,
                            blocked, penalty)


class PlanningGrid(GridGeometry):
    """Сітка для планувальника: заблоковані клітини та додаткова вартість."""

    def __init__(self, resolution, origin_x, origin_y, blocked, penalty=None):
        blocked = np.asarray(blocked, dtype=bool)
        height, width = blocked.shape
        super().__init__(resolution, origin_x, origin_y, width, height)
        object.__setattr__(self, "blocked", blocked)
        object.__setattr__(self, "penalty", penalty)

    def is_free(self, col, row):
        return self.in_bounds(col, row) and not self.blocked[row, col]

    def nearest_free(self, col, row, max_radius_cells):
        """Найближча вільна клітина в межах радіуса (пошук кільцями)."""
        if self.is_free(col, row):
            return col, row
        best, best_d2 = None, None
        r = int(max_radius_cells)
        for dr in range(-r, r + 1):
            for dc in range(-r, r + 1):
                d2 = dr * dr + dc * dc
                if d2 > max_radius_cells ** 2:
                    continue
                if self.is_free(col + dc, row + dr):
                    if best_d2 is None or d2 < best_d2:
                        best, best_d2 = (col + dc, row + dr), d2
        return best


def inflate_mask(mask, radius_cells):
    """Розширює справжні клітини маски на radius_cells (круговий елемент)."""
    mask = np.asarray(mask, dtype=bool)
    if radius_cells <= 0:
        return mask.copy()
    out = mask.copy()
    height, width = mask.shape
    r = int(math.ceil(radius_cells))
    limit = radius_cells * radius_cells + 1e-9
    for dy in range(-r, r + 1):
        for dx in range(-r, r + 1):
            if (dx == 0 and dy == 0) or dx * dx + dy * dy > limit:
                continue
            dst_rows = slice(max(0, dy), height + min(0, dy))
            src_rows = slice(max(0, -dy), height + min(0, -dy))
            dst_cols = slice(max(0, dx), width + min(0, dx))
            src_cols = slice(max(0, -dx), width + min(0, -dx))
            out[dst_rows, dst_cols] |= mask[src_rows, src_cols]
    return out
