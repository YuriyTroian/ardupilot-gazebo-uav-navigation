"""Маршрут із контрольних точок: завантаження, абсолютні цілі, перевірка досягнення."""
import math
from dataclasses import dataclass
from typing import List, Tuple

import yaml

Point = Tuple[float, float]


@dataclass(frozen=True)
class Route:
    """Контрольні точки як зміщення (dx, dy) від початкового положення."""

    route_id: str
    offsets: Tuple[Point, ...]

    def __post_init__(self):
        if len(self.offsets) < 4:
            raise ValueError("Маршрут має містити щонайменше 4 точки (FR-4)")


def parse_route(data) -> Route:
    """Створює Route зі словника {route: {id, points: [[dx, dy], ...]}}."""
    try:
        section = data["route"]
        points = tuple((float(p[0]), float(p[1])) for p in section["points"])
        return Route(str(section.get("id", "route")), points)
    except (KeyError, TypeError, IndexError, ValueError) as error:
        raise ValueError(f"Некоректний опис маршруту: {error}") from error


def load_route(path) -> Route:
    with open(path, "r", encoding="utf-8") as handle:
        return parse_route(yaml.safe_load(handle))


def absolute_targets(start: Point, offsets, sign=-1.0) -> List[Point]:
    """Формули (3) і (4): x_target = x0 + sign*dx (sign = -1 за методичкою)."""
    x0, y0 = start
    return [(x0 + sign * dx, y0 + sign * dy) for dx, dy in offsets]


def reach_error(actual: Point, target: Point) -> float:
    """Формула (8): відстань між фактичною та заданою позиціями."""
    return math.hypot(actual[0] - target[0], actual[1] - target[1])


def is_reached(actual: Point, target: Point, tolerance: float) -> bool:
    return reach_error(actual, target) <= tolerance


class MissionPlan:
    """Послідовність абсолютних цілей і індекс поточної."""

    def __init__(self, targets):
        self.targets = list(targets)
        self.index = 0

    @property
    def finished(self):
        return self.index >= len(self.targets)

    @property
    def current(self):
        if self.finished:
            raise IndexError("усі точки вже пройдено")
        return self.targets[self.index]

    def advance(self):
        self.index += 1
        return not self.finished
