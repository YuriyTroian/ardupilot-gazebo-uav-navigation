"""Евристики для планувальника на сітці (вартість кроку: 1 і sqrt(2))."""
import math

DIAGONAL_COST = math.sqrt(2.0)


def zero(dx, dy):
    """h(n) = 0 -> алгоритм Дейкстри."""
    return 0.0


def manhattan(dx, dy):
    """Для чотирьозв'язної сітки."""
    return float(abs(dx) + abs(dy))


def diagonal(dx, dy):
    """Октильна відстань для восьмизв'язної сітки (кроки 1 та sqrt(2))."""
    dx, dy = abs(dx), abs(dy)
    return (dx + dy) + (DIAGONAL_COST - 2.0) * min(dx, dy)


def euclidean(dx, dy):
    return math.hypot(dx, dy)


HEURISTICS = {
    "zero": zero,
    "manhattan": manhattan,
    "diagonal": diagonal,
    "euclidean": euclidean,
}


def get_heuristic(name):
    try:
        return HEURISTICS[name]
    except KeyError:
        raise ValueError(
            f"Невідома евристика '{name}'. Доступні: {sorted(HEURISTICS)}")
