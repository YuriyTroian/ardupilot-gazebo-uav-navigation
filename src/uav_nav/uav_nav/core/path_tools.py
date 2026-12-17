"""Обробка шляху: пряма видимість, скорочення, згладжування, показники."""
import math

SMOOTHING_MODES = ("off", "one_iteration", "until_converged")


def bresenham(a, b):
    """Клітини відрізка a->b (алгоритм Брезенхема), включно з кінцями."""
    (x0, y0), (x1, y1) = a, b
    dx, dy = abs(x1 - x0), abs(y1 - y0)
    sx = 1 if x0 < x1 else -1
    sy = 1 if y0 < y1 else -1
    err = dx - dy
    cells = []
    while True:
        cells.append((x0, y0))
        if (x0, y0) == (x1, y1):
            return cells
        e2 = 2 * err
        if e2 > -dy:
            err -= dy
            x0 += sx
        if e2 < dx:
            err += dx
            y0 += sy


def line_of_sight(grid, a, b):
    """True, якщо відрізок a->b не перетинає заблоковані клітини.

    Діагональний крок також не може «зрізати» кут перешкоди.
    """
    cells = bresenham(a, b)
    for cell in cells:
        if not grid.is_free(*cell):
            return False
    for (x0, y0), (x1, y1) in zip(cells, cells[1:]):
        if x0 != x1 and y0 != y1:
            if not (grid.is_free(x1, y0) and grid.is_free(x0, y1)):
                return False
    return True


def remove_collinear(cells):
    """Видаляє проміжні точки, що лежать на одній прямій."""
    if len(cells) < 3:
        return list(cells)
    result = [cells[0]]
    for prev, cur, nxt in zip(cells, cells[1:], cells[2:]):
        cross = ((cur[0] - prev[0]) * (nxt[1] - cur[1])
                 - (cur[1] - prev[1]) * (nxt[0] - cur[0]))
        if cross != 0:
            result.append(cur)
    result.append(cells[-1])
    return result


def _shortcut_pass(grid, cells):
    """Один прохід: точка зайва, якщо остання залишена бачить наступну."""
    result = [cells[0]]
    for i in range(1, len(cells) - 1):
        if not line_of_sight(grid, result[-1], cells[i + 1]):
            result.append(cells[i])
    result.append(cells[-1])
    return result


def smooth_path(grid, cells, mode="until_converged"):
    """Скорочує та згладжує шлях.

    off             - лише видалення точок на одній прямій;
    one_iteration   - плюс один прохід скорочення за прямою видимістю;
    until_converged - проходи повторюються, доки шлях змінюється.
    """
    if mode not in SMOOTHING_MODES:
        raise ValueError(f"Невідомий режим згладжування '{mode}'")
    path = remove_collinear(cells)
    if mode == "off" or len(path) < 3:
        return path
    while True:
        shorter = remove_collinear(_shortcut_pass(grid, path))
        changed = shorter != path
        path = shorter
        if mode == "one_iteration" or not changed or len(path) < 3:
            return path


def path_length(points):
    """Сума довжин сегментів ламаної (одиниці вимірювання точок)."""
    return sum(math.dist(a, b) for a, b in zip(points, points[1:]))


def count_turns(points, angle_eps=1e-3):
    """Кількість змін напрямку між послідовними сегментами."""
    turns = 0
    for a, b, c in zip(points, points[1:], points[2:]):
        h1 = math.atan2(b[1] - a[1], b[0] - a[0])
        h2 = math.atan2(c[1] - b[1], c[0] - b[0])
        diff = abs((h2 - h1 + math.pi) % (2 * math.pi) - math.pi)
        if diff > angle_eps:
            turns += 1
    return turns


def _point_segment_distance(p, a, b):
    ax, ay, bx, by = a[0], a[1], b[0], b[1]
    dx, dy = bx - ax, by - ay
    length_sq = dx * dx + dy * dy
    if length_sq == 0:
        return math.dist(p, a)
    t = max(0.0, min(1.0, ((p[0] - ax) * dx + (p[1] - ay) * dy) / length_sq))
    return math.hypot(p[0] - (ax + t * dx), p[1] - (ay + t * dy))


def remaining_path(points, position):
    """Частина шляху попереду: позиція + точки після найближчого сегмента."""
    if len(points) < 2:
        return [tuple(position)] + [tuple(p) for p in points]
    distances = [_point_segment_distance(position, a, b)
                 for a, b in zip(points, points[1:])]
    nearest = distances.index(min(distances))
    return [tuple(position)] + [tuple(p) for p in points[nearest + 1:]]


def polyline_blocked(grid, points_world):
    """True, якщо будь-який сегмент шляху (у метрах) заходить у заблоковану клітину."""
    cells = [grid.world_to_cell(x, y) for x, y in points_world]
    if any(not grid.in_bounds(*c) for c in cells):
        return True
    if len(cells) == 1:
        return not grid.is_free(*cells[0])
    return any(not line_of_sight(grid, a, b) for a, b in zip(cells, cells[1:]))
