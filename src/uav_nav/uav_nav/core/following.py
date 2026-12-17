"""Логіка проходження шляху без ROS: вибір цілі, профіль швидкості, сектор LiDAR."""
import math


def speed_profile(distance, v_max, gain=0.8, v_min=0.12, turn_angle=0.0):
    """Швидкість як функція відстані до цілі, не вище v_max.

    gain      - коефіцієнт пропорційного регулятора, 1/с;
    v_min     - мінімальна швидкість, щоб дрон не «застрягав» біля точки;
    turn_angle - кут повороту на цій точці, рад; великий поворот зменшує швидкість.
    """
    if distance <= 0:
        return 0.0
    turn_factor = 1.0 - 0.5 * min(abs(turn_angle), math.pi) / math.pi
    speed = min(v_max * turn_factor, gain * distance)
    return max(min(speed, v_max), min(v_min, v_max))


def turn_angle_at(prev_point, point, next_point):
    """Кут повороту в точці між сегментами prev->point та point->next."""
    h1 = math.atan2(point[1] - prev_point[1], point[0] - prev_point[0])
    h2 = math.atan2(next_point[1] - point[1], next_point[0] - point[0])
    return abs((h2 - h1 + math.pi) % (2 * math.pi) - math.pi)


class PathTracker:
    """Тримає шлях і вказує поточну проміжну точку."""

    def __init__(self, waypoints, switch_radius):
        self.waypoints = [tuple(p) for p in waypoints]
        self.switch_radius = switch_radius
        self.index = 1 if len(self.waypoints) > 1 else 0

    @property
    def empty(self):
        return not self.waypoints

    @property
    def final(self):
        return self.waypoints[-1]

    @property
    def on_last(self):
        return self.index >= len(self.waypoints) - 1

    @property
    def target(self):
        return self.waypoints[self.index]

    def update(self, position):
        """Переходить до наступної точки, якщо поточна проміжна досягнута."""
        while (not self.on_last
               and math.dist(position, self.target) <= self.switch_radius):
            self.index += 1
        return self.target

    def upcoming_turn(self):
        """Кут повороту на поточній проміжній точці (0 для останньої)."""
        if self.on_last or self.index == 0:
            return 0.0
        return turn_angle_at(self.waypoints[self.index - 1],
                             self.waypoints[self.index],
                             self.waypoints[self.index + 1])


def velocity_towards(position, target, speed):
    """Вектор швидкості (vx, vy) у напрямку цілі з модулем speed."""
    dx, dy = target[0] - position[0], target[1] - position[1]
    dist = math.hypot(dx, dy)
    if dist < 1e-9 or speed <= 0:
        return 0.0, 0.0
    return speed * dx / dist, speed * dy / dist


def sector_min_range(ranges, angle_min, angle_increment, center, half_width,
                     range_min, range_max):
    """Мінімальна коректна відстань LiDAR у секторі center ± half_width (рад).

    Некоректні значення (nan, inf, поза [range_min, range_max]) ігноруються.
    Повертає None, якщо в секторі немає коректних вимірів.
    """
    best = None
    for i, value in enumerate(ranges):
        if not (range_min <= value <= range_max):  # також відсікає nan та inf
            continue
        angle = angle_min + i * angle_increment
        diff = (angle - center + math.pi) % (2 * math.pi) - math.pi
        if abs(diff) <= half_width and (best is None or value < best):
            best = value
    return best


def min_valid_range(ranges, range_min, range_max):
    """Найменше коректне значення LiDAR у всьому скані (або None)."""
    valid = [v for v in ranges if range_min <= v <= range_max]
    return min(valid) if valid else None
