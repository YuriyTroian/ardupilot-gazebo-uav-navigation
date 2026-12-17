"""Правила безпечного стану (FR-12) та сторожові таймери без ROS."""
from dataclasses import dataclass
from typing import Optional


class Watchdog:
    """Спрацьовує, якщо з моменту старту минуло більше timeout секунд."""

    def __init__(self, timeout):
        self.timeout = timeout
        self.started_at = None

    def start(self, now):
        self.started_at = now

    def stop(self):
        self.started_at = None

    @property
    def running(self):
        return self.started_at is not None

    def elapsed(self, now):
        return 0.0 if self.started_at is None else now - self.started_at

    def expired(self, now):
        return self.running and self.elapsed(now) > self.timeout


@dataclass(frozen=True)
class SafetyEvent:
    reason: str
    detail: str


@dataclass(frozen=True)
class SafetyLimits:
    critical_distance: float = 0.25
    scan_timeout: float = 3.0
    odometry_timeout: float = 3.0
    pose_timeout: float = 10.0


def evaluate_safety(limits: SafetyLimits, min_range: Optional[float],
                    scan_age: Optional[float], odometry_age: Optional[float],
                    armed: Optional[bool],
                    pose_age: Optional[float] = 0.0) -> Optional[SafetyEvent]:
    """Повертає подію небезпеки або None, якщо стан штатний.

    age = None означає, що даних не було взагалі (pose_age - вік пози SLAM).
    """
    if armed is False:
        return SafetyEvent("unexpected_disarm", "двигуни роззброєно під час польоту")
    if scan_age is None or scan_age > limits.scan_timeout:
        return SafetyEvent("lidar_lost", f"немає даних LiDAR (вік {scan_age})")
    if odometry_age is None or odometry_age > limits.odometry_timeout:
        return SafetyEvent("odometry_lost", f"немає одометрії (вік {odometry_age})")
    if pose_age is None or pose_age > limits.pose_timeout:
        return SafetyEvent("pose_lost", f"поза SLAM не оновлюється (вік {pose_age})")
    if min_range is not None and min_range < limits.critical_distance:
        return SafetyEvent(
            "obstacle_too_close",
            f"відстань {min_range:.2f} м < {limits.critical_distance:.2f} м")
    return None
