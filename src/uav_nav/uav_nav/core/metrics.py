"""Збирання показників експерименту (таблиця 7 методички) без ROS."""
import math
from dataclasses import dataclass, field
from typing import List, Optional


@dataclass
class PlanRecord:
    kind: str                 # "plan" або "replan"
    goal_index: int
    length_m: float
    time_ms: float
    expanded: int
    hv_moves: int
    diag_moves: int
    turns: int


@dataclass
class MissionMetrics:
    """Накопичує показники польоту та формує підсумок."""

    parameter_name: str = ""
    parameter_value: Optional[float] = None
    plans: List[PlanRecord] = field(default_factory=list)
    waypoint_errors: List[float] = field(default_factory=list)
    odometry_distance: float = 0.0
    min_obstacle_distance: Optional[float] = None
    takeoff_time: Optional[float] = None
    landing_time: Optional[float] = None
    success: Optional[bool] = None
    result_reason: str = ""
    _last_xy: Optional[tuple] = None

    def add_odometry(self, x, y):
        if self._last_xy is not None:
            self.odometry_distance += math.hypot(x - self._last_xy[0],
                                                 y - self._last_xy[1])
        self._last_xy = (x, y)

    def add_lidar_min(self, value):
        if value is None:
            return
        if self.min_obstacle_distance is None or value < self.min_obstacle_distance:
            self.min_obstacle_distance = value

    def add_plan(self, record: PlanRecord):
        self.plans.append(record)

    def add_waypoint_error(self, error):
        self.waypoint_errors.append(error)

    def mark_takeoff(self, t):
        if self.takeoff_time is None:
            self.takeoff_time = t

    def finish(self, t, success, reason=""):
        self.landing_time = t
        self.success = success
        self.result_reason = reason

    @property
    def mission_duration(self):
        if self.takeoff_time is None or self.landing_time is None:
            return None
        return self.landing_time - self.takeoff_time

    def summary(self):
        """Підсумкові показники у вигляді словника (для JSON/CSV)."""
        first = [p for p in self.plans if p.kind == "plan"]
        replans = [p for p in self.plans if p.kind == "replan"]
        times = [p.time_ms for p in self.plans]
        errors = self.waypoint_errors
        return {
            "parameter_name": self.parameter_name,
            "parameter_value": self.parameter_value,
            "planned_length_m": round(sum(p.length_m for p in first), 3),
            "replanned_length_m": round(sum(p.length_m for p in replans), 3),
            "distance_flown_m": round(self.odometry_distance, 3),
            "planning_time_total_ms": round(sum(times), 2),
            "planning_time_mean_ms": round(sum(times) / len(times), 2) if times else None,
            "planning_time_max_ms": round(max(times), 2) if times else None,
            "expanded_cells": sum(p.expanded for p in self.plans),
            "replans": len(replans),
            "hv_moves": sum(p.hv_moves for p in first),
            "diag_moves": sum(p.diag_moves for p in first),
            "turns": sum(p.turns for p in first),
            "mission_duration_s": (None if self.mission_duration is None
                                   else round(self.mission_duration, 2)),
            "min_obstacle_distance_m": (None if self.min_obstacle_distance is None
                                        else round(self.min_obstacle_distance, 3)),
            "waypoint_errors_m": [round(e, 3) for e in errors],
            "waypoint_error_mean_m": round(sum(errors) / len(errors), 3) if errors else None,
            "waypoint_error_max_m": round(max(errors), 3) if errors else None,
            "waypoints_reached": len(errors),
            "success": self.success,
            "result_reason": self.result_reason,
        }
