"""Вузол логера: телеметрія, події та підсумкові показники експерименту."""
import csv
import json
import os
import time

import numpy as np
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import LaserScan

from uav_nav.core.following import min_valid_range
from uav_nav.core.metrics import MissionMetrics, PlanRecord
from uav_nav.ros import topics
from uav_nav.ros.runner import run_node

MEASURED_STATES = {"CLIMB", "NAVIGATE", "SETTLE"}


class MetricsLogger(Node):
    def __init__(self):
        super().__init__("metrics_logger")
        p = self.declare_parameter
        base = p("output_dir", "").value or os.path.join(
            os.path.expanduser("~"), "uav_nav_runs")
        run_name = p("run_name", "run").value
        self.scenario = p("scenario", "t2_baseline").value
        self.min_range = p("min_valid_range", 0.12).value
        self.max_range = p("max_valid_range", 10.0).value
        parameter_name = p("parameter_name", "safety_margin").value
        parameter_value = p("parameter_value", 0.5).value

        stamp = time.strftime("%Y%m%d_%H%M%S")
        self.run_dir = os.path.join(base, f"{run_name}_{stamp}")
        os.makedirs(self.run_dir, exist_ok=True)
        self.metrics = MissionMetrics(parameter_name, float(parameter_value))
        self.state = ""
        self.written = False
        self.last_odom = None
        self.last_min = None
        self.last_map = None
        self.paths = []

        self.events = open(os.path.join(self.run_dir, "events.log"), "w", encoding="utf-8")
        self.telemetry_file = open(os.path.join(self.run_dir, "telemetry.csv"), "w",
                                   newline="", encoding="utf-8")
        self.telemetry = csv.writer(self.telemetry_file)
        self.telemetry.writerow(["t", "state", "x", "y", "z", "min_range"])

        map_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(OccupancyGrid, "/map", self._on_map, map_qos)
        self.create_subscription(Odometry, "/odometry", self._on_odom, 10)
        self.create_subscription(LaserScan, "/scan", self._on_scan, 10)
        self.create_subscription(topics.String, topics.STATUS, self._on_status, 10)
        self.create_subscription(topics.String, topics.PLANNER_EVENT, self._on_planner, 10)
        self.create_subscription(topics.String, topics.FOLLOWER_EVENT, self._on_follower, 10)
        self.create_subscription(topics.String, topics.SAFETY_EVENT, self._on_safety, 10)
        self.create_timer(0.2, self._sample)
        self.get_logger().info(f"Журнал експерименту: {self.run_dir}")

    def _now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def _log(self, text):
        self.events.write(f"[{self._now():8.2f}] {text}\n")
        self.events.flush()

    def _on_odom(self, msg):
        p = msg.pose.pose.position
        self.last_odom = (p.x, p.y, p.z)
        if self.state in MEASURED_STATES:
            self.metrics.add_odometry(p.x, p.y)

    def _on_scan(self, msg):
        self.last_min = min_valid_range(
            msg.ranges, max(msg.range_min, self.min_range),
            min(msg.range_max, self.max_range))
        if self.state in MEASURED_STATES:
            self.metrics.add_lidar_min(self.last_min)

    def _on_status(self, msg):
        data = topics.from_msg(msg)
        state = data.get("state", "")
        if state != self.state:
            self._log(f"STATE {self.state} -> {state} {data.get('reason', '')}")
            if state == "CLIMB":
                self.metrics.mark_takeoff(data["t"])
                self.metrics.add_odometry(*self.last_odom[:2]) if self.last_odom else None
            self.state = state
        if state in ("DONE", "ABORTED") and not self.written:
            success = bool(data.get("success")) and state == "DONE"
            self.metrics.finish(data["t"], success, data.get("reason", ""))
            self._write_summary()

    def _on_map(self, msg):
        self.last_map = msg

    def _save_map(self):
        """Зберігає останню карту SLAM (для візуалізації в звіті)."""
        if self.last_map is None:
            return
        info = self.last_map.info
        data = np.array(self.last_map.data, dtype=np.int8).reshape(info.height, info.width)
        np.savez_compressed(
            os.path.join(self.run_dir, "map.npz"), data=data,
            resolution=info.resolution, origin=[info.origin.position.x,
                                                info.origin.position.y])

    def _on_planner(self, msg):
        data = topics.from_msg(msg)
        if data.get("event") == "planned":
            self.paths.append({"t": self._now(), **data})
        data.pop("path", None)
        self._log(f"PLANNER {json.dumps(data, ensure_ascii=False)}")
        if data.get("event") == "planned":
            self.metrics.add_plan(PlanRecord(
                data["kind"], data["goal_index"], data["length_m"], data["time_ms"],
                data["expanded"], data["hv_moves"], data["diag_moves"], data["turns"]))

    def _on_follower(self, msg):
        data = topics.from_msg(msg)
        self._log(f"FOLLOWER {json.dumps(data, ensure_ascii=False)}")
        if data.get("event") == "reached":
            self.metrics.add_waypoint_error(data["error"])

    def _on_safety(self, msg):
        self._log(f"SAFETY {msg.data}")

    def _sample(self):
        if self.last_odom is None or self.written:
            return
        x, y, z = self.last_odom
        self.telemetry.writerow([f"{self._now():.2f}", self.state, f"{x:.3f}",
                                 f"{y:.3f}", f"{z:.3f}",
                                 "" if self.last_min is None else f"{self.last_min:.3f}"])

    def _write_summary(self):
        self.written = True
        summary = self.metrics.summary()
        summary["scenario"] = self.scenario
        summary["run_dir"] = os.path.basename(self.run_dir)
        path = os.path.join(self.run_dir, "summary.json")
        with open(path, "w", encoding="utf-8") as handle:
            json.dump(summary, handle, ensure_ascii=False, indent=2)
        self.telemetry_file.flush()
        self._save_map()
        with open(os.path.join(self.run_dir, "paths.json"), "w", encoding="utf-8") as handle:
            json.dump(self.paths, handle, ensure_ascii=False)
        self._log(f"SUMMARY {json.dumps(summary, ensure_ascii=False)}")
        self.get_logger().info(f"Підсумок записано: {path}")

    def close(self):
        self.events.close()
        self.telemetry_file.close()


def main():
    run_node(MetricsLogger, on_exit=lambda n: n.close())


if __name__ == "__main__":
    main()
