"""Вузол менеджера місії: автомат станів від готовності системи до посадки."""
import os
from enum import Enum

import rclpy
from ament_index_python.packages import get_package_share_directory
from nav_msgs.msg import OccupancyGrid
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import LaserScan

from uav_nav.core.route import MissionPlan, absolute_targets, load_route
from uav_nav.core.safety import Watchdog
from uav_nav.ros import topics
from uav_nav.ros.flight_interface import FlightInterface
from uav_nav.ros.pose_provider import PoseProvider


class MissionState(Enum):
    WAIT_SYSTEM = "WAIT_SYSTEM"   # FR-1: перевірка готовності
    PREARM = "PREARM"
    SET_GUIDED = "SET_GUIDED"
    ARM = "ARM"
    TAKEOFF = "TAKEOFF"
    CLIMB = "CLIMB"
    NAVIGATE = "NAVIGATE"         # рух до поточної контрольної точки
    SETTLE = "SETTLE"             # пауза з нульовою командою після точки
    LANDING = "LANDING"
    LAND_WAIT = "LAND_WAIT"
    DONE = "DONE"
    ABORTED = "ABORTED"


FLYING = {MissionState.TAKEOFF, MissionState.CLIMB, MissionState.NAVIGATE,
          MissionState.SETTLE}
FINAL = {MissionState.DONE, MissionState.ABORTED}


class MissionManager(Node):
    def __init__(self):
        super().__init__("mission_manager")
        p = self.declare_parameter
        self.altitude = p("takeoff_altitude", 1.5).value
        self.altitude_tolerance = p("takeoff_altitude_tolerance", 0.15).value
        self.tolerance = p("goal_tolerance", 0.20).value
        self.settle_time = p("waypoint_settle_time", 1.0).value
        self.offset_sign = p("offset_sign", -1.0).value
        self.land_altitude = p("land_altitude_threshold", 0.15).value
        route_file = p("route_file", "").value or os.path.join(
            get_package_share_directory("uav_nav"), "config", "route_R08.yaml")
        self.route = load_route(route_file)

        self.dog_ready = Watchdog(p("system_ready_timeout", 120.0).value)
        self.dog_takeoff = Watchdog(p("takeoff_timeout", 40.0).value)
        self.dog_leg = Watchdog(p("leg_timeout", 120.0).value)
        self.dog_mission = Watchdog(p("mission_timeout", 600.0).value)
        self.dog_no_path = Watchdog(p("no_path_timeout", 20.0).value)
        self.dog_landing = Watchdog(p("landing_timeout", 90.0).value)

        self.pose = PoseProvider(self, "topic")
        self.flight = FlightInterface(self)
        self.state = MissionState.WAIT_SYSTEM
        self.plan = None
        self.start_xy = None
        self.pending = None
        self.pending_done = None
        self.next_try = 0.0
        self.last_goal_sent = -1e9
        self.settle_started = None
        self.landing_attempts = 0
        self.result = (False, "")
        self.finished_at = None
        self.have_map = False
        self.have_scan = False
        self.armed_seen = False
        self.last_missing_log = -1e9

        map_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(OccupancyGrid, "/map", self._on_map, map_qos)
        self.create_subscription(LaserScan, "/scan", self._on_scan, 10)
        self.create_subscription(topics.String, topics.FOLLOWER_EVENT, self._on_follower, 10)
        self.create_subscription(topics.String, topics.PLANNER_EVENT, self._on_planner, 10)
        self.create_subscription(topics.String, topics.SAFETY_EVENT, self._on_safety, 10)
        self.goal_pub = self.create_publisher(topics.String, topics.GOAL, 10)
        self.status_pub = self.create_publisher(topics.String, topics.STATUS, 10)

        self._handlers = {
            MissionState.WAIT_SYSTEM: self._wait_system,
            MissionState.PREARM: self._prearm,
            MissionState.SET_GUIDED: self._set_guided,
            MissionState.ARM: self._arm,
            MissionState.TAKEOFF: self._takeoff,
            MissionState.CLIMB: self._climb,
            MissionState.NAVIGATE: self._navigate,
            MissionState.SETTLE: self._settle,
            MissionState.LANDING: self._landing,
            MissionState.LAND_WAIT: self._land_wait,
        }
        self.create_timer(0.2, self._tick)
        self.get_logger().info(
            f"Менеджер місії: маршрут {self.route.route_id}, "
            f"{len(self.route.offsets)} точок")

    # -- час і допоміжні дії --------------------------------------------------------
    def _now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def _set_state(self, state, note=""):
        self.get_logger().info(f"Стан: {self.state.value} -> {state.value} {note}")
        self.state = state
        self._publish_status()

    def _call(self, pending, on_done):
        self.pending, self.pending_done = pending, on_done

    def _publish_status(self):
        status = {"state": self.state.value, "t": self._now(),
                  "index": None if self.plan is None else self.plan.index,
                  "total": len(self.route.offsets),
                  "success": self.result[0], "reason": self.result[1],
                  "start": self.start_xy,
                  "targets": None if self.plan is None else self.plan.targets}
        self.status_pub.publish(topics.to_msg(status))

    def _abort(self, reason):
        """Завершення без посадки (на землі або неможливо керувати)."""
        self.get_logger().error(f"Місію перервано: {reason}")
        self.result = (False, reason)
        self.finished_at = self._now()
        self._set_state(MissionState.ABORTED)

    def _begin_landing(self, success, reason):
        if self.state in FINAL or self.state in (MissionState.LANDING, MissionState.LAND_WAIT):
            return
        if not success:
            self.get_logger().error(f"Безпечне завершення місії: {reason}")
        self.result = (success, reason)
        self.landing_attempts = 0
        self._set_state(MissionState.LANDING, reason)

    # -- вхідні події -----------------------------------------------------------------
    def _on_map(self, _msg):
        self.have_map = True

    def _on_scan(self, _msg):
        self.have_scan = True

    def _on_follower(self, msg):
        data = topics.from_msg(msg)
        if (data.get("event") == "reached" and self.state == MissionState.NAVIGATE
                and data.get("index") == self.plan.index):
            self.dog_leg.stop()
            self.settle_started = self._now()
            self._set_state(MissionState.SETTLE, f"точка {self.plan.index}")

    def _on_planner(self, msg):
        data = topics.from_msg(msg)
        if self.state != MissionState.NAVIGATE:
            return
        if data.get("event") == "planned":
            self.dog_no_path.stop()
        elif data.get("event") == "failed" and not self.dog_no_path.running:
            self.dog_no_path.start(self._now())

    def _on_safety(self, msg):
        data = topics.from_msg(msg)
        if self.state not in FLYING:
            return
        reason = data.get("reason", "safety")
        if reason == "unexpected_disarm":
            self._abort("неочікуване роззброєння дрона")
        else:
            self._begin_landing(False, f"safety: {reason}")

    # -- головний цикл ---------------------------------------------------------------------
    def _tick(self):
        now = self._now()
        if now <= 0.0:
            return  # час симуляції (/clock) ще не отримано
        if not self.dog_ready.running:
            self.dog_ready.start(now)  # відлік від першого відомого часу
        self._publish_status()
        if self.state in FINAL:
            return
        if self.pending is not None:
            if not self.pending.done:
                return
            pending, callback = self.pending, self.pending_done
            self.pending = self.pending_done = None
            response, error = pending.result()
            callback(response, error)
            return
        if self.flight.armed:
            self.armed_seen = True
        if self.state in FLYING:
            if self.flight.armed is False and self.armed_seen:
                self._abort("неочікуване роззброєння дрона")
                return
            if self.dog_mission.expired(now):
                self._begin_landing(False, "перевищено час місії")
                return
        self._handlers[self.state](now)

    # -- стани -----------------------------------------------------------------------------
    def _missing(self):
        missing = []
        if self.flight.status is None:
            missing.append("/ap/v1/status")
        if not self.flight.services_ready():
            missing.append("сервіси /ap/v1/*")
        if not self.have_scan:
            missing.append("/scan")
        if not self.have_map:
            missing.append("/map")
        if self.pose.get() is None:
            missing.append("поза /mission/pose (TF map->base_link)")
        return missing

    def _wait_system(self, now):
        missing = self._missing()
        if not missing:
            pose = self.pose.get()
            self.start_xy = pose.xy
            targets = absolute_targets(self.start_xy, self.route.offsets, self.offset_sign)
            self.plan = MissionPlan(targets)
            self.get_logger().info(
                f"Старт ({pose.x:.2f}, {pose.y:.2f}); цілі: "
                + ", ".join(f"({x:.2f}, {y:.2f})" for x, y in targets))
            self._set_state(MissionState.PREARM)
            return
        if now - self.last_missing_log > 5.0:
            self.last_missing_log = now
            self.get_logger().info(f"Очікування готовності: {', '.join(missing)}")
        if self.dog_ready.expired(now):
            self._abort(f"система не готова: {', '.join(missing)}")

    def _prearm(self, now):
        if now < self.next_try:
            return
        self._call(self.flight.prearm_check(), self._prearm_done)

    def _prearm_done(self, response, error):
        if error is None and response.success:
            self._set_state(MissionState.SET_GUIDED)
            return
        self.get_logger().warn(f"Prearm не пройдено: {error or response.message}")
        self.next_try = self._now() + 2.0
        if self.dog_ready.expired(self._now()):
            self._abort("prearm не пройдено вчасно")

    def _set_guided(self, now):
        self._call(self.flight.switch_mode(topics.GUIDED_MODE), self._guided_done)

    def _guided_done(self, response, error):
        if error or not response.status:
            self._abort(f"не вдалося перейти в GUIDED: {error or 'відмова'}")
            return
        self._set_state(MissionState.ARM)

    def _arm(self, now):
        self._call(self.flight.arm(True), self._arm_done)

    def _arm_done(self, response, error):
        if error or not response.result:
            self._abort(f"arm відхилено: {error or 'відмова'}")
            return
        self._set_state(MissionState.TAKEOFF)

    def _takeoff(self, now):
        self._call(self.flight.takeoff(self.altitude), self._takeoff_done)

    def _takeoff_done(self, response, error):
        if error or not response.status:
            self._abort(f"зліт відхилено: {error or 'відмова'}")
            return
        now = self._now()
        self.dog_takeoff.start(now)
        self.dog_mission.start(now)
        self._set_state(MissionState.CLIMB, f"до {self.altitude} м")

    def _climb(self, now):
        pose = self.pose.get()
        if pose is not None and pose.z >= self.altitude - self.altitude_tolerance:
            self.dog_takeoff.stop()
            self._send_goal(now, force=True)
            self._set_state(MissionState.NAVIGATE, f"точка {self.plan.index}")
        elif self.dog_takeoff.expired(now):
            self._begin_landing(False, "перевищено час зльоту")

    def _send_goal(self, now, force=False):
        if not force and now - self.last_goal_sent < 2.0:
            return
        x, y = self.plan.current
        self.last_goal_sent = now
        self.goal_pub.publish(topics.to_msg(
            {"index": self.plan.index, "x": x, "y": y, "tolerance": self.tolerance}))

    def _navigate(self, now):
        if not self.dog_leg.running:
            self.dog_leg.start(now)
        self._send_goal(now)
        if self.dog_leg.expired(now):
            self._begin_landing(False, f"перевищено час на ділянку {self.plan.index}")
        elif self.dog_no_path.expired(now):
            self._begin_landing(False, "шлях до цілі не знайдено")

    def _settle(self, now):
        if now - self.settle_started < self.settle_time:
            return
        if self.plan.advance():
            self.dog_no_path.stop()
            self._send_goal(now, force=True)
            self._set_state(MissionState.NAVIGATE, f"точка {self.plan.index}")
        else:
            self._begin_landing(True, "усі точки досягнуто")

    def _landing(self, now):
        if now < self.next_try:
            return
        self._call(self.flight.switch_mode(topics.LAND_MODE), self._land_mode_done)

    def _land_mode_done(self, response, error):
        ok = error is None and response.status and response.curr_mode == topics.LAND_MODE
        if ok:
            self.dog_landing.start(self._now())
            self._set_state(MissionState.LAND_WAIT)
            return
        self.landing_attempts += 1
        self.get_logger().error(f"Режим LAND не ввімкнено ({error or 'відмова'})")
        if self.landing_attempts >= 5:
            self._abort("не вдалося ввімкнути режим LAND")
        self.next_try = self._now() + 1.0

    def _land_wait(self, now):
        pose = self.pose.get()
        on_ground = (self.flight.armed is False
                     or (pose is not None and pose.z <= self.land_altitude))
        if on_ground:
            self.finished_at = now
            success, reason = self.result
            self.get_logger().info(f"Посадку завершено ({reason})")
            self._set_state(MissionState.DONE)
        elif self.dog_landing.expired(now):
            self._abort("перевищено час посадки")


def main(args=None):
    rclpy.init(args=args)
    node = MissionManager()
    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.2)
            if node.finished_at is not None and node._now() - node.finished_at > 4.0:
                break                      # дати логеру записати підсумок
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except RuntimeError:
        if rclpy.ok():
            raise
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
