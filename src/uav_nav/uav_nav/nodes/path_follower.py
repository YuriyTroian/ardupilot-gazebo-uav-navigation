"""Вузол виконавця шляху: команди швидкості, зупинка перед перешкодою, фіксація точок."""
import math
from enum import Enum

from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Path
from rclpy.node import Node
from sensor_msgs.msg import LaserScan

from uav_nav.core.following import (
    PathTracker, sector_min_range, speed_profile, velocity_towards)
from uav_nav.core.route import reach_error
from uav_nav.ros import topics
from uav_nav.ros.runner import run_node
from uav_nav.ros.pose_provider import PoseProvider

HALT_STATES = {"LANDING", "LAND_WAIT", "DONE", "ABORTED"}


class FollowerState(Enum):
    IDLE = "idle"              # цілі ще немає
    WAITING = "waiting"        # шлях скасовано або заблоковано, дрон стоїть
    FOLLOWING = "following"
    REACHED = "reached"        # точка досягнута, нульова команда


class PathFollowerNode(Node):
    def __init__(self):
        super().__init__("path_follower")
        p = self.declare_parameter
        self.max_speed = p("max_speed", 0.7).value
        self.min_speed = p("min_speed", 0.12).value
        self.gain = p("speed_gain", 0.8).value
        self.default_tolerance = p("goal_tolerance", 0.20).value
        self.switch_radius = p("switch_radius", 0.35).value
        self.stop_distance = p("stop_distance", 0.45).value
        self.stop_half_width = p("stop_sector_half_width", 0.45).value
        rate = p("control_rate", 10.0).value
        pose_timeout = p("pose_timeout", 1.0).value
        source = p("pose_source", "topic").value

        self.pose = PoseProvider(self, source, max_age=pose_timeout)
        self.state = FollowerState.IDLE
        self.tracker = None
        self.goal = None
        self.scan = None
        self.mission_state = ""
        self.stopped_for_obstacle = False
        self.pending_path = None

        self.cmd_pub = self.create_publisher(TwistStamped, topics.CMD_VEL, 10)
        self.event_pub = self.create_publisher(topics.String, topics.FOLLOWER_EVENT, 10)
        self.replan_pub = self.create_publisher(topics.String, topics.REPLAN_REQUEST, 10)
        self.create_subscription(Path, topics.PATH, self._on_path, 10)
        self.create_subscription(topics.String, topics.GOAL, self._on_goal, 10)
        self.create_subscription(topics.String, topics.STATUS, self._on_status, 10)
        self.create_subscription(LaserScan, "/scan", self._on_scan, 10)
        self.create_timer(1.0 / rate, self._control)
        self.get_logger().info(
            f"Виконавець шляху: v_max = {self.max_speed} м/с, джерело пози: {source}")

    # -- вхідні повідомлення -----------------------------------------------------
    def _on_goal(self, msg):
        data = topics.from_msg(msg)
        if not {"index", "x", "y"} <= data.keys():
            return
        if self.goal is not None and data["index"] == self.goal["index"]:
            return
        self.goal = data
        self.tracker = None
        self.stopped_for_obstacle = False
        self.state = FollowerState.WAITING
        if self.pending_path is not None:   # шлях міг прийти раніше за ціль
            self._accept_path(self.pending_path)

    def _on_path(self, msg):
        if not msg.poses:
            self.pending_path = None
            self.tracker = None
            self._set_state(FollowerState.WAITING)
            self._send(0.0, 0.0)
            return
        points = [(ps.pose.position.x, ps.pose.position.y) for ps in msg.poses]
        self.pending_path = points
        self._accept_path(points)

    def _accept_path(self, points):
        """Приймає шлях, лише якщо він веде до поточної цілі."""
        if self.goal is None or self.state == FollowerState.REACHED:
            return
        if math.dist(points[-1], (self.goal["x"], self.goal["y"])) > 0.05:
            return
        self.pending_path = None
        self.tracker = PathTracker(points, self.switch_radius)
        self.stopped_for_obstacle = False
        self._set_state(FollowerState.FOLLOWING)

    def _on_status(self, msg):
        self.mission_state = topics.from_msg(msg).get("state", "")

    def _on_scan(self, msg):
        self.scan = msg

    # -- керування ---------------------------------------------------------------------
    def _set_state(self, new_state):
        if new_state != self.state:
            self.get_logger().info(f"Стан виконавця: {self.state.value} -> {new_state.value}")
            self.state = new_state

    def _send(self, vx, vy):
        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "map"
        msg.twist.linear.x, msg.twist.linear.y = float(vx), float(vy)
        self.cmd_pub.publish(msg)

    def _emit(self, **fields):
        self.event_pub.publish(topics.to_msg(fields))

    def _obstacle_ahead(self, pose, vx, vy):
        """Мінімальна відстань LiDAR у секторі напрямку руху (None, якщо немає даних)."""
        if self.scan is None:
            return None
        bearing = math.atan2(vy, vx) - pose.yaw
        s = self.scan
        return sector_min_range(
            s.ranges, s.angle_min, s.angle_increment, bearing,
            self.stop_half_width, max(s.range_min, 0.12), s.range_max)

    def _control(self):
        if self.mission_state in HALT_STATES:
            return                          # після посадки/помилки команд не надсилаємо
        if self.state in (FollowerState.IDLE,):
            return
        pose = self.pose.get()
        if pose is None:
            self._send(0.0, 0.0)            # без пози - зупинка (FR-12)
            return
        if self.state in (FollowerState.WAITING, FollowerState.REACHED):
            self._send(0.0, 0.0)
            return
        self._follow(pose)

    def _follow(self, pose):
        if self.tracker is None or self.tracker.empty:
            self._send(0.0, 0.0)
            return
        tolerance = float(self.goal.get("tolerance", self.default_tolerance))
        final_dist = math.dist(pose.xy, self.tracker.final)
        if final_dist <= tolerance:
            self._reach(pose, tolerance)
            return
        target = self.tracker.update(pose.xy)
        dist = math.dist(pose.xy, target)
        speed = speed_profile(dist, self.max_speed, self.gain, self.min_speed,
                              self.tracker.upcoming_turn())
        vx, vy = velocity_towards(pose.xy, target, speed)
        ahead = self._obstacle_ahead(pose, vx, vy)
        if ahead is not None and ahead < self.stop_distance:
            self._send(0.0, 0.0)
            if not self.stopped_for_obstacle:
                self.stopped_for_obstacle = True
                self.get_logger().warn(f"Перешкода попереду на {ahead:.2f} м - зупинка")
                self.replan_pub.publish(topics.to_msg(
                    {"reason": f"lidar {ahead:.2f} m"}))
                self._emit(event="blocked", distance=ahead)
                self.tracker = None
                self._set_state(FollowerState.WAITING)
            return
        self._send(vx, vy)

    def _reach(self, pose, tolerance):
        self._send(0.0, 0.0)                # нульова команда одразу після досягнення
        error = reach_error(pose.xy, (self.goal["x"], self.goal["y"]))
        self.get_logger().info(
            f"Точку {self.goal['index']} досягнуто, похибка {error:.3f} м")
        self._emit(event="reached", index=self.goal["index"], error=error,
                   x=pose.x, y=pose.y)
        self.tracker = None
        self._set_state(FollowerState.REACHED)


def main():
    run_node(PathFollowerNode)


if __name__ == "__main__":
    main()
