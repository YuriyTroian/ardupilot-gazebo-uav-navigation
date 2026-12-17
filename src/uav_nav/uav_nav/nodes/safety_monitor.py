"""Вузол safety monitor: контроль LiDAR, одометрії, arm і критичної відстані."""
from rclpy.node import Node
from sensor_msgs.msg import LaserScan

from uav_nav.core.following import min_valid_range
from uav_nav.core.safety import SafetyLimits, evaluate_safety
from uav_nav.ros import topics
from uav_nav.ros.runner import run_node
from uav_nav.ros.flight_interface import FlightInterface
from uav_nav.ros.pose_provider import PoseProvider

ACTIVE_STATES = {"TAKEOFF", "CLIMB", "NAVIGATE", "SETTLE"}


class SafetyMonitorNode(Node):
    def __init__(self):
        super().__init__("safety_monitor")
        p = self.declare_parameter
        self.limits = SafetyLimits(
            critical_distance=p("critical_distance", 0.25).value,
            scan_timeout=p("scan_timeout", 4.0).value,
            odometry_timeout=p("odometry_timeout", 4.0).value,
            pose_timeout=p("pose_timeout", 10.0).value)
        rate = p("check_rate", 5.0).value
        self.self_filter = p("self_filter_range", 0.12).value

        self.odometry = PoseProvider(self, "odom")  # лише для віку одометрії
        self.slam_pose = PoseProvider(self, "topic")
        self.flight = FlightInterface(self)
        self.scan_time = None
        self.min_range = None
        self.mission_state = ""
        self.reported = False

        self.create_subscription(LaserScan, "/scan", self._on_scan, 10)
        self.create_subscription(topics.String, topics.STATUS, self._on_status, 10)
        self.event_pub = self.create_publisher(topics.String, topics.SAFETY_EVENT, 10)
        self.create_timer(1.0 / rate, self._check)
        self.get_logger().info(
            f"Safety monitor: критична відстань {self.limits.critical_distance} м")

    def _on_scan(self, msg):
        self.scan_time = self.get_clock().now()
        self.min_range = min_valid_range(
            msg.ranges, max(msg.range_min, self.self_filter), msg.range_max)

    def _on_status(self, msg):
        self.mission_state = topics.from_msg(msg).get("state", "")

    def _scan_age(self):
        if self.scan_time is None:
            return None
        return (self.get_clock().now() - self.scan_time).nanoseconds * 1e-9

    def _check(self):
        if self.mission_state not in ACTIVE_STATES or self.reported:
            return
        event = evaluate_safety(
            self.limits, self.min_range, self._scan_age(),
            self.odometry.age, self.flight.armed, self.slam_pose.age)
        if event is None:
            return
        self.reported = True
        self.get_logger().error(f"Критична ситуація: {event.reason} - {event.detail}")
        self.event_pub.publish(topics.to_msg(
            {"level": "critical", "reason": event.reason, "detail": event.detail}))


def main():
    run_node(SafetyMonitorNode)


if __name__ == "__main__":
    main()
