"""Вузол планувальника: будує шлях до поточної цілі за картою SLAM."""
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import OccupancyGrid, Path
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

from uav_nav.core.path_tools import remaining_path
from uav_nav.core.planning_service import PathPlanningService, PlannerSettings
from uav_nav.ros import topics
from uav_nav.ros.runner import run_node
from uav_nav.ros.map_conversion import occupancy_to_grid_map
from uav_nav.ros.pose_provider import PoseProvider


class PlannerNode(Node):
    def __init__(self):
        super().__init__("planner_node")
        self.settings = self._read_settings()
        self.service = PathPlanningService(self.settings)
        self.replan_wait_timeout = self.declare_parameter(
            "replan_wait_timeout", 12.0).value
        self.pose = PoseProvider(self, "topic")

        self.grid_map = None
        self.map_time = None
        self.goal = None
        self.goal_planned = False      # чи вже будувався шлях до поточної цілі
        self.waypoints = None          # поточний чинний шлях (список (x, y))
        self.replan_requested_at = None
        self.last_failure_at = None

        map_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(
            OccupancyGrid, self.declare_parameter("map_topic", "/map").value,
            self._on_map, map_qos)
        self.create_subscription(topics.String, topics.GOAL, self._on_goal, 10)
        self.create_subscription(
            topics.String, topics.REPLAN_REQUEST, self._on_replan_request, 10)
        self.path_pub = self.create_publisher(Path, topics.PATH, 10)
        self.event_pub = self.create_publisher(topics.String, topics.PLANNER_EVENT, 10)
        self.create_timer(0.5, self._tick)
        self.get_logger().info(
            f"Планувальник: {type(self.service.planner).__name__}, "
            f"відступ {self.settings.safety_margin} м, "
            f"згладжування {self.settings.smoothing_mode}")

    def _read_settings(self):
        defaults = PlannerSettings()
        values = {}
        for name, default in vars(defaults).items():
            values[name] = self.declare_parameter(name, default).value
        return PlannerSettings(**values)

    # -- вхідні повідомлення --------------------------------------------------
    def _on_map(self, msg):
        try:
            self.grid_map = occupancy_to_grid_map(msg)
        except ValueError as error:
            self.get_logger().error(f"Некоректна карта: {error}")
            return
        self.map_time = self.get_clock().now()
        if self.waypoints is not None and self._current_path_blocked():
            self.get_logger().warn("Шлях заблоковано на оновленій карті - перебудова")
            self._cancel_path()
            self._plan("replan", "map_changed")

    def _on_goal(self, msg):
        data = topics.from_msg(msg)
        if not {"index", "x", "y"} <= data.keys():
            return
        if self.goal is not None and data["index"] == self.goal["index"]:
            return                      # повторне надсилання тієї самої цілі
        self.goal = data
        self.goal_planned = False
        self.waypoints = None
        self.replan_requested_at = None
        self._plan("plan", "new_goal")

    def _on_replan_request(self, msg):
        if self.goal is None:
            return
        self.get_logger().warn(
            f"Запит перебудови: {topics.from_msg(msg).get('reason', '?')}")
        self._cancel_path()
        self.replan_requested_at = self.get_clock().now()

    # -- допоміжні ---------------------------------------------------------------
    def _current_path_blocked(self):
        pose = self.pose.get()
        if pose is None:
            return False
        ahead = remaining_path(self.waypoints, pose.xy)
        return self.service.is_path_blocked(
            self.grid_map, ahead, grace_m=self.settings.safety_margin)

    def _cancel_path(self):
        """Порожній Path = скасувати застарілий шлях (виконавець зупиняється)."""
        self.waypoints = None
        msg = Path()
        msg.header.frame_id = "map"
        msg.header.stamp = self.get_clock().now().to_msg()
        self.path_pub.publish(msg)

    def _emit(self, **fields):
        self.event_pub.publish(topics.to_msg(fields))

    def _plan(self, kind, reason):
        if self.goal is None or self.grid_map is None:
            return False
        pose = self.pose.get()
        if pose is None:
            self.get_logger().warn("Планування відкладено: немає пози")
            return False
        goal_xy = (self.goal["x"], self.goal["y"])
        planned = self.service.plan(self.grid_map, pose.xy, goal_xy)
        if planned is None:
            self.last_failure_at = self.get_clock().now()
            self.get_logger().warn(f"Шлях до цілі {self.goal['index']} не знайдено")
            self._emit(event="failed", goal_index=self.goal["index"], reason=reason)
            return False
        self.waypoints = planned.waypoints
        self.goal_planned = True
        self.replan_requested_at = None
        self.path_pub.publish(self._to_path_msg(planned.waypoints))
        self._emit(
            event="planned", kind=kind, reason=reason,
            goal_index=self.goal["index"], length_m=planned.length_m,
            time_ms=planned.time_ms, expanded=planned.expanded,
            hv_moves=planned.hv_moves, diag_moves=planned.diag_moves,
            turns=planned.turns, waypoints=len(planned.waypoints),
            path=[[round(x, 3), round(y, 3)] for x, y in planned.waypoints])
        self.get_logger().info(
            f"Шлях ({kind}) до цілі {self.goal['index']}: {planned.length_m:.2f} м, "
            f"{planned.time_ms:.0f} мс, розгорнуто {planned.expanded}, "
            f"точок {len(planned.waypoints)}")
        return True

    def _to_path_msg(self, waypoints):
        msg = Path()
        msg.header.frame_id = "map"
        msg.header.stamp = self.get_clock().now().to_msg()
        for x, y in waypoints:
            pose = PoseStamped()
            pose.header = msg.header
            pose.pose.position.x, pose.pose.position.y = float(x), float(y)
            pose.pose.orientation.w = 1.0
            msg.poses.append(pose)
        return msg

    def _tick(self):
        if self.goal is None or self.grid_map is None:
            return
        now = self.get_clock().now()
        if self.replan_requested_at is not None:
            waited = (now - self.replan_requested_at).nanoseconds * 1e-9
            map_fresh = self.map_time is not None and self.map_time > self.replan_requested_at
            if map_fresh or waited > self.replan_wait_timeout:
                self._plan("replan", "blocked_by_lidar")
        elif self.waypoints is None:
            retry = (self.last_failure_at is None
                     or (now - self.last_failure_at).nanoseconds * 1e-9 > 1.0)
            if retry:
                self._plan("replan" if self.goal_planned else "plan", "retry")


def main():
    run_node(PlannerNode)


if __name__ == "__main__":
    main()
