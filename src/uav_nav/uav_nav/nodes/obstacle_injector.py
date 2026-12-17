"""Вузол, що створює перешкоду в Gazebo: на старті (статична) або під час польоту."""
import math
import subprocess

from rclpy.node import Node

from uav_nav.core.sdf_models import box_obstacle_sdf, gz_create_command
from uav_nav.ros import topics
from uav_nav.ros.runner import run_node
from uav_nav.ros.pose_provider import PoseProvider


class ObstacleInjector(Node):
    def __init__(self):
        super().__init__("obstacle_injector")
        p = self.declare_parameter
        self.enabled = p("enabled", False).value
        self.world = p("world_name", "arena").value
        self.name = p("model_name", "added_obstacle").value
        self.x, self.y = p("x", -4.0).value, p("y", -1.0).value
        self.size_x, self.size_y = p("size_x", 0.6).value, p("size_y", 0.6).value
        self.height = p("height", 3.0).value
        self.trigger_distance = p("distance_from_start", -1.0).value

        self.pose = PoseProvider(self, "topic")
        self.origin = None
        self.mission_state = ""
        self.spawned = False
        self.create_subscription(topics.String, topics.STATUS, self._on_status, 10)
        self.create_timer(0.5, self._tick)
        mode = ("на старті" if self.trigger_distance < 0
                else f"після прольоту {self.trigger_distance} м")
        self.get_logger().info(
            f"Інжектор перешкод: {'увімкнено' if self.enabled else 'вимкнено'}, "
            f"({self.x}, {self.y}), {mode}")

    def _on_status(self, msg):
        self.mission_state = topics.from_msg(msg).get("state", "")

    def _tick(self):
        if not self.enabled or self.spawned:
            return
        pose = self.pose.get()
        if pose is None:
            return
        if self.origin is None:
            self.origin = pose.xy
        if self.trigger_distance < 0:
            self._spawn()               # статична перешкода: ще до зльоту
        elif (self.mission_state == "NAVIGATE"
              and math.dist(pose.xy, self.origin) >= self.trigger_distance):
            self._spawn()

    def _spawn(self):
        sdf = box_obstacle_sdf(self.name, self.x, self.y,
                               self.size_x, self.size_y, self.height)
        try:
            result = subprocess.run(
                gz_create_command(self.world, sdf), capture_output=True,
                text=True, timeout=10)
        except (OSError, subprocess.TimeoutExpired) as error:
            self.get_logger().error(f"Не вдалося створити перешкоду: {error}")
            return
        if result.returncode == 0 and "true" in result.stdout.lower():
            self.spawned = True
            self.get_logger().warn(
                f"Створено перешкоду '{self.name}' у ({self.x}, {self.y})")
        else:
            self.get_logger().error(
                f"gz service відповів помилкою: {result.stdout} {result.stderr}")


def main():
    run_node(ObstacleInjector)


if __name__ == "__main__":
    main()
