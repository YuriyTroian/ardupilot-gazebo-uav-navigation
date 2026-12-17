"""Вузол pose_publisher: єдиний споживач TF, публікує позу дрона в системі map."""
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from rclpy.time import Time
from tf2_ros import Buffer, TransformException, TransformListener

from uav_nav.ros.runner import run_node
from uav_nav.ros.pose_provider import POSE_TOPIC


class PosePublisher(Node):
    """map -> base_link (SLAM) перетворюється на PoseStamped; висота береться з odom."""

    def __init__(self):
        super().__init__("pose_publisher")
        p = self.declare_parameter
        self.map_frame = p("map_frame", "map").value
        self.odom_frame = p("odom_frame", "odom").value
        self.base_frame = p("base_frame", "base_link").value
        rate = p("rate", 20.0).value
        self.max_tf_age = p("max_tf_age", 1.0).value
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        self.pub = self.create_publisher(PoseStamped, POSE_TOPIC, 10)
        self.warned = False
        self.create_timer(1.0 / rate, self._publish)

    def _publish(self):
        try:
            tf = self.buffer.lookup_transform(self.map_frame, self.base_frame, Time())
            odom = self.buffer.lookup_transform(self.odom_frame, self.base_frame, Time())
        except TransformException as error:
            if not self.warned:
                self.warned = True
                self.get_logger().warn(f"Немає TF {self.map_frame}->{self.base_frame}: {error}")
            return
        self.warned = False
        age = (self.get_clock().now() - Time.from_msg(tf.header.stamp)).nanoseconds * 1e-9
        if age > self.max_tf_age:
            return                      # застарілу позу не публікуємо
        msg = PoseStamped()
        msg.header.frame_id = self.map_frame
        msg.header.stamp = tf.header.stamp
        t, q = tf.transform.translation, tf.transform.rotation
        msg.pose.position.x, msg.pose.position.y = t.x, t.y
        msg.pose.position.z = odom.transform.translation.z
        msg.pose.orientation = q
        self.pub.publish(msg)


def main():
    run_node(PosePublisher)


if __name__ == "__main__":
    main()
