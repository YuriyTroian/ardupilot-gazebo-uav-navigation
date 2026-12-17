"""Поточна поза дрона для вузлів: з теми /mission/pose (SLAM) або з одометрії."""
import math
from dataclasses import dataclass
from typing import Optional

from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry

POSE_TOPIC = "/mission/pose"


@dataclass(frozen=True)
class Pose2D:
    x: float
    y: float
    yaw: float
    z: float = 0.0

    @property
    def xy(self):
        return self.x, self.y


def yaw_from_quaternion(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                      1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class PoseProvider:
    """Повертає останню відому позу або None, якщо даних немає чи вони застарілі.

    source = "topic" - поза в системі map з /mission/pose (публікує pose_publisher);
    source = "odom"  - поза з /odometry (система odom).
    """

    def __init__(self, node, source="topic", max_age=1.0):
        if source not in ("topic", "odom"):
            raise ValueError("pose_source має бути 'topic' або 'odom'")
        self.node = node
        self.source = source
        self.max_age = max_age
        self._pose = None
        self._received = None
        if source == "topic":
            node.create_subscription(PoseStamped, POSE_TOPIC, self._on_pose, 10)
        else:
            node.create_subscription(Odometry, "/odometry", self._on_odom, 10)

    def _on_pose(self, msg):
        p = msg.pose.position
        self._store(Pose2D(p.x, p.y, yaw_from_quaternion(msg.pose.orientation), p.z))

    def _on_odom(self, msg):
        p = msg.pose.pose
        self._store(Pose2D(p.position.x, p.position.y,
                           yaw_from_quaternion(p.orientation), p.position.z))

    def _store(self, pose):
        self._pose = pose
        self._received = self.node.get_clock().now()

    @property
    def age(self) -> Optional[float]:
        """Секунди (за годинником вузла) від останнього повідомлення; None, якщо не було."""
        if self._received is None:
            return None
        return (self.node.get_clock().now() - self._received).nanoseconds * 1e-9

    def last(self) -> Optional[Pose2D]:
        """Остання поза незалежно від віку."""
        return self._pose

    def get(self) -> Optional[Pose2D]:
        age = self.age
        return self._pose if age is not None and age <= self.max_age else None
