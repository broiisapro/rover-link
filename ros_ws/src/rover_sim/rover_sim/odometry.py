"""The rover's position as Nav2 expects it: ``/odom`` and ``odom -> base_link``.

Both carry the simulator's own pose, so there is only one position. They are
sent only while something subscribes; without Nav2 a run costs what it did
before these existed.
"""

from __future__ import annotations

import math

from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from tf2_ros import TransformBroadcaster

from rover_sim.kinematics import Pose

ODOM_TOPIC = "/odom"
ODOM_FRAME = "odom"
BASE_FRAME = "base_link"


def odometry_message(pose: Pose, v: float, w: float) -> Odometry:
    """The pose in the odometry frame and the velocity in the rover's own."""
    message = Odometry()
    message.header.frame_id = ODOM_FRAME
    message.child_frame_id = BASE_FRAME
    message.pose.pose.position.x = pose.x
    message.pose.pose.position.y = pose.y
    message.pose.pose.orientation.z = math.sin(pose.yaw / 2.0)
    message.pose.pose.orientation.w = math.cos(pose.yaw / 2.0)
    message.twist.twist.linear.x = v
    message.twist.twist.angular.z = w
    return message


def transform_message(odometry: Odometry) -> TransformStamped:
    """The same pose and time as a transform."""
    message = TransformStamped()
    message.header = odometry.header
    message.child_frame_id = odometry.child_frame_id
    message.transform.translation.x = odometry.pose.pose.position.x
    message.transform.translation.y = odometry.pose.pose.position.y
    message.transform.rotation = odometry.pose.pose.orientation
    return message


class OdometryPublisher:
    """Publish the pose on request, while anyone listens."""

    def __init__(self, node: Node) -> None:
        self._node = node
        self._publisher = node.create_publisher(Odometry, ODOM_TOPIC, 10)
        self._broadcaster = TransformBroadcaster(node)
        self._wanted = False
        # A timer on the wall clock stands still for as long as that was set back.
        steady = Clock(clock_type=ClockType.STEADY_TIME)
        node.create_timer(1.0, self._look_for_listeners, clock=steady)

    def _look_for_listeners(self) -> None:
        self._wanted = any(self._node.count_subscribers(topic) > 0 for topic in (ODOM_TOPIC, "/tf"))

    def publish(self, pose: Pose, v: float, w: float) -> None:
        if not self._wanted:
            return
        message = odometry_message(pose, v, w)
        message.header.stamp = self._node.get_clock().now().to_msg()
        self._publisher.publish(message)
        self._broadcaster.sendTransform(transform_message(message))
