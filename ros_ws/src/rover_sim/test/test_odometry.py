"""The pose as Nav2 gets it."""

from __future__ import annotations

import math

import pytest
from rover_sim.kinematics import Pose
from rover_sim.odometry import odometry_message, transform_message


@pytest.mark.parametrize("yaw", [0.0, 0.5, math.pi / 2, -3.0, 7.5])
def test_message_carries_position_heading_and_velocity(yaw: float) -> None:
    message = odometry_message(Pose(x=1.5, y=-2.0, yaw=yaw), v=0.4, w=-0.1)

    assert (message.header.frame_id, message.child_frame_id) == ("odom", "base_link")
    assert (message.pose.pose.position.x, message.pose.pose.position.y) == (1.5, -2.0)
    q = message.pose.pose.orientation
    assert q.x == q.y == 0.0
    assert math.hypot(q.z, q.w) == pytest.approx(1.0)
    assert math.cos(2.0 * math.atan2(q.z, q.w) - yaw) == pytest.approx(1.0)
    assert (message.twist.twist.linear.x, message.twist.twist.angular.z) == (0.4, -0.1)


def test_transform_is_the_same_pose_at_the_same_time() -> None:
    odometry = odometry_message(Pose(x=3.0, y=4.0, yaw=1.0), v=0.0, w=0.0)
    odometry.header.stamp.sec = 12

    transform = transform_message(odometry)

    assert transform.header == odometry.header
    assert transform.child_frame_id == "base_link"
    assert (transform.transform.translation.x, transform.transform.translation.y) == (3.0, 4.0)
    assert transform.transform.rotation == odometry.pose.pose.orientation
