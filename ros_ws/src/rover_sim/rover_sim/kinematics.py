"""Differential-drive (unicycle) kinematics: pure and exact.

The rover moves with velocity ``v`` (m/s, forward positive) and yaw rate
``w`` (rad/s, counter-clockwise positive) on a plane. :func:`step` integrates
the unicycle model in closed form over ``dt``, so the result does not depend
on the step size and a 50 Hz loop cannot accumulate integration error.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

#: Linear battery model of the simulator. 0.05 %/s drains a full pack in
#: about 33 minutes, so a multi-minute run shows a visible change without
#: the rover ever running out during a measurement.
BATTERY_DRAIN_PCT_PER_S = 0.05

#: Yaw rates below this are treated as zero to keep the straight-line
#: formula exact (it has no 0/0 limit in floating point).
_YAW_EPSILON = 1e-12


#: The longest time one step may cover, as long as an operator command lives.
#: After a longer pause nobody was steering, so the rest of it is not driven.
MAX_STEP_S = 0.5


@dataclass(frozen=True)
class Pose:
    """Planar pose in the base/odometry frame."""

    x: float = 0.0
    y: float = 0.0
    yaw: float = 0.0


def step_s(last_ns: int, now_ns: int) -> float:
    """Seconds to integrate since the last step, on a clock that is never set back."""
    return min((now_ns - last_ns) / 1e9, MAX_STEP_S)


def step(pose: Pose, v: float, w: float, dt: float) -> Pose:
    """Integrate the unicycle model exactly over ``dt`` seconds."""
    if abs(w) < _YAW_EPSILON:
        return Pose(
            x=pose.x + v * dt * math.cos(pose.yaw),
            y=pose.y + v * dt * math.sin(pose.yaw),
            yaw=pose.yaw,
        )
    yaw = pose.yaw + w * dt
    radius = v / w
    return Pose(
        x=pose.x + radius * (math.sin(yaw) - math.sin(pose.yaw)),
        y=pose.y - radius * (math.cos(yaw) - math.cos(pose.yaw)),
        yaw=yaw,
    )


def battery_pct(elapsed_s: float) -> float:
    """Battery percentage after ``elapsed_s``: linear, clamped at zero."""
    return max(0.0, 100.0 - BATTERY_DRAIN_PCT_PER_S * elapsed_s)
