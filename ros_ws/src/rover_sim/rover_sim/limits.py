"""Velocities the rover accepts, from the operator and from Nav2 alike.

The fastest scripted drive uses 2 m/s and 0.8 rad/s, Nav2 1 m/s and 1 rad/s.
Anything beyond the limits is a mistake of the sender, so it is refused and not
cut down to the limit: driving on at full speed would be the wrong answer to it.
"""

from __future__ import annotations

MAX_LINEAR = 3.0
MAX_ANGULAR = 3.0


def is_possible(linear_x: float, angular_z: float) -> bool:
    """False for NaN and infinity too: they fail every comparison or exceed it."""
    return abs(linear_x) <= MAX_LINEAR and abs(angular_z) <= MAX_ANGULAR
