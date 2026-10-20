"""rclpy shutdown guard shared by every node (decision K37).

A stack stop sends SIGINT to the launch process, which forwards it to the
nodes while the main thread is already unwinding. The rclpy signal handler and
the node's own teardown can then both try to shut the context down; the losing
call raises ``RCLError: failed to shutdown: rcl_shutdown already called`` and
the node exits 1 even though the shutdown itself succeeded (ros2/rclpy#1352).

``try_shutdown`` makes teardown idempotent: a shutdown that already happened
is success, and no exception from the shutdown call escapes a ``finally``
block.
"""

from __future__ import annotations

import rclpy


def try_shutdown() -> None:
    """Shut the default rclpy context down if it is still up."""
    try:
        rclpy.try_shutdown()
    except RuntimeError:
        pass
