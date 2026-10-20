"""Shutdown guard used by every node (decision K37)."""

from __future__ import annotations

import rclpy
from rover_link_common import lifecycle


def test_try_shutdown_is_idempotent() -> None:
    rclpy.init()

    lifecycle.try_shutdown()
    lifecycle.try_shutdown()

    assert not rclpy.ok()


def test_try_shutdown_swallows_a_signal_handler_race(monkeypatch) -> None:
    rclpy.init()
    rclpy.shutdown()

    def raise_from_a_losing_shutdown() -> None:
        raise RuntimeError("failed to shutdown: rcl_shutdown already called")

    monkeypatch.setattr(rclpy, "try_shutdown", raise_from_a_losing_shutdown)

    lifecycle.try_shutdown()
