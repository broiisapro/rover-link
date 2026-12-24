"""Heartbeat node: e-stop latch and republish helpers (FR-1.7, decision K35)."""

from __future__ import annotations

from rover_teleop.heartbeat_node import EstopLatch, estop_message, heartbeat_message


def test_initial_state_is_cleared_with_initial_reason() -> None:
    latch = EstopLatch()

    assert latch.snapshot() == (False, "initial_state")


def test_operator_estop_and_clear_reasons() -> None:
    latch = EstopLatch()

    assert latch.update(True) is True
    assert latch.snapshot() == (True, "operator_estop")
    assert latch.update(False) is True
    assert latch.snapshot() == (False, "operator_clear")


def test_repeated_value_is_a_no_op() -> None:
    latch = EstopLatch()
    latch.update(True)
    assert latch.update(True) is False
    assert latch.snapshot() == (True, "operator_estop")

    latch.update(False)
    assert latch.update(False) is False
    assert latch.snapshot() == (False, "operator_clear")


def test_republish_keeps_the_latched_state() -> None:
    latch = EstopLatch()
    latch.update(True)

    first = estop_message(latch, t_sent_ns=1)
    second = estop_message(latch, t_sent_ns=2)

    assert (first.engaged, first.reason) == (True, "operator_estop")
    assert (second.engaged, second.reason) == (True, "operator_estop")
    assert first.t_sent_ns == 1
    assert second.t_sent_ns == 2


def test_every_heartbeat_carries_the_current_state() -> None:
    latch = EstopLatch()
    before = heartbeat_message(latch, 7, 100)
    assert (before.seq, before.t_sent_ns, before.estop_engaged) == (7, 100, False)

    latch.update(True)
    assert heartbeat_message(latch, 8, 200).estop_engaged is True

    latch.update(False)
    assert heartbeat_message(latch, 9, 300).estop_engaged is False
