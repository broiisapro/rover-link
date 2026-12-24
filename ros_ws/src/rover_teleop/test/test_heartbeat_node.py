"""Heartbeat node: e-stop latch and republish helpers (FR-1.7, decision K35)."""

from __future__ import annotations

import pytest
from rover_teleop.heartbeat_node import (
    EstopLatch,
    HeartbeatSender,
    estop_message,
    heartbeat_message,
    period_s,
)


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


def test_each_beat_has_a_new_number_and_stamp() -> None:
    sent: list = []
    clock = iter([100, 200])
    sender = HeartbeatSender(sent.append, EstopLatch(), clock=lambda: next(clock))

    sender.beat()
    sender.beat()

    assert [(m.seq, m.t_sent_ns) for m in sent] == [(1, 100), (2, 200)]


def test_a_repeat_is_an_exact_copy_even_if_the_operator_acted_in_between() -> None:
    """The copy keeps its stamp, so it must keep the state of that moment too."""
    sent: list = []
    latch = EstopLatch()
    sender = HeartbeatSender(sent.append, latch, clock=lambda: 100)

    sender.beat()
    latch.update(True)
    sender.repeat()

    assert len(sent) == 2
    assert sent[0] == sent[1]
    assert sent[1].estop_engaged is False


def test_repeat_before_the_first_beat_sends_nothing() -> None:
    sent: list = []
    HeartbeatSender(sent.append, EstopLatch(), clock=lambda: 100).repeat()

    assert sent == []


@pytest.mark.parametrize(("hz", "period"), [(10.0, 0.1), (20, 0.05), (6.25, 0.16)])
def test_period_from_rate(hz: float, period: float) -> None:
    assert period_s(hz) == pytest.approx(period)


@pytest.mark.parametrize("hz", [0, -1.0, 2.0, 5.0, 5.9, 1000.0, float("nan"), True, "20"])
def test_rates_the_failsafe_cannot_live_with_are_refused(hz: object) -> None:
    with pytest.raises(ValueError, match="heartbeat_hz"):
        period_s(hz)
