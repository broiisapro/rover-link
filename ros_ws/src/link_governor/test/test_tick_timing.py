"""The timer's delays must not decide how fast the bitrate moves.

A timer fires a little late, and never equally late. Two ticks are therefore
often a bit less than a second apart, and the controller allows one change a
second.
"""

from __future__ import annotations

import random

import pytest
from link_governor.capacity import load_capacity_config
from link_governor.governor import GovernorCore
from link_governor.ticks import MAX_SHIFT_S, TickTimes
from rover_link_common.budget import load_budget
from rover_link_msgs.msg import LinkQuality, ReceiverReport

START_S = 1_790_000_000.0  # as large as real time stamps, which are rounded
SEEDS = range(20)


def _report(loss_pct: float = 0.0) -> ReceiverReport:
    message = ReceiverReport()
    message.window_s = 2.0
    message.video_rx_kbps = message.total_rx_kbps = 5000.0
    message.frame_loss_pct = loss_pct
    message.packet_loss_pct = float("nan")
    return message


def _link() -> LinkQuality:
    message = LinkQuality()
    message.rtt_p50_ms = 20.0
    message.rx_kbps = 5000.0
    return message


def _targets(late_s: float, seed: int, losses: list[float]) -> list[int]:
    """The bitrate after each tick, with every tick up to ``late_s`` late."""
    late = random.Random(seed)
    core = GovernorCore(load_budget("tuned"), capacity_cfg=load_capacity_config("tuned"))
    return [
        core.update(_report(loss), _link(), START_S + tick + late.uniform(0.0, late_s)).bitrate_kbps
        for tick, loss in enumerate(losses)
    ]


@pytest.mark.parametrize("late_ms", [0.1, 5.0, 50.0, 200.0])
@pytest.mark.parametrize(
    "losses",
    [[0.0] * 15, [0.0] * 8 + [20.0] + [0.0] * 12, [20.0] * 15],
    ids=["climb", "one-cut-and-its-hold", "cuts-in-a-row"],
)
def test_late_ticks_change_nothing(late_ms: float, losses: list[float]) -> None:
    on_time = _targets(0.0, 0, losses)
    assert len(set(on_time)) > 3  # it really moves
    for seed in SEEDS:
        assert _targets(late_ms / 1000.0, seed, losses) == on_time


def test_two_ticks_close_together_are_still_one_change() -> None:
    core = GovernorCore(load_budget("tuned"), capacity_cfg=load_capacity_config("tuned"))
    first = [core.update(_report(), _link(), START_S + tick).bitrate_kbps for tick in range(4)]
    again = core.update(_report(), _link(), START_S + 3 + 0.9 * MAX_SHIFT_S).bitrate_kbps
    assert first[-2] < first[-1] == again


@pytest.mark.parametrize("shift_s", [0.5, 100.4, -0.5, -100.4])
def test_ticks_follow_a_clock_that_was_set(shift_s: float) -> None:
    ticks = TickTimes()
    assert [ticks.due(START_S + tick + 0.01 * tick) for tick in range(3)] == [
        START_S + tick for tick in range(3)
    ]
    # Kept at the old seconds, the delay of every later tick would be made up.
    moved_s = START_S + 3 + shift_s
    assert ticks.due(moved_s) == moved_s
    assert ticks.due(moved_s + 1.1) == moved_s + 1.0
