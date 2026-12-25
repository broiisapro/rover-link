"""The rover stands still after a restart, on nonsense and on a short stop.

Each of these once let it move although nobody had said so.
"""

from __future__ import annotations

import math

import pytest
from rover_sim.commands import MAX_AHEAD_NS, CommandFilter
from rover_sim.drive_source import HOLD, RETURN, DriveSource
from rover_sim.estop_gate import EstopGate
from rover_sim.kinematics import MAX_STEP_S, step_s
from rover_sim.limits import MAX_ANGULAR, MAX_LINEAR
from rover_sim.watchdog import (
    ARMED,
    FAILSAFE_ENGAGED,
    FAILSAFE_REARMED,
    LINK_LOSS,
    OPERATOR,
    Watchdog,
)

MS = 1_000_000
S = 1_000_000_000
STILL = (0.0, 0.0)
NAV_CMD = (1.0, -0.2)


# --- the base's heartbeat node was restarted -------------------------------


def test_a_restarted_base_does_not_lift_the_operators_stop() -> None:
    """Its first state is "not engaged" only because nobody told it otherwise."""
    gate = EstopGate()
    assert gate.accept(True, 1 * S)

    for second in range(5, 10):
        assert gate.accept(False, second * S, initial=True) is False

    assert gate.accept(True, 10 * S) is False  # still the same stop
    assert gate.accept(False, 11 * S) is True


def test_a_restarted_base_does_not_lift_a_stop_from_a_heartbeat_either() -> None:
    gate = EstopGate()
    assert gate.heartbeat(True, 1 * S, now_ns=1 * S)

    assert gate.accept(False, 5 * S, initial=True) is False
    assert gate.accept(False, 6 * S) is True


def test_the_first_state_counts_when_nothing_is_stopped() -> None:
    assert EstopGate().accept(False, 1 * S, initial=True) is True


# --- the rover's own node was restarted ------------------------------------


def test_a_starting_rover_stands_until_the_link_was_healthy_for_a_second() -> None:
    watchdog = Watchdog.starting(now_ns=0)
    assert watchdog.state == LINK_LOSS
    assert watchdog.drain_events() == [(FAILSAFE_ENGAGED, 0)]

    for ms in range(100, 1100, 100):
        watchdog.on_heartbeat(ms * MS)
        watchdog.update(ms * MS)
        assert watchdog.state == LINK_LOSS, ms

    watchdog.on_heartbeat(1100 * MS)
    assert watchdog.state == ARMED
    assert watchdog.drain_events() == [(FAILSAFE_REARMED, 1100 * MS)]


# --- commands that make no sense -------------------------------------------


@pytest.mark.parametrize(
    "bad",
    [
        (math.nan, 0.0),
        (0.0, math.nan),
        (math.inf, 0.0),
        (0.0, -math.inf),
        (1e30, 0.0),
        (-(MAX_LINEAR + 0.01), 0.0),
        (0.0, MAX_ANGULAR + 0.01),
    ],
)
def test_an_impossible_velocity_stops_the_rover_whoever_sent_it(bad: tuple[float, float]) -> None:
    commands = CommandFilter()
    assert commands.offer(now_ns=0, seq=1, t_sent_ns=0, linear_x=0.5, angular_z=0.1)
    assert not commands.offer(now_ns=MS, seq=2, t_sent_ns=MS, linear_x=bad[0], angular_z=bad[1])
    assert commands.velocity(2 * MS) == STILL

    source = DriveSource()
    source.on_mode(0, RETURN)
    source.on_nav(0, *NAV_CMD)
    source.on_nav(MS, *bad)
    assert source.velocity(2 * MS, LINK_LOSS, STILL) == STILL


def test_the_limits_themselves_are_allowed() -> None:
    commands = CommandFilter()
    assert commands.offer(now_ns=0, seq=1, t_sent_ns=0, linear_x=-MAX_LINEAR, angular_z=MAX_ANGULAR)
    assert commands.velocity(MS) == (-MAX_LINEAR, MAX_ANGULAR)


def test_a_command_from_the_future_is_refused() -> None:
    """With the base's clock 20 s ahead, one that is 15 s old would look fresh."""
    commands = CommandFilter()
    now_ns = 100 * S

    assert not commands.offer(
        now_ns=now_ns, seq=1, t_sent_ns=now_ns + 5 * S, linear_x=0.5, angular_z=0.0
    )
    assert not commands.offer(
        now_ns=now_ns, seq=2, t_sent_ns=now_ns + MAX_AHEAD_NS + 1, linear_x=0.5, angular_z=0.0
    )
    assert commands.velocity(now_ns) == STILL
    assert commands.offer(
        now_ns=now_ns, seq=3, t_sent_ns=now_ns + MAX_AHEAD_NS, linear_x=0.5, angular_z=0.0
    )


# --- a tick that came late --------------------------------------------------


def test_a_long_pause_is_not_driven_in_one_step() -> None:
    assert step_s(0, 20 * MS) == pytest.approx(0.02)
    assert step_s(0, 400 * MS) == pytest.approx(0.4)
    assert step_s(0, 60 * S) == MAX_STEP_S
    assert MAX_STEP_S <= 0.5


# --- a stop during a return -------------------------------------------------


def test_a_short_stop_ends_a_return_instead_of_pausing_it() -> None:
    """The mode manager sees the stop only in a sample, twice a second at worst."""
    source = DriveSource()
    source.on_mode(0, RETURN)
    source.on_nav(0, *NAV_CMD)
    assert source.velocity(10 * MS, LINK_LOSS, STILL) == NAV_CMD

    assert source.velocity(20 * MS, OPERATOR, STILL) == STILL
    for ms in range(40, 5000, 20):
        source.on_nav(ms * MS, *NAV_CMD)
        source.on_mode(ms * MS, RETURN)
        assert source.velocity(ms * MS, ARMED, STILL) == STILL, ms

    source.on_mode(5 * S, HOLD)
    source.on_mode(6 * S, RETURN)
    source.on_nav(6 * S, *NAV_CMD)
    assert source.velocity(6 * S, LINK_LOSS, STILL) == NAV_CMD


def test_a_stop_lifted_before_the_next_step_ends_a_return_too() -> None:
    """A stalled connection can deliver both together, so no step sees the stop."""
    source = DriveSource()
    source.on_mode(0, RETURN)
    source.on_nav(0, *NAV_CMD)
    source.on_stop()

    assert source.velocity(10 * MS, ARMED, STILL) == STILL


def test_a_stop_lifted_before_the_return_does_not_block_it() -> None:
    source = DriveSource()
    source.on_stop()
    source.on_mode(1 * S, RETURN)
    source.on_nav(1 * S, *NAV_CMD)

    assert source.velocity(1 * S, LINK_LOSS, STILL) == NAV_CMD


def test_a_stop_before_the_return_does_not_block_it() -> None:
    source = DriveSource()
    source.velocity(0, OPERATOR, STILL)
    source.on_mode(1 * S, RETURN)
    source.on_nav(1 * S, *NAV_CMD)

    assert source.velocity(1 * S, LINK_LOSS, STILL) == NAV_CMD
