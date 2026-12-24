"""An operator command drives the rover for a limited time only."""

from __future__ import annotations

import pytest
from rover_sim.commands import CommandFilter
from rover_sim.drive_source import TELEOP, DriveSource
from rover_sim.watchdog import ARMED, Watchdog

MS = 1_000_000
STILL = (0.0, 0.0)


def _offer(filt: CommandFilter, now_ms: int, sent_ms: int, v: float = 0.5, w: float = 0.1) -> bool:
    return filt.offer(
        now_ns=now_ms * MS, seq=sent_ms, t_sent_ns=sent_ms * MS, linear_x=v, angular_z=w
    )


def test_command_expires_500_ms_after_it_was_sent() -> None:
    filt = CommandFilter()
    assert _offer(filt, now_ms=1200, sent_ms=1000)

    assert filt.velocity(1500 * MS) == (0.5, 0.1)
    assert filt.velocity(1500 * MS + 1) == STILL


def test_the_next_command_drives_again_at_once() -> None:
    filt = CommandFilter()
    _offer(filt, now_ms=0, sent_ms=0)
    assert filt.velocity(900 * MS) == STILL

    _offer(filt, now_ms=910, sent_ms=900, v=0.7, w=0.0)
    assert filt.velocity(910 * MS) == (0.7, 0.0)


def test_a_discarded_command_does_not_extend_the_last_one() -> None:
    filt = CommandFilter()
    _offer(filt, now_ms=0, sent_ms=0)

    assert _offer(filt, now_ms=490, sent_ms=100) is False
    assert filt.velocity(501 * MS) == STILL


def test_a_send_time_in_the_future_does_not_extend_a_command() -> None:
    """Clocks of two machines differ a little; the time of arrival is the limit then."""
    filt = CommandFilter()
    assert _offer(filt, now_ms=1000, sent_ms=1100)

    assert filt.velocity(1500 * MS) == (0.5, 0.1)
    assert filt.velocity(1501 * MS) == STILL


@pytest.mark.parametrize(("timeout_ms", "last_ms"), [(200, 200), (1000, 1000)])
def test_the_limit_can_be_set(timeout_ms: int, last_ms: int) -> None:
    filt = CommandFilter(timeout_ns=timeout_ms * MS)
    _offer(filt, now_ms=0, sent_ms=0)

    assert filt.velocity(last_ms * MS) == (0.5, 0.1)
    assert filt.velocity(last_ms * MS + 1) == STILL


def test_zero_switches_expiry_off() -> None:
    filt = CommandFilter(timeout_ns=0)
    _offer(filt, now_ms=0, sent_ms=0)

    assert filt.velocity(3_600_000 * MS) == (0.5, 0.1)


def test_nothing_drives_before_the_first_command() -> None:
    assert CommandFilter().velocity(0) == STILL


def test_heartbeats_without_commands_do_not_keep_the_rover_moving() -> None:
    """The link looks healthy, but nobody steers: stand still, without a failsafe."""
    filt, drive, watchdog = CommandFilter(), DriveSource(), Watchdog(start_ns=0)
    for ms in range(0, 2000, 100):
        watchdog.on_heartbeat(ms * MS)
        watchdog.update(ms * MS)
    assert watchdog.state == ARMED
    watchdog.drain_events()
    _offer(filt, now_ms=2000, sent_ms=2000)

    speeds = {}
    for ms in range(2000, 4000, 100):
        watchdog.on_heartbeat(ms * MS)
        watchdog.update(ms * MS)
        speeds[ms] = drive.velocity(ms * MS, watchdog.state, filt.velocity(ms * MS))
    assert drive.mode == TELEOP
    assert speeds[2500] == (0.5, 0.1)
    assert {speeds[ms] for ms in range(2600, 4000, 100)} == {STILL}
    assert watchdog.state == ARMED
    assert watchdog.drain_events() == []

    # No re-arm: the next command moves the rover in the same step.
    _offer(filt, now_ms=4000, sent_ms=4000)
    assert drive.velocity(4000 * MS, watchdog.state, filt.velocity(4000 * MS)) == (0.5, 0.1)


def test_a_command_does_not_come_back_when_the_clock_is_set_back() -> None:
    filt = CommandFilter()
    _offer(filt, now_ms=20_000, sent_ms=20_000)
    assert filt.velocity(20_600 * MS) == STILL

    assert filt.velocity(20_100 * MS - 10_000 * MS) == STILL
