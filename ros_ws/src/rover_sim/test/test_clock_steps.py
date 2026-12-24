"""The wall clock is set back while the rover drives."""

from __future__ import annotations

import pytest
from rover_sim.drive_source import MODE_TIMEOUT_NS, RETURN, DriveSource
from rover_sim.watchdog import ARMED, LINK_LOSS, Watchdog

MS = 1_000_000
START = 1_000_000 * MS
BACK = 10_000 * MS


@pytest.mark.parametrize("seen", [True, False])
def test_failsafe_still_trips_after_500_ms(seen: bool) -> None:
    """Not after the 10 s that the clock went back."""
    watchdog = Watchdog(start_ns=START)
    if seen:
        watchdog.on_heartbeat(START)
    after = START - BACK
    watchdog.update(after)
    watchdog.update(after + 500 * MS)
    assert watchdog.state == ARMED
    watchdog.update(after + 501 * MS)
    assert watchdog.state == LINK_LOSS


def test_rearming_still_takes_one_second() -> None:
    watchdog = Watchdog(start_ns=START)
    watchdog.update(START + 501 * MS)
    watchdog.on_heartbeat(START + 600 * MS)
    after = START - BACK
    for ms in range(0, 1000, 100):
        watchdog.on_heartbeat(after + ms * MS)
        assert watchdog.state == LINK_LOSS
    watchdog.on_heartbeat(after + 1000 * MS)
    assert watchdog.state == ARMED


def test_an_old_nav_command_does_not_become_fresh() -> None:
    source = DriveSource()
    source.on_mode(START, RETURN)
    source.on_nav(START, 1.0, 0.0)
    source.on_mode(START - BACK, RETURN)

    assert source.velocity(START - BACK, LINK_LOSS, (0.0, 0.0)) == (0.0, 0.0)


def test_a_silent_mode_manager_does_not_become_present() -> None:
    source = DriveSource()
    source.on_mode(START, RETURN)
    now = START - BACK
    source.on_nav(now, 1.0, 0.0)

    assert MODE_TIMEOUT_NS < BACK
    assert source.velocity(now, LINK_LOSS, (0.0, 0.0)) == (0.0, 0.0)
