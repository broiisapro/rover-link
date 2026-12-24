"""Each heartbeat counts once, however many copies of it arrive."""

from __future__ import annotations

import pytest
from rover_sim.heartbeats import REMEMBERED, HeartbeatFilter
from rover_sim.watchdog import ARMED, LINK_LOSS, Watchdog

MS = 1_000_000


def test_a_copy_is_not_new() -> None:
    seen = HeartbeatFilter()

    assert seen.is_new(1, 100) is True
    assert seen.is_new(1, 100) is False
    assert seen.is_new(2, 200) is True


def test_a_copy_that_arrives_after_the_next_heartbeat_is_not_new() -> None:
    seen = HeartbeatFilter()
    seen.is_new(1, 100)
    seen.is_new(2, 200)

    assert seen.is_new(1, 100) is False


def test_the_copy_counts_when_the_first_one_was_lost() -> None:
    seen = HeartbeatFilter()
    seen.is_new(1, 100)

    assert seen.is_new(3, 300) is True
    assert seen.is_new(2, 200) is True


def test_a_restarted_base_counts_from_one_again() -> None:
    seen = HeartbeatFilter()
    for seq in range(1, 6):
        seen.is_new(seq, seq * 100)

    assert seen.is_new(1, 9000) is True


def test_memory_is_bounded() -> None:
    seen = HeartbeatFilter()
    for seq in range(10 * REMEMBERED):
        seen.is_new(seq, seq)

    assert len(seen) == REMEMBERED


def test_copies_do_not_keep_the_rover_armed() -> None:
    """Only the first copy resets the silence; 500 ms later the failsafe is due."""
    seen, watchdog = HeartbeatFilter(), Watchdog()
    for arrival_ms in (100, 105, 300, 550):
        if seen.is_new(1, 100 * MS):
            watchdog.on_heartbeat(arrival_ms * MS)

    watchdog.update(600 * MS)
    assert watchdog.state == ARMED
    watchdog.update(600 * MS + 1)
    assert watchdog.state == LINK_LOSS


@pytest.mark.parametrize(("hz", "trips"), [(5.0, True), (6.0, False), (10.0, False)])
def test_two_lost_heartbeats_are_survivable_from_6_hz(hz: float, trips: bool) -> None:
    """Why ``heartbeat_hz`` starts at 6: one arrives, two are lost, one arrives."""
    watchdog = Watchdog(start_ns=0)
    watchdog.on_heartbeat(0)
    watchdog.update(int(3e9 / hz) - 1)

    assert (watchdog.state == LINK_LOSS) is trips
