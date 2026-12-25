"""A driving command that was overtaken on the way must not replace the newer one."""

from __future__ import annotations

import math

from rover_sim.commands import MAX_AHEAD_NS, CommandFilter

MS = 1_000_000
STILL = (0.0, 0.0)


def _offer(filt: CommandFilter, now_ms: int, sent_ms: int, seq: int, v: float) -> bool:
    return filt.offer(
        now_ns=now_ms * MS, seq=seq, t_sent_ns=sent_ms * MS, linear_x=v, angular_z=0.0
    )


def test_of_two_swapped_commands_the_newer_one_drives() -> None:
    """The operator braked; the full-speed command from before arrives after that."""
    filt = CommandFilter()
    assert _offer(filt, now_ms=1060, sent_ms=1050, seq=8, v=0.0)

    assert not _offer(filt, now_ms=1070, sent_ms=1000, seq=7, v=1.0)

    assert filt.velocity(1070 * MS) == STILL
    assert (filt.last_seq, filt.accepted, filt.discarded) == (8, 1, 1)


def test_a_late_command_does_not_shorten_the_newer_one() -> None:
    filt = CommandFilter()
    _offer(filt, now_ms=1060, sent_ms=1050, seq=8, v=0.5)
    _offer(filt, now_ms=1070, sent_ms=1000, seq=7, v=0.5)

    assert filt.velocity(1550 * MS) == (0.5, 0.0)


def test_a_restarted_driver_counts_from_zero_and_drives_at_once() -> None:
    filt = CommandFilter()
    assert _offer(filt, now_ms=1010, sent_ms=1000, seq=4000, v=0.5)

    assert _offer(filt, now_ms=1060, sent_ms=1050, seq=0, v=-0.3)
    assert filt.velocity(1060 * MS) == (-0.3, 0.0)

    # The last command of the driver before the restart comes after that.
    assert not _offer(filt, now_ms=1070, sent_ms=1040, seq=4001, v=0.5)
    assert filt.velocity(1070 * MS) == (-0.3, 0.0)


def test_a_late_command_does_not_undo_the_stop_after_an_impossible_one() -> None:
    filt = CommandFilter()
    assert not _offer(filt, now_ms=1060, sent_ms=1050, seq=8, v=math.nan)

    assert not _offer(filt, now_ms=1070, sent_ms=1000, seq=7, v=0.5)
    assert filt.velocity(1070 * MS) == STILL
    assert _offer(filt, now_ms=1110, sent_ms=1100, seq=9, v=0.5)


def test_commands_are_accepted_again_after_the_clock_was_set_back() -> None:
    """Otherwise the rover would ignore its operator for as long as the clock went back."""
    filt = CommandFilter()
    assert _offer(filt, now_ms=20_010, sent_ms=20_000, seq=1, v=0.5)

    assert _offer(filt, now_ms=10_010, sent_ms=10_000, seq=2, v=0.3)
    assert filt.velocity(10_010 * MS) == (0.3, 0.0)
    assert not _offer(filt, now_ms=10_020, sent_ms=9_990, seq=1, v=0.5)


def test_a_sender_a_little_ahead_still_has_its_commands_in_order() -> None:
    """The longest lead that is allowed is not taken for a clock that was set back."""
    filt = CommandFilter()
    ahead_ms = MAX_AHEAD_NS // MS
    assert _offer(filt, now_ms=1000, sent_ms=1000 + ahead_ms, seq=8, v=0.0)

    assert not _offer(filt, now_ms=1000, sent_ms=990 + ahead_ms, seq=7, v=1.0)
    assert filt.velocity(1000 * MS) == STILL
