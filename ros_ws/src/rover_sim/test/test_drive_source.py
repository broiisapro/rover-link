"""Who drives the rover: the operator, Nav2 or nobody, in every mode."""

from __future__ import annotations

import math

import pytest
from rover_sim.drive_source import (
    HOLD,
    MODE_TIMEOUT_NS,
    NAV_TIMEOUT_NS,
    RETURN,
    TELEOP,
    DriveSource,
)
from rover_sim.watchdog import ARMED, LINK_LOSS, OPERATOR

MS = 1_000_000
OPERATOR_CMD = (0.5, 0.1)
NAV_CMD = (1.0, -0.2)
STILL = (0.0, 0.0)
DEGRADED = "LINK_DEGRADED"


def _source(mode: str | None) -> DriveSource:
    """A rover in a mode, with a fresh command from both the operator and Nav2."""
    source = DriveSource()
    if mode is not None:
        source.on_mode(0, mode)
    source.on_nav(0, *NAV_CMD)
    return source


@pytest.mark.parametrize(
    ("mode", "estop_state", "expected"),
    [
        (None, ARMED, OPERATOR_CMD),
        (None, LINK_LOSS, STILL),
        (None, OPERATOR, STILL),
        (TELEOP, ARMED, OPERATOR_CMD),
        (TELEOP, LINK_LOSS, STILL),
        (TELEOP, OPERATOR, STILL),
        (DEGRADED, ARMED, STILL),
        (DEGRADED, LINK_LOSS, STILL),
        (DEGRADED, OPERATOR, STILL),
        (HOLD, ARMED, STILL),
        (HOLD, LINK_LOSS, STILL),
        (HOLD, OPERATOR, STILL),
        (RETURN, ARMED, NAV_CMD),
        (RETURN, LINK_LOSS, NAV_CMD),
        (RETURN, OPERATOR, STILL),
        ("SOMETHING_NEW", ARMED, STILL),
        ("", ARMED, STILL),
    ],
)
def test_who_drives_in_every_mode(
    mode: str | None, estop_state: int, expected: tuple[float, float]
) -> None:
    assert _source(mode).velocity(10 * MS, estop_state, OPERATOR_CMD) == expected


@pytest.mark.parametrize("mode", [DEGRADED, HOLD, RETURN, "SOMETHING_NEW"])
def test_operator_commands_are_only_taken_in_teleop(mode: str) -> None:
    source = DriveSource()
    assert source.takes_teleop is True

    source.on_mode(0, mode)
    assert source.takes_teleop is False

    source.on_mode(1, TELEOP)
    assert source.takes_teleop is True


def test_nav_command_expires() -> None:
    source = _source(RETURN)

    assert source.velocity(NAV_TIMEOUT_NS, LINK_LOSS, OPERATOR_CMD) == NAV_CMD
    assert source.velocity(NAV_TIMEOUT_NS + 1, LINK_LOSS, OPERATOR_CMD) == STILL


def test_nav_command_from_before_the_return_is_not_used() -> None:
    source = DriveSource()
    source.on_mode(0, DEGRADED)
    source.on_nav(10 * MS, *NAV_CMD)
    source.on_mode(20 * MS, RETURN)
    assert source.velocity(30 * MS, LINK_LOSS, OPERATOR_CMD) == STILL

    source.on_nav(40 * MS, *NAV_CMD)
    assert source.velocity(50 * MS, LINK_LOSS, OPERATOR_CMD) == NAV_CMD


def test_repeating_the_mode_keeps_the_nav_command() -> None:
    source = _source(RETURN)
    source.on_mode(100 * MS, RETURN)

    assert source.velocity(150 * MS, LINK_LOSS, OPERATOR_CMD) == NAV_CMD


@pytest.mark.parametrize("bad", [(math.nan, 0.0), (0.0, math.inf)])
def test_unusable_nav_command_stops_the_rover(bad: tuple[float, float]) -> None:
    source = _source(RETURN)
    source.on_nav(10 * MS, *bad)

    assert source.velocity(20 * MS, LINK_LOSS, OPERATOR_CMD) == STILL


def test_silent_mode_manager_stops_a_return_and_does_not_hand_over() -> None:
    source = _source(RETURN)
    late = MODE_TIMEOUT_NS + 1
    source.on_nav(late, *NAV_CMD)

    assert source.velocity(late, ARMED, OPERATOR_CMD) == STILL
    assert source.takes_teleop is False

    source.on_mode(late, RETURN)
    assert source.velocity(late, ARMED, OPERATOR_CMD) == NAV_CMD


def test_teleop_does_not_depend_on_a_mode_manager() -> None:
    source = DriveSource()
    source.on_mode(0, TELEOP)

    assert source.velocity(100 * MODE_TIMEOUT_NS, ARMED, OPERATOR_CMD) == OPERATOR_CMD


def test_only_entering_teleop_is_reported() -> None:
    """The simulator then forgets the operator's last command from before."""
    source = DriveSource()
    assert source.on_mode(0, TELEOP) is False
    assert source.on_mode(1, DEGRADED) is False
    assert source.on_mode(2, TELEOP) is True
    assert source.on_mode(3, TELEOP) is False
