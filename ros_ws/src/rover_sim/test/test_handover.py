"""Operator commands around an autonomous return, as the simulator treats them."""

from __future__ import annotations

from rover_sim.commands import CommandFilter
from rover_sim.drive_source import HOLD, RETURN, TELEOP, DriveSource
from rover_sim.watchdog import ARMED

MS = 1_000_000
STILL = (0.0, 0.0)


class Rover:
    """The parts of ``sim_node`` that decide about a command."""

    def __init__(self) -> None:
        self.drive = DriveSource()
        self.filter = CommandFilter()

    def mode(self, ms: int, mode: str) -> None:
        if self.drive.on_mode(ms * MS, mode):
            self.filter = CommandFilter(not_before_ns=ms * MS)

    def command(self, ms: int, sent_ms: int) -> bool:
        return self.drive.takes_teleop and self.filter.offer(
            now_ns=ms * MS, seq=sent_ms, t_sent_ns=sent_ms * MS, linear_x=0.5, angular_z=0.0
        )

    def speed(self, ms: int) -> tuple[float, float]:
        return self.drive.velocity(ms * MS, ARMED, self.filter.velocity(ms * MS))


def test_no_teleop_after_autonomy_without_ack() -> None:
    """The link is back and fresh commands arrive; only the resume lets them in."""
    rover = Rover()
    rover.command(0, 0)
    assert rover.speed(10) == (0.5, 0.0)

    for mode in (RETURN, HOLD):
        rover.mode(1000, mode)
        for ms in range(1000, 3000, 50):
            assert rover.command(ms, ms) is False
            assert rover.speed(ms) == STILL

    rover.mode(3000, TELEOP)
    assert rover.speed(3000) == STILL
    assert rover.command(3040, 2990) is False, "sent before control was given back"
    assert rover.speed(3040) == STILL
    assert rover.command(3060, 3010) is True
    assert rover.speed(3060) == (0.5, 0.0)
