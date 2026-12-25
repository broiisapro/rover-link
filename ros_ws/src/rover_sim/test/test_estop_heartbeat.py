"""The operator's stop arriving by heartbeat, by command, late and out of order.

Stamps are the base's send times, in milliseconds here. ``deliver`` does what
the simulator does with each message: gate first, then watchdog.
"""

from __future__ import annotations

from rover_sim.commands import MAX_AHEAD_NS
from rover_sim.estop_gate import EstopGate
from rover_sim.watchdog import ARMED, LINK_LOSS, OPERATOR, OPERATOR_CLEAR, OPERATOR_ESTOP, Watchdog

MS = 1_000_000


class Rover:
    def __init__(self) -> None:
        self.gate = EstopGate()
        self.watchdog = Watchdog()

    def heartbeat(self, sent_ms: int, engaged: bool, received_ms: int | None = None) -> None:
        now_ns = (sent_ms if received_ms is None else received_ms) * MS
        self.watchdog.on_heartbeat(now_ns)
        if self.gate.heartbeat(engaged, sent_ms * MS, now_ns):
            self.watchdog.on_estop(now_ns, engaged=True)

    def command(self, sent_ms: int, engaged: bool, received_ms: int | None = None) -> None:
        now_ns = (sent_ms if received_ms is None else received_ms) * MS
        if self.gate.accept(engaged, sent_ms * MS):
            self.watchdog.on_estop(now_ns, engaged)

    @property
    def state(self) -> int:
        return self.watchdog.state

    def events(self) -> list[str]:
        return [name for name, _ in self.watchdog.drain_events()]


def _driving() -> Rover:
    rover = Rover()
    rover.command(0, engaged=False)
    rover.heartbeat(100, engaged=False)
    assert rover.state == ARMED
    return rover


def test_heartbeat_alone_engages_while_the_command_is_stalled() -> None:
    rover = _driving()

    rover.heartbeat(200, engaged=True)

    assert rover.state == OPERATOR
    assert rover.events() == [OPERATOR_ESTOP]


def test_heartbeat_engages_a_rover_that_never_got_a_command() -> None:
    rover = Rover()

    rover.heartbeat(100, engaged=True)

    assert rover.state == OPERATOR


def test_stop_is_logged_once_however_often_it_arrives() -> None:
    rover = _driving()

    for sent_ms in range(200, 1200, 100):
        rover.heartbeat(sent_ms, engaged=True)
    rover.command(205, engaged=True, received_ms=1200)
    rover.command(1205, engaged=True)

    assert rover.events() == [OPERATOR_ESTOP]


def test_heartbeats_never_clear_a_stop() -> None:
    rover = _driving()
    rover.command(200, engaged=True)

    for sent_ms in range(300, 5000, 100):
        rover.heartbeat(sent_ms, engaged=False)

    assert rover.state == OPERATOR


def test_command_clears_a_stop_that_only_a_heartbeat_delivered() -> None:
    """The engaging command was lost, so the clear repeats the last command seen."""
    rover = _driving()
    rover.heartbeat(200, engaged=True)

    rover.command(3000, engaged=False)

    assert rover.state == ARMED
    assert rover.events() == [OPERATOR_ESTOP, OPERATOR_CLEAR]


def test_late_or_repeated_heartbeat_does_not_engage_again_after_a_clear() -> None:
    rover = _driving()
    rover.heartbeat(200, engaged=True)
    rover.command(3000, engaged=False)
    rover.events()

    rover.heartbeat(200, engaged=True, received_ms=3010)
    rover.heartbeat(2950, engaged=True, received_ms=3020)

    assert rover.state == ARMED
    assert rover.events() == []


def test_new_stop_after_a_clear_engages_by_heartbeat() -> None:
    rover = _driving()
    rover.heartbeat(200, engaged=True)
    rover.command(3000, engaged=False)

    rover.heartbeat(3100, engaged=True)

    assert rover.state == OPERATOR


def test_clear_sent_before_the_stop_does_not_undo_it() -> None:
    """The base repeats "not engaged" every second; a stall delivers those late."""
    rover = _driving()
    rover.heartbeat(5000, engaged=True)

    rover.command(1000, engaged=False, received_ms=9000)
    rover.command(4999, engaged=False, received_ms=9001)
    assert rover.state == OPERATOR

    rover.command(9500, engaged=False)
    assert rover.state == ARMED


def test_late_clear_does_not_let_older_heartbeats_through_either() -> None:
    rover = _driving()
    rover.heartbeat(5000, engaged=True)
    rover.command(4000, engaged=False, received_ms=6000)

    rover.command(7000, engaged=False)
    rover.heartbeat(6900, engaged=True, received_ms=7010)

    assert rover.state == ARMED


def test_stop_by_heartbeat_wins_over_link_loss() -> None:
    rover = _driving()
    rover.watchdog.update(700 * MS)
    assert rover.state == LINK_LOSS

    rover.heartbeat(800, engaged=True)

    assert rover.state == OPERATOR


def test_a_heartbeat_can_stop_the_rover_after_the_clock_was_set_back() -> None:
    """The last clear is stamped an hour ahead then, and would hide every stop until that time."""
    rover = Rover()
    rover.command(3_600_000, False)
    rover.command(3_600_500, False, received_ms=2000)  # was still on the way

    rover.heartbeat(2100, False)
    assert rover.watchdog.state != OPERATOR
    rover.heartbeat(2200, True)
    assert rover.watchdog.state == OPERATOR


def test_a_clock_set_back_does_not_lift_a_stop() -> None:
    """A "not engaged" that was stuck on the way since before the stop still changes nothing."""
    rover = Rover()
    rover.command(3_600_000, True)

    rover.command(3_599_000, False, received_ms=2000)
    assert rover.watchdog.state == OPERATOR


def test_a_base_a_little_ahead_still_has_its_clears_respected() -> None:
    rover = Rover()
    ahead_ms = MAX_AHEAD_NS // MS
    rover.command(1000 + ahead_ms, False, received_ms=1000)

    rover.heartbeat(990 + ahead_ms, True, received_ms=1000)
    assert rover.watchdog.state != OPERATOR
