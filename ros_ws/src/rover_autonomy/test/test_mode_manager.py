"""Every change of mode, on a fake clock."""

from __future__ import annotations

import pytest
from rover_autonomy.mode_manager import (
    ARMED,
    DEGRADED,
    HOLD,
    LINK_LOSS,
    OPERATOR,
    RETURN,
    TELEOP,
    ModeManager,
)

MS = 1_000_000


class World:
    """A rover driving along x at 1 m/s; what fails is switched on and off."""

    def __init__(self) -> None:
        self.manager = ModeManager()
        self.ms = 0
        self.x = 0.0
        self.speed = 1.0
        self.heartbeats = True
        self.answers = True
        self.stopped = False
        self.rssi = -60.0
        self.loss = 0.0
        self.crumbs: list = []
        self.changes: list[tuple[int, str, str]] = []
        self._heard = 0
        self._rearm_at = 0

    @property
    def ns(self) -> int:
        return self.ms * MS

    @property
    def mode(self) -> str:
        return self.manager.mode

    def _estop_state(self) -> int:
        """What the rover's watchdog says: 500 ms to trip, 1 s to re-arm."""
        if self.heartbeats:
            self._heard = self.ms
        elif self.ms - self._heard > 500:
            self._rearm_at = self.ms + 1000
        if self.stopped:
            return OPERATOR
        return LINK_LOSS if self.ms < self._rearm_at else ARMED

    def run(self, seconds: float) -> None:
        for _ in range(int(seconds * 10)):
            self.ms += 100
            if self.mode == TELEOP:
                self.x += self.speed / 10
            if self.answers:
                self.manager.on_echo(self.ns, self.ns - 40 * MS)
            if self.ms % 500 == 0:
                self.manager.on_quality(self.ns, self.rssi, self.loss)
            crumb = self.manager.on_rover_state(self.ns, self._estop_state(), self.x, 0.0)
            if crumb is not None:
                self.crumbs.append(crumb)
            self.manager.update(self.ns)
            self.collect()

    def collect(self) -> None:
        for change in self.manager.drain():
            self.changes.append((self.ms, change.mode, change.reason))

    def link(self, up: bool) -> None:
        self.heartbeats = self.answers = up

    def resume(self, sent_ms: int | None = None) -> bool:
        sent = self.ms if sent_ms is None else sent_ms
        accepted = self.manager.on_resume(self.ns, sent * MS, "op")
        self.collect()
        return accepted

    def modes(self) -> list[str]:
        return [mode for _, mode, _ in self.changes]


@pytest.fixture
def world() -> World:
    """Ten seconds of good driving."""
    w = World()
    w.run(10)
    assert w.mode == TELEOP
    assert w.modes() == [TELEOP]
    return w


def test_a_blackout_returns_to_the_latest_breadcrumb(world: World) -> None:
    world.link(up=False)
    lost_ms = world.ms
    world.run(10)

    assert world.modes() == [TELEOP, DEGRADED, RETURN]
    degraded_ms, return_ms = world.changes[1][0], world.changes[2][0]
    assert 500 < degraded_ms - lost_ms <= 700
    assert return_ms - degraded_ms == 2000
    latest = world.crumbs[-1]
    assert world.manager.target == (latest.x, latest.y)
    assert abs(world.x - latest.x) <= 2.7


def test_a_link_that_recovers_in_time_needs_no_operator(world: World) -> None:
    world.link(up=False)
    world.run(2.0)
    assert world.mode == DEGRADED
    world.link(up=True)
    world.run(3)

    assert world.modes() == [TELEOP, DEGRADED, TELEOP]


def test_a_blackout_ends_when_the_link_answers_not_when_the_rover_rearms(world: World) -> None:
    """Heartbeats back after 1.5 s; the failsafe holds the rover for 1 s more."""
    world.link(up=False)
    world.run(2.3)
    assert world.mode == DEGRADED
    world.link(up=True)
    world.run(5)

    assert RETURN not in world.modes()
    assert world.mode == TELEOP


def test_without_a_breadcrumb_the_rover_holds() -> None:
    world = World()
    world.rssi = -90.0
    world.run(10)
    assert world.crumbs == []
    world.link(up=False)
    world.run(4)

    assert world.modes() == [TELEOP, DEGRADED, HOLD]
    assert world.manager.target is None


def test_a_base_that_never_came_up_is_no_blackout() -> None:
    """Otherwise every slow start would end in a hold that needs the operator."""
    world = World()
    world.link(up=False)
    world.run(30)
    assert world.modes() == [TELEOP]

    world.link(up=True)
    world.run(3)
    world.link(up=False)
    world.run(4)
    assert world.mode in (HOLD, RETURN)


@pytest.mark.parametrize("arrived", [False, True])
def test_a_returned_link_alone_never_gives_control_back(world: World, arrived: bool) -> None:
    world.link(up=False)
    world.run(5)
    if arrived:
        world.manager.on_return_finished(world.ns, True, "")
    world.link(up=True)
    world.run(60)

    assert world.mode == (HOLD if arrived else RETURN)


@pytest.mark.parametrize("arrived", [False, True])
def test_resume_gives_control_back_once_the_link_is_healthy(world: World, arrived: bool) -> None:
    world.link(up=False)
    world.run(5)
    if arrived:
        world.manager.on_return_finished(world.ns, True, "")
    world.link(up=True)
    world.run(4)

    assert world.resume() is True
    assert world.mode == TELEOP
    assert world.manager.target is None


def test_a_resume_sent_too_early_is_refused_and_not_kept(world: World) -> None:
    world.link(up=False)
    world.run(5)
    assert world.resume() is False

    world.link(up=True)
    world.run(2.9)  # 1 s until the failsafe re-arms, then not yet 2 s
    assert world.resume() is False
    world.run(30)
    assert world.mode == RETURN

    assert world.resume() is True


def test_a_resume_that_was_stuck_on_the_way_is_refused(world: World) -> None:
    """After a long outage a reliable message can hang for many seconds.

    By then the operator has been told that it failed.
    """
    world.run(5.0)
    world.link(False)
    world.run(5.0)
    world.link(True)
    world.run(5.0)
    asked_ms = world.ms

    world.run(4.1)
    assert not world.manager.on_resume(world.ns, asked_ms * MS, "op")
    world.run(1.0)
    assert world.mode in (HOLD, RETURN)

    asked_ms = world.ms
    world.run(3.9)
    assert world.manager.on_resume(world.ns, asked_ms * MS, "op")


def test_a_resume_from_before_the_link_came_back_is_refused(world: World) -> None:
    """It waited in a queue; the operator hadn't seen where the rover went."""
    world.link(up=False)
    world.run(5)
    sent_ms = world.ms
    world.link(up=True)
    world.run(10)

    assert world.resume(sent_ms=sent_ms) is False
    assert world.mode == RETURN


def test_a_short_gap_restarts_the_healthy_time(world: World) -> None:
    world.link(up=False)
    world.run(5)
    world.link(up=True)
    world.run(4)
    world.link(up=False)
    world.run(1.5)
    world.link(up=True)
    world.run(1.5)

    assert world.resume() is False


def test_resume_does_nothing_outside_autonomy(world: World) -> None:
    assert world.resume() is False
    world.link(up=False)
    world.run(1)
    assert world.mode == DEGRADED
    assert world.resume() is False
    assert world.mode == DEGRADED


def test_heartbeats_without_the_way_back_are_not_a_healthy_link(world: World) -> None:
    """Data from the rover can stay lost while the rover still hears the base."""
    world.link(up=False)
    world.run(5)
    world.heartbeats = True
    world.run(20)

    assert world.resume() is False
    assert world.mode == RETURN


def test_losing_only_the_way_back_stops_the_rover_where_it_is(world: World) -> None:
    """The operator sees nothing any more, although commands still arrive.

    A dead link_monitor looks the same, and driving away on a good link would be
    wrong. Heartbeats still arrive, so the operator can at least stop the rover.
    """
    world.answers = False
    world.run(2.4)
    assert world.mode == TELEOP
    world.run(3)

    assert world.modes() == [TELEOP, DEGRADED, HOLD]
    assert world.changes[-1][2] == "no answer from the base"

    world.answers = True
    world.run(3)
    assert world.resume() is True


def test_a_restarted_manager_waits_for_the_operator() -> None:
    """It can't know what happened before, not even whether the rover was holding."""
    world = World()
    world.manager = ModeManager(restarted=True)
    world.run(30)
    assert world.modes() == [HOLD]
    assert world.crumbs == []

    assert world.resume() is True
    assert world.mode == TELEOP


def test_a_resume_from_the_future_is_refused(world: World) -> None:
    """The two clocks differ, so nobody can tell how old it is."""
    world.link(up=False)
    world.run(5)
    world.link(up=True)
    world.run(5)

    assert world.resume(sent_ms=world.ms + 101) is False
    assert world.resume(sent_ms=world.ms + 100) is True


def test_a_pause_of_the_computer_does_not_start_a_return(world: World) -> None:
    """Answers may be waiting; the timer can come first after such a pause."""
    world.link(up=False)
    world.run(1)
    assert world.mode == DEGRADED

    world.ms += 5000
    world.manager.update(world.ns)
    assert world.mode == DEGRADED

    world.run(1.9)
    assert world.mode == DEGRADED
    world.run(0.3)
    assert world.mode == RETURN


def test_dead_heartbeats_on_a_working_link_do_not_start_a_return(world: World) -> None:
    """The failsafe holds the rover; the link answers, so nothing is blacked out."""
    world.heartbeats = False
    world.run(20)

    assert world.modes() == [TELEOP, DEGRADED]


def test_an_answer_older_than_two_seconds_does_not_count(world: World) -> None:
    world.link(up=False)
    world.run(5)
    world.heartbeats = True
    for _ in range(50):
        world.run(0.1)
        world.manager.on_echo(world.ns, world.ns - 2001 * MS)

    assert world.resume() is False


def test_operator_stop_during_a_blackout_holds(world: World) -> None:
    world.stopped = True
    world.run(1)
    world.link(up=False)
    world.run(8)

    assert world.modes() == [TELEOP, DEGRADED, HOLD]


def test_operator_stop_ends_a_return_for_good(world: World) -> None:
    world.link(up=False)
    world.run(5)
    assert world.mode == RETURN
    world.stopped = True
    world.run(1)
    assert world.mode == HOLD
    assert world.manager.target is None

    world.stopped = False
    world.link(up=True)
    world.run(10)
    assert world.mode == HOLD


@pytest.mark.parametrize(("reached", "why"), [(True, "arrived"), (False, "return failed: no path")])
def test_the_end_of_a_return_is_a_hold(world: World, reached: bool, why: str) -> None:
    world.link(up=False)
    world.run(5)
    world.manager.on_return_finished(world.ns, reached, "no path")
    world.collect()

    assert world.changes[-1][1:] == (HOLD, why)


def test_a_late_result_of_an_old_return_changes_nothing(world: World) -> None:
    world.manager.on_return_finished(world.ns, True, "")
    assert world.mode == TELEOP


def test_breadcrumbs_only_while_the_operator_drives_on_a_good_link(world: World) -> None:
    places = [crumb.x for crumb in world.crumbs]
    assert len(places) == 5
    gaps = [b - a for a, b in zip(places, places[1:], strict=False)]
    assert all(2.0 <= gap < 2.11 for gap in gaps), "2 m, plus at most one step of 0.1 m"
    count = len(world.crumbs)

    world.link(up=False)
    world.run(1)
    world.x += 50.0
    world.run(5)
    assert len(world.crumbs) == count


def test_no_breadcrumb_from_an_old_link_measurement() -> None:
    manager = ModeManager()
    manager.on_echo(0, 0)
    manager.on_quality(0, -60.0, 0.0)
    assert manager.on_rover_state(1500 * MS, ARMED, 0.0, 0.0) is None
    manager.on_echo(1500 * MS, 1500 * MS)
    assert manager.on_rover_state(1501 * MS, ARMED, 0.0, 0.0) is None
    manager.on_quality(1501 * MS, -60.0, 0.0)
    assert manager.on_rover_state(1502 * MS, ARMED, 0.0, 0.0) is not None


def test_a_second_blackout_works_like_the_first(world: World) -> None:
    for _ in range(2):
        world.link(up=False)
        world.run(5)
        world.link(up=True)
        world.run(4)
        assert world.resume() is True
        world.run(5)

    assert world.modes() == [TELEOP] + [DEGRADED, RETURN, TELEOP] * 2


@pytest.mark.parametrize("heartbeats_outlast_s", [0.0, 2.0])
def test_the_return_never_ends_where_the_link_was_already_dead(
    world: World, heartbeats_outlast_s: float
) -> None:
    """Loss is measured 2 s late, so here it stays at 0 % after the link died."""
    world.speed = 5.0
    world.run(4)
    died_at = world.x
    world.answers = False
    world.run(heartbeats_outlast_s)
    world.heartbeats = False
    world.run(10)

    assert world.mode == RETURN
    assert max(crumb.x for crumb in world.crumbs) > died_at, "no crumb to take back"
    assert died_at - 2.6 <= world.manager.target[0] <= died_at


def test_a_crumb_taken_back_stays_forgotten_in_the_next_blackout(world: World) -> None:
    world.speed = 5.0
    died_at = world.x
    world.link(up=False)
    world.run(1.5)
    assert max(crumb.x for crumb in world.crumbs) > died_at, "no crumb to take back"
    world.rssi = -90.0  # the link answers again, but too weakly for a new crumb
    world.link(up=True)
    world.run(5)
    assert world.mode == TELEOP
    world.link(up=False)
    world.run(5)

    assert world.mode == RETURN
    assert world.manager.target[0] <= died_at


def test_a_clock_set_back_does_not_strand_the_machine(world: World) -> None:
    world.link(up=False)
    world.run(1)
    assert world.mode == DEGRADED
    back = world.ns - 5_000 * MS
    for ms in range(0, 2000, 100):
        world.manager.update(back + ms * MS)
        assert world.mode == DEGRADED, ms
    world.manager.update(back + 2000 * MS)
    assert world.mode == RETURN


def test_an_old_answer_does_not_count_after_the_clock_was_set_back(world: World) -> None:
    world.manager.update(world.ns - 5_000 * MS)
    world.collect()
    assert world.mode == DEGRADED
