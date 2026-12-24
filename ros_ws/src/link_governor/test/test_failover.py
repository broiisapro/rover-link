"""The switch between full video and small pictures, on a fake clock."""

from __future__ import annotations

import math
from types import SimpleNamespace

import pytest
from link_governor.capacity import load_capacity_config
from link_governor.failover import FULL, THUMBNAIL, FailoverControl
from link_governor.governor import MIN_SCIENCE_KBPS, GovernorCore
from link_governor.settings import GovernorSettings
from rover_link_common.budget import load_budget
from rover_link_common.classes import TopicClass

REPORT_S = 0.2
# The link monitor needs this long to call a radio down or up again.
DOWN_AFTER_S = 0.6
UP_AFTER_S = 0.3
CONTROL = (TopicClass.ESTOP, TopicClass.TELEOP, TopicClass.TELEMETRY, TopicClass.LINK)


class Radios:
    """Feeds health reports as the link monitor would and notes the changes."""

    def __init__(self, control: FailoverControl) -> None:
        self.control = control
        self.now_s = 1000.0
        self.changes: list[tuple[float, str]] = []
        # What the link monitor knows: when the video radio last answered.
        self.answered_s: float | None = None

    def run(self, seconds: float, video_up: bool, backup_up: bool = True) -> None:
        for _ in range(round(seconds / REPORT_S)):
            self.now_s += REPORT_S
            self.control.on_health("radio900", backup_up, 30.0, self.now_s, 0.1)
            if video_up:
                self.answered_s = self.now_s
            silent_s = None if self.answered_s is None else self.now_s - self.answered_s
            if not video_up and silent_s is not None:
                silent_s += DOWN_AFTER_S
            if self.control.on_health("radio24", video_up, 20.0, self.now_s, silent_s):
                self.changes.append((self.now_s, self.control.mode))

    def modes(self) -> list[str]:
        return [mode for _, mode in self.changes]


@pytest.fixture
def radios():
    return Radios(FailoverControl("radio24", "radio900", 1000))


def test_an_outage_switches_within_two_seconds_and_back_within_three(radios):
    radios.run(20.0, video_up=True)
    assert radios.changes == []
    dark_s = radios.now_s
    radios.run(DOWN_AFTER_S, video_up=True)
    radios.run(5.0, video_up=False)
    assert radios.modes() == [THUMBNAIL]
    assert radios.changes[0][0] - dark_s <= 2.0

    light_s = radios.now_s
    radios.run(UP_AFTER_S + REPORT_S, video_up=False)
    radios.run(5.0, video_up=True)
    assert radios.modes() == [THUMBNAIL, FULL]
    assert 1.0 <= radios.changes[1][0] - light_s <= 3.0


def test_a_break_in_the_recovery_starts_the_hold_again(radios):
    radios.run(5.0, video_up=True)
    radios.run(2.0, video_up=False)
    for _ in range(20):
        radios.run(0.8, video_up=True)
        radios.run(0.2, video_up=False)
    assert radios.modes() == [THUMBNAIL]


def test_a_flapping_radio_settles_on_small_pictures(radios):
    """Up long enough to pass one hold each time, for a minute and a half."""
    radios.run(5.0, video_up=True)
    for _ in range(30):
        radios.run(1.0, video_up=False)
        radios.run(2.0, video_up=True)
    assert radios.modes() == [THUMBNAIL, FULL, THUMBNAIL]


def test_the_hold_is_short_again_after_a_stable_time(radios):
    radios.run(5.0, video_up=True)
    for _ in range(5):
        radios.run(1.0, video_up=False)
        radios.run(1.4, video_up=True)
    assert radios.control.mode == THUMBNAIL
    radios.run(30.0, video_up=True)
    assert radios.control.mode == FULL
    radios.run(2.0, video_up=False)
    light_s = radios.now_s
    radios.run(5.0, video_up=True)
    assert radios.control.mode == FULL
    assert radios.changes[-1][0] - light_s <= 1.4


def test_the_hold_never_exceeds_eight_times_its_setting(radios):
    radios.run(5.0, video_up=True)
    for _ in range(12):
        radios.run(1.0, video_up=False)
        light_s = radios.now_s
        radios.run(9.0, video_up=True)
        assert radios.control.mode == FULL
        assert radios.changes[-1][0] - light_s <= 8.4


def test_waiting_for_the_base_is_not_an_outage(radios):
    radios.run(30.0, video_up=False, backup_up=False)
    # The control radio answers a moment earlier than the video radio.
    radios.run(0.6, video_up=False)
    radios.run(5.0, video_up=True)
    assert radios.changes == []


def test_a_video_radio_that_is_dead_from_the_start(radios):
    radios.run(5.0, video_up=False, backup_up=False)
    radios.run(2.0, video_up=False)
    assert radios.modes() == [THUMBNAIL]


def test_an_outage_of_both_radios_stops_full_video_too(radios):
    radios.run(5.0, video_up=True)
    radios.run(2.0, video_up=False, backup_up=False)
    assert radios.modes() == [THUMBNAIL]


def test_a_governor_started_during_an_outage_keeps_the_small_pictures(radios):
    """The monitor still knows when the radio last answered."""
    radios.answered_s = radios.now_s - 2.0
    radios.run(REPORT_S, video_up=False)
    assert radios.modes() == [THUMBNAIL]


def test_a_monitor_started_again_is_not_an_outage(radios):
    """It reports both radios down until each has answered three probes."""
    radios.run(5.0, video_up=True)
    for silent_s in (None, 0.1):
        radios.now_s += REPORT_S
        assert not radios.control.on_health("radio900", False, 30.0, radios.now_s, silent_s)
        assert not radios.control.on_health("radio24", False, 20.0, radios.now_s, silent_s)
    radios.run(5.0, video_up=True)
    assert radios.changes == []


def test_without_health_reports_video_goes_to_the_small_pictures(radios):
    """Nobody would notice the radio fail, and full video could end up on the
    control radio."""
    radios.run(5.0, video_up=True)
    assert not radios.control.check(radios.now_s + 2.9)
    assert radios.control.check(radios.now_s + 3.1)
    assert radios.control.mode == THUMBNAIL
    assert not radios.control.check(radios.now_s + 4.1), "one change, not one per check"

    # The reports are back. A radio that was up before has to prove itself again.
    radios.now_s += 60.0
    back_s = radios.now_s
    radios.run(5.0, video_up=True)
    assert radios.modes() == [FULL]
    assert 1.0 <= radios.changes[0][0] - back_s <= 1.4


def test_waiting_for_the_first_health_report_changes_nothing(radios):
    assert not radios.control.check(radios.now_s + 100.0)
    assert radios.control.mode == FULL


def _core(**settings) -> GovernorCore:
    return GovernorCore(
        load_budget("tuned-dual"),
        capacity_cfg=load_capacity_config("tuned-dual"),
        settings=GovernorSettings(**settings),
    )


def _tick(
    core: GovernorCore,
    now_s: float,
    rx_kbps=400.0,
    loss_pct=0.0,
    control_rtt_ms=30.0,
    report_age_s=0.0,
):
    report = SimpleNamespace(
        video_rx_kbps=rx_kbps, total_rx_kbps=rx_kbps, frame_loss_pct=loss_pct, window_s=2.0
    )
    link = SimpleNamespace(rtt_p50_ms=control_rtt_ms, rx_kbps=20.0)
    return core.update(report, link, now_s, report_age_s=report_age_s)


def _set_video_radio(core: GovernorCore, up: bool, now_s: float, rtt_ms: float = 20.0) -> None:
    for step in range(20):
        silent_s = 0.1 if up else DOWN_AFTER_S + step * REPORT_S
        core.failover.on_health("radio24", up, rtt_ms, now_s - 4.0 + step * REPORT_S, silent_s)


@pytest.mark.parametrize("settings", [{}, {"loss_aware": True, "science_floor": True}])
def test_only_the_stream_that_is_sent_has_a_budget(settings):
    core = _core(**settings)
    _set_video_radio(core, True, 100.0)
    for second in range(20):
        full = _tick(core, 100.0 + second)
    assert full.allocation[TopicClass.VIDEO] >= 150.0
    assert full.allocation[TopicClass.VIDEO_THUMB] == 0.0

    _set_video_radio(core, False, 124.0)
    for second in range(120):
        small = _tick(core, 124.0 + second, rx_kbps=0.0, loss_pct=100.0)
        assert small.allocation[TopicClass.VIDEO] == 0.0
        assert small.allocation[TopicClass.VIDEO_THUMB] == 60.0
        assert small.science_rate_kbps == MIN_SCIENCE_KBPS
        # The bitrate waits for the return instead of falling to its minimum.
        assert small.bitrate_kbps == full.bitrate_kbps
        assert small.capacity_kbps == full.capacity_kbps
        for cls in CONTROL:
            assert small.allocation[cls] == full.allocation[cls]


@pytest.mark.parametrize("settings", [{}, {"loss_aware": True, "science_floor": True}])
def test_full_video_returns_at_the_rate_it_had(settings):
    core = _core(**settings)
    _set_video_radio(core, True, 100.0)
    # Past the fast start and well below the limit, where a jump would not show.
    core.capacity.slow_start = False
    core.capacity.capacity_kbps = 1000.0
    for second in range(8):
        before = _tick(core, 112.0 + second)
    assert before.capacity_kbps < 2000.0
    _set_video_radio(core, False, 124.0)
    for second in range(120):
        _tick(core, 124.0 + second, rx_kbps=0.0, loss_pct=100.0)
    _set_video_radio(core, True, 248.0)
    assert core.failover.mode == FULL
    # The first reports still cover the pause and read as loss.
    for second in range(2):
        back = _tick(core, 244.0 + second, rx_kbps=50.0, loss_pct=80.0)
        assert back.bitrate_kbps == before.bitrate_kbps
        assert back.allocation[TopicClass.VIDEO_THUMB] == 0.0
        assert back.science_rate_kbps == pytest.approx(275.0)
    # The two minutes are not made up for in one step.
    after = _tick(core, 246.0)
    assert abs(after.capacity_kbps - before.capacity_kbps) <= 200.0


def test_a_queue_is_judged_on_the_radio_video_uses():
    def settled_core():
        core = _core()
        _set_video_radio(core, True, 100.0)
        for second in range(20):
            decision = _tick(core, 100.0 + second)
        return core, decision.capacity_kbps

    core, before = settled_core()
    assert _tick(core, 120.0, control_rtt_ms=500.0).capacity_kbps >= before
    core, before = settled_core()
    core.failover.on_health("radio24", True, 500.0, 120.0, 0.1)
    assert _tick(core, 120.0).capacity_kbps < before


def test_silence_of_the_control_radio_is_no_verdict_on_the_video_radio():
    for control_up in (False, True):
        core = _core()
        _set_video_radio(core, True, 100.0)
        for second in range(20):
            before = _tick(core, 100.0 + second)
        core.failover.on_health("radio900", control_up, 30.0, 120.0, 0.1)
        for second in range(30):
            after = _tick(core, 120.0 + second, report_age_s=3.0 + second)
        assert (after.bitrate_kbps == before.bitrate_kbps) is not control_up
        assert (after.capacity_kbps == before.capacity_kbps) is not control_up


def test_no_measurement_yet_is_not_a_queue():
    core = _core()
    assert math.isnan(core.failover.video_rtt_ms)
    first = _tick(core, 100.0).capacity_kbps
    assert _tick(core, 101.0).capacity_kbps >= first


@pytest.mark.parametrize("profile", ["tuned", "baseline"])
def test_one_radio_has_no_failover(profile):
    core = GovernorCore(load_budget(profile), capacity_cfg=load_capacity_config(profile))
    assert core.failover is None
