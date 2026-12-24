"""The governor with ``science_floor`` on: what the science reserve means.

The link model is deterministic. Reliable samples wait in a queue that drains at
the rate the link gives them. The router takes only a few; the rest wait in the
science node, and the governor's own copy of a sample waits with them. As on the
real base, the link report averages over 5 s and the receiver report over 2 s. It
checks the governor's rules, not a real link.
"""

from __future__ import annotations

import math
from types import SimpleNamespace

import pytest
from link_governor.capacity import CapacityConfig, load_capacity_config
from link_governor.governor import GovernorCore
from link_governor.science import MIN_FLOOR_KBPS, ScienceFloor
from link_governor.settings import GovernorSettings
from rover_link_common.budget import load_budget
from rover_link_common.classes import TopicClass

SAMPLE_BYTES = 32796
SAMPLE_KBIT = SAMPLE_BYTES * 8 / 1000.0
RESERVE_KBPS = 275.0
CONTROL_KBPS = 70.0
FLOOR = GovernorSettings(science_floor=True)
STEP_S = 0.1
ROUTER_SAMPLES = 4


def _fixed(capacity_kbps: float) -> CapacityConfig:
    return CapacityConfig(initial_kbps=capacity_kbps, max_kbps=capacity_kbps, min_kbps=1.0)


def _core(
    settings: GovernorSettings = FLOOR, capacity_cfg: CapacityConfig | None = None
) -> GovernorCore:
    return GovernorCore(
        load_budget("tuned"),
        capacity_cfg=capacity_cfg or load_capacity_config("tuned"),
        settings=settings,
    )


class Link:
    """A rover that sends science through a queue, and a base that counts it."""

    def __init__(self, core: GovernorCore) -> None:
        self.core = core
        self.now_s = 0.0
        self.rate_kbps = core.bootstrap().science_rate_kbps
        self.tokens_kbit = SAMPLE_KBIT
        self.next_sample_s = 0.0
        self.queue_kbit = 0.0
        self.blocked: list[float] = []  # send times
        self.arrived: list[tuple[float, float]] = []
        self.samples = 0
        self.video: list[float] = []

    def run(
        self,
        seconds: int,
        *,
        reliable_kbps: float = 2000.0,
        video_kbps: float = 1000.0,
        science: bool = True,
        frame_loss: float = 0.0,
        base_heard: bool = True,
        thumbnails_kbps: float = 0.0,
    ) -> list:
        decisions = []
        for _ in range(seconds):
            for _ in range(round(1.0 / STEP_S)):
                self._step(reliable_kbps, science)
            self.video.append(video_kbps)
            total = self._rx_kbps() + sum(self.video[-5:]) / len(self.video[-5:]) + 14.0
            total += thumbnails_kbps
            video_rx = sum(self.video[-2:]) / len(self.video[-2:])
            if base_heard and self.core.science is not None:
                self.core.science.note_arrivals(total, self.now_s)
            decision = self.core.update(
                SimpleNamespace(
                    video_rx_kbps=video_rx,
                    total_rx_kbps=video_rx + thumbnails_kbps,
                    frame_loss_pct=frame_loss,
                ),
                SimpleNamespace(rtt_p50_ms=100.0, rx_kbps=12.0),
                self.now_s,
            )
            self.rate_kbps = decision.science_rate_kbps
            decisions.append(decision)
        return decisions

    def _step(self, reliable_kbps: float, science: bool) -> None:
        self.now_s += STEP_S
        self.tokens_kbit = min(SAMPLE_KBIT, self.tokens_kbit + self.rate_kbps * STEP_S)
        if science and self.now_s >= self.next_sample_s and self.tokens_kbit >= SAMPLE_KBIT - 1e-6:
            self.tokens_kbit = 0.0
            self.next_sample_s = self.now_s + 1.0
            self.blocked.append(self.now_s)
            self.samples += 1
        while self.blocked and self.queue_kbit <= (ROUTER_SAMPLES - 1) * SAMPLE_KBIT:
            sent_s = self.blocked.pop(0)
            self.queue_kbit += SAMPLE_KBIT
            if self.core.science is not None:
                self.core.science.note_sample(SAMPLE_BYTES, sent_s, self.now_s)
        sent = min(self.queue_kbit, reliable_kbps * STEP_S)
        self.queue_kbit -= sent
        self.arrived.append((self.now_s, sent))

    def waiting_kbit(self) -> float:
        return self.queue_kbit + len(self.blocked) * SAMPLE_KBIT

    def _rx_kbps(self) -> float:
        return sum(kbit for t, kbit in self.arrived if t > self.now_s - 5.0) / 5.0


def _science(decision) -> float:
    return decision.allocation[TopicClass.SCIENCE]


def test_the_setting_is_off_by_default():
    assert GovernorSettings().science_floor is False
    assert _core(GovernorSettings()).science is None


def test_reserve_is_held_while_video_pushes_the_estimate_down():
    """Video overloads the link: science keeps its rate and video pays."""
    link = Link(_core())
    link.run(20)
    decisions = link.run(30, frame_loss=30.0, video_kbps=300.0)
    assert decisions[-1].capacity_kbps < RESERVE_KBPS + CONTROL_KBPS + 60.0
    assert {_science(decision) for decision in decisions} == {RESERVE_KBPS}
    assert {decision.science_rate_kbps for decision in decisions} == {RESERVE_KBPS}
    assert decisions[-1].bitrate_kbps == 150


def test_the_same_pressure_without_the_floor_cuts_science():
    link = Link(_core(GovernorSettings()))
    link.run(20)
    decisions = link.run(30, frame_loss=30.0, video_kbps=100.0)
    assert min(decision.science_rate_kbps for decision in decisions) < 0.2 * RESERVE_KBPS


@pytest.mark.parametrize("capacity", [500.0, 800.0, 2000.0])
def test_video_never_gets_the_reserve_while_science_waits(capacity):
    """Not even the part a slow reliable path leaves unused."""
    link = Link(_core(capacity_cfg=_fixed(capacity)))
    for decision in link.run(60, reliable_kbps=100.0):
        video = decision.allocation[TopicClass.VIDEO]
        assert video <= max(0.0, capacity - CONTROL_KBPS - RESERVE_KBPS) + 1e-6


def test_reserve_goes_to_video_while_science_is_idle_and_comes_back():
    link = Link(_core(capacity_cfg=_fixed(1000.0)))
    busy = link.run(20)[-1]
    idle = link.run(20, science=False)
    assert busy.allocation[TopicClass.VIDEO] == pytest.approx(655.0)
    assert _science(idle[0]) == RESERVE_KBPS, "one late sample is not idle"
    assert _science(idle[-1]) == 0.0
    assert idle[-1].allocation[TopicClass.VIDEO] == pytest.approx(930.0)
    # The gate stays open, so the next sample can leave at once.
    assert idle[-1].science_rate_kbps == RESERVE_KBPS
    back = link.run(2)
    assert _science(back[-1]) == RESERVE_KBPS
    assert back[-1].allocation[TopicClass.VIDEO] == pytest.approx(655.0)


def test_floor_shrinks_to_what_the_link_delivers():
    link = Link(_core())
    link.run(20)
    rates, waits_s = [], []
    for _ in range(240):
        rates.append(_science(link.run(1, reliable_kbps=100.0)[0]))
        waits_s.append(link.waiting_kbit() / 100.0)
    assert 0.6 * 100.0 < sum(rates[60:]) / len(rates[60:]) < 1.4 * 100.0
    # Samples wait, but they do not pile up: at the full reserve the wait would
    # grow by more than 1.5 s every second and pass six minutes here.
    assert max(waits_s) < 25.0


@pytest.mark.parametrize("slow_kbps", [40.0, 55.0, 150.0])
def test_a_queue_built_on_a_slow_link_is_gone_soon_after_it(slow_kbps):
    """Seen on a stack: 22 s of samples stayed queued for as long as it ran.

    The link got better, but only just fast enough for what science sends.
    """
    link = Link(_core())
    link.run(20)
    waits_s = []
    for _ in range(120):
        link.run(1, reliable_kbps=slow_kbps)
        waits_s.append(link.waiting_kbit() / slow_kbps)
    assert max(waits_s) < 45.0
    link.run(60, reliable_kbps=265.0)
    assert link.waiting_kbit() < 3 * SAMPLE_KBIT


def test_the_reserve_is_released_when_the_last_sample_came_late():
    floor = ScienceFloor(RESERVE_KBPS)
    for second in range(20):
        now = float(second)
        floor.note_sample(SAMPLE_BYTES, now - 1.5, now)
        floor.note_arrivals(400.0, now)
        assert floor.update(100.0, now, rate_kbps=RESERVE_KBPS).waiting
    for second in range(20, 85):
        now = float(second)
        floor.note_arrivals(115.0, now)
        hold = floor.update(100.0, now, rate_kbps=RESERVE_KBPS)
    assert not hold.waiting


def test_one_late_sample_on_a_good_link_costs_nothing():
    """A busy computer can hold up one sample. A full router holds up each one."""
    floor = ScienceFloor(RESERVE_KBPS)
    for second in range(40):
        now = float(second)
        floor.note_sample(SAMPLE_BYTES, now - (1.2 if second == 20 else 0.0), now)
        floor.note_arrivals(100.0 + SAMPLE_KBIT + 14.0, now)
        hold = floor.update(100.0, now, rate_kbps=RESERVE_KBPS)
        assert hold.floor_kbps == RESERVE_KBPS


def test_small_pictures_are_not_taken_for_science():
    """The base counts them too; as science they would hide that samples queue up."""
    runs = []
    for thumbnails_kbps in (0.0, 60.0):
        link = Link(_core())
        link.run(20, thumbnails_kbps=thumbnails_kbps)
        slow = link.run(60, reliable_kbps=200.0, thumbnails_kbps=thumbnails_kbps)
        runs.append([_science(decision) for decision in slow])
    assert runs[1] == pytest.approx(runs[0])


def test_floor_returns_to_the_reserve_when_the_link_recovers():
    link = Link(_core())
    link.run(20)
    link.run(60, reliable_kbps=60.0)
    decisions = link.run(60)
    assert _science(decisions[-1]) == RESERVE_KBPS


def test_floor_never_closes_the_gate():
    link = Link(_core())
    link.run(20)
    decisions = link.run(120, reliable_kbps=5.0)
    assert min(_science(decision) for decision in decisions) >= MIN_FLOOR_KBPS
    # A slow gate is not an idle source: the reserve stays held.
    assert all(_science(decision) > 0.0 for decision in decisions)


def test_without_a_measurement_the_estimate_decides_as_before():
    """Nothing heard from the base: holding the rate would only fill the queue."""
    settings = (FLOOR, GovernorSettings())
    links = [Link(_core(setting)) for setting in settings]
    runs = [
        link.run(20, base_heard=False) + link.run(20, frame_loss=30.0, base_heard=False)
        for link in links
    ]
    for with_floor, plain in zip(*runs, strict=True):
        assert with_floor.allocation == plain.allocation
        assert with_floor.science_rate_kbps == plain.science_rate_kbps


def test_a_step_in_the_video_rate_is_not_read_as_lost_science():
    """The two reports average over 2 s and 5 s; a step must not look like a gap."""
    floor = ScienceFloor(RESERVE_KBPS)
    video = [200.0] * 20 + [2000.0] * 20 + [200.0] * 20
    for second in range(len(video)):
        now = float(second)
        floor.note_sample(SAMPLE_BYTES, now, now)
        # The link report's window is 5 s, the receiver report's 2 s.
        five = [video[max(0, second - back)] for back in range(5)]
        two = [video[max(0, second - back)] for back in range(2)]
        floor.note_arrivals(sum(five) / 5.0 + SAMPLE_KBIT + 14.0, now)
        hold = floor.update(sum(two) / 2.0, now, rate_kbps=RESERVE_KBPS)
        assert hold.waiting
        assert hold.floor_kbps == RESERVE_KBPS


@pytest.mark.parametrize("bad", [math.nan, math.inf, -1.0])
def test_unusable_readings_are_no_measurement(bad):
    floor = ScienceFloor(RESERVE_KBPS)
    floor.note_sample(SAMPLE_BYTES, 0.0, 0.0)
    floor.note_arrivals(bad, 0.0)
    assert floor.update(100.0, 0.0, rate_kbps=RESERVE_KBPS).floor_kbps is None


def test_loss_aware_ceiling_keeps_the_full_reserve_free():
    both = GovernorSettings(loss_aware=True, science_floor=True)
    link = Link(_core(both, _fixed(1000.0)))
    link.run(20)
    slow = link.run(60, reliable_kbps=100.0)[-1]
    assert _science(slow) < RESERVE_KBPS
    assert slow.allocation[TopicClass.VIDEO] == pytest.approx(0.85 * 1000.0 - 345.0)
    # Idle science frees its reserve but not the headroom.
    idle = link.run(60, science=False)[-1]
    assert idle.allocation[TopicClass.VIDEO] == pytest.approx(0.85 * 1000.0 - 70.0)


def test_baseline_profile_ignores_the_floor():
    core = GovernorCore(load_budget("baseline"), settings=FLOOR)
    assert core.science is None
