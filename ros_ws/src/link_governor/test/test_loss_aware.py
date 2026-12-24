"""The governor with ``loss_aware`` on: loss, congestion and the video ceiling.

The link model is deterministic: independent packet loss turns into frame loss
through the frame size, and a rate cap drops the excess and fills its queue once the
offered load exceeds it. It checks the governor's rules, not how a real link performs.
"""

from __future__ import annotations

import math
from types import SimpleNamespace

import pytest
from link_governor.capacity import CapacityConfig, load_capacity_config
from link_governor.governor import GovernorCore, GovernorDecision
from link_governor.settings import GovernorSettings
from rover_link_common.budget import allocate, load_budget
from rover_link_common.classes import TopicClass

RESERVES_KBPS = 345.0
FLOOR_KBPS = 150
QUEUE_MS = 100.0
LOSS_AWARE = GovernorSettings(loss_aware=True)


def _core(
    settings: GovernorSettings = LOSS_AWARE, capacity_cfg: CapacityConfig | None = None
) -> GovernorCore:
    return GovernorCore(
        load_budget("tuned"),
        capacity_cfg=capacity_cfg or load_capacity_config("tuned"),
        settings=settings,
    )


def _update(
    core: GovernorCore,
    second: float,
    *,
    rx_kbps: float,
    frame_loss: float = 0.0,
    rtt_ms: float = 100.0,
    age_s: float = 0.0,
) -> GovernorDecision:
    return core.update(
        SimpleNamespace(video_rx_kbps=rx_kbps, total_rx_kbps=rx_kbps, frame_loss_pct=frame_loss),
        SimpleNamespace(rtt_p50_ms=rtt_ms, rx_kbps=0.0),
        float(second),
        report_age_s=age_s,
    )


def _drive(
    core: GovernorCore,
    seconds: range,
    *,
    packet_loss: float = 0.0,
    cap_kbps: float | None = None,
    rtt_ms: float = 100.0,
) -> list[GovernorDecision]:
    """Close the loop: the last target is what the link carries next."""
    decisions = []
    target = core.bootstrap().bitrate_kbps
    for second in seconds:
        offered = RESERVES_KBPS + target
        overload = 0.0 if cap_kbps is None else max(0.0, 1.0 - cap_kbps / offered)
        arrives = (1.0 - packet_loss / 100.0) * (1.0 - overload)
        packets = math.ceil(target * 1000.0 / 8.0 / 15.0 / 1400.0)
        arrived = arrives**packets
        decision = _update(
            core,
            second,
            rx_kbps=target * arrived,
            frame_loss=100.0 * (1.0 - arrived),
            rtt_ms=rtt_ms + (QUEUE_MS if overload else 0.0),
        )
        decisions.append(decision)
        target = decision.bitrate_kbps
    return decisions


@pytest.mark.parametrize("packet_loss", [5.0, 20.0])
def test_steady_random_loss_keeps_the_target_above_the_floor(packet_loss):
    decisions = _drive(_core(), range(120), packet_loss=packet_loss)
    assert min(decision.bitrate_kbps for decision in decisions[30:]) > FLOOR_KBPS
    # Steady loss is no evidence against the link, so science is not cut.
    assert all(decision.allocation[TopicClass.SCIENCE] == 275.0 for decision in decisions)
    assert decisions[-1].capacity_kbps == pytest.approx(2500.0)


@pytest.mark.parametrize("packet_loss", [5.0, 20.0])
def test_the_same_loss_without_the_mode_ends_at_the_floor(packet_loss):
    decisions = _drive(_core(GovernorSettings()), range(120), packet_loss=packet_loss)
    assert decisions[-1].bitrate_kbps == FLOOR_KBPS
    assert decisions[-1].allocation[TopicClass.SCIENCE] < 275.0


@pytest.mark.parametrize("packet_loss", [0.0, 5.0])
def test_a_real_cap_still_backs_off(packet_loss):
    core = _core()
    before = _drive(core, range(40), packet_loss=packet_loss)[-1]
    capped = _drive(core, range(40, 100), packet_loss=packet_loss, cap_kbps=800.0)
    assert before.capacity_kbps == pytest.approx(2500.0)
    # The first overloaded report already cuts.
    assert capped[0].capacity_kbps == pytest.approx(0.8 * before.capacity_kbps)
    # From then on the governor probes around the cap, as it should, and what it
    # offers fits under the cap most of the time.
    offered = [decision.bitrate_kbps + RESERVES_KBPS for decision in capped[15:]]
    assert sum(kbps <= 800.0 for kbps in offered) > 0.75 * len(offered)
    assert max(offered) < 1.1 * 800.0


@pytest.mark.parametrize("packet_loss", [0.0, 5.0])
def test_the_estimate_stays_near_a_cap_that_video_does_not_fill(packet_loss):
    """A ceiling taken from an estimate that ran away leaves no headroom.

    Loss keeps the target from climbing, so nothing overloads the cap and no
    signal ever contradicts the estimate. It must not rise on that silence.
    """
    core = _core()
    _drive(core, range(40), packet_loss=packet_loss)
    capped = _drive(core, range(40, 160), packet_loss=packet_loss, cap_kbps=800.0)
    assert max(decision.capacity_kbps for decision in capped[20:]) < 1.5 * 800.0


def test_rtt_inflation_alone_cuts_on_the_same_tick_as_without_the_mode():
    for settings in (GovernorSettings(), LOSS_AWARE):
        core = _core(settings)
        for second in range(30):
            before = _update(core, second, rx_kbps=1780.0)
        after = _update(core, 30, rx_kbps=1780.0, rtt_ms=200.0)
        assert after.capacity_kbps == pytest.approx(0.8 * before.capacity_kbps)
        assert after.bitrate_kbps <= 0.85 * before.bitrate_kbps


def test_loss_rising_above_the_links_own_cuts_without_rtt_inflation():
    """A short queue drops packets before it adds noticeable delay."""
    core = _core()
    before = _drive(core, range(60), packet_loss=5.0)[-1]
    first = _update(core, 60, rx_kbps=60.0, frame_loss=35.0)
    assert first.capacity_kbps == pytest.approx(before.capacity_kbps)
    second = _update(core, 61, rx_kbps=60.0, frame_loss=35.0)
    assert second.capacity_kbps == pytest.approx(0.8 * first.capacity_kbps)
    assert second.bitrate_kbps < before.bitrate_kbps


def test_video_ceiling_leaves_the_headroom_at_every_capacity():
    for capacity in (500.0, 600.0, 800.0, 1200.0, 2000.0, 2500.0):
        core = _core(capacity_cfg=CapacityConfig(initial_kbps=capacity, max_kbps=capacity))
        full = allocate(capacity, load_budget("tuned"))
        decisions = [core.bootstrap(), *_drive(core, range(60))]
        ceiling = max(FLOOR_KBPS, capacity * 0.85 - RESERVES_KBPS)
        for decision in decisions:
            assert decision.capacity_kbps == capacity
            assert decision.bitrate_kbps <= round(ceiling)
            assert decision.allocation[TopicClass.VIDEO] == pytest.approx(ceiling)
            # Only video gives something up.
            for cls in set(TopicClass) - {TopicClass.VIDEO}:
                assert decision.allocation[cls] == full[cls]
        assert decisions[-1].bitrate_kbps == round(ceiling)


def test_video_ceiling_follows_the_setting():
    for frac, expected in ((0.0, 455), (0.1, 375), (0.25, 255), (0.9, FLOOR_KBPS)):
        core = _core(
            GovernorSettings(loss_aware=True, reliable_headroom_frac=frac),
            CapacityConfig(initial_kbps=800.0, max_kbps=800.0),
        )
        assert _drive(core, range(60))[-1].bitrate_kbps == expected


def test_no_video_budget_stays_no_video_budget():
    """The ceiling never grants video something the allocator refused."""
    core = _core(capacity_cfg=CapacityConfig(initial_kbps=400.0, max_kbps=400.0))
    decision = core.bootstrap()
    assert decision.allocation[TopicClass.VIDEO] == 0.0
    assert decision.bitrate_kbps == FLOOR_KBPS


def test_one_report_of_total_loss_does_not_end_the_slow_start():
    core = _core()
    capacities, targets = [], []
    for second in range(8):
        lost = second == 1
        # Next to no throughput: only the slow start can raise the target.
        decision = _update(
            core, second, rx_kbps=0.0 if lost else 1.0, frame_loss=100.0 if lost else 0.0
        )
        capacities.append(decision.capacity_kbps)
        targets.append(decision.bitrate_kbps)
    # The empty report is held, and the probe goes on doubling after it.
    assert capacities[:4] == [500.0, 500.0, 2000.0, 2500.0]
    assert targets[-3:] == [1350, 1750, 1780]


def test_lasting_heavy_loss_ends_the_slow_start():
    core = _core()
    _update(core, 0, rx_kbps=1.0)
    for second in (1, 2, 3, 4):
        _update(core, second, rx_kbps=1.0, frame_loss=99.0)
    held = _update(core, 5, rx_kbps=1.0).capacity_kbps
    assert held < 1000.0
    # Additive steps at most from here on, no doubling.
    assert _update(core, 6, rx_kbps=1.0).capacity_kbps <= held + 100.0


@pytest.mark.parametrize(("frame_loss", "cuts"), [(45.0, False), (60.0, True)])
def test_target_is_cut_while_most_frames_are_lost(frame_loss, cuts):
    core = _core()
    for second in range(30):
        before = _update(core, second, rx_kbps=1780.0)
    # The same packet loss from here on: large frames lose more of it, which is
    # a reason for smaller frames and no evidence about the capacity.
    decisions = [
        _update(core, second, rx_kbps=700.0, frame_loss=frame_loss) for second in range(30, 60)
    ]
    assert (decisions[-1].bitrate_kbps < before.bitrate_kbps) is cuts
    assert decisions[-1].capacity_kbps == pytest.approx(2500.0)


def test_stale_reports_still_decay_the_estimate():
    core = _core()
    for second in range(30):
        before = _update(core, second, rx_kbps=1780.0)
    decisions = [
        _update(core, second, rx_kbps=1780.0, age_s=second - 29.0) for second in range(30, 42)
    ]
    assert decisions[1].capacity_kbps == pytest.approx(before.capacity_kbps)
    assert decisions[2].capacity_kbps == pytest.approx(0.8 * before.capacity_kbps)
    assert decisions[-1].capacity_kbps == pytest.approx(0.8**10 * before.capacity_kbps)
    assert decisions[-1].bitrate_kbps == FLOOR_KBPS


def test_a_slower_path_is_accepted_after_the_rtt_window():
    """The link's delay grows once: 1 ms before, 200 ms after.

    The first 10 s look like a queue and are treated as one. The RTT minimum
    then forgets the old path, and the governor climbs back. This is why the
    mode keeps the 10 s window: a longer one would need a second rule to tell
    a slower path from a queue.
    """
    core = _core()
    _drive(core, range(40), rtt_ms=1.0)
    decisions = _drive(core, range(40, 90), rtt_ms=200.0)
    assert min(decision.capacity_kbps for decision in decisions[:15]) < 1250.0
    assert decisions[-1].capacity_kbps == pytest.approx(2500.0)
    assert decisions[-1].bitrate_kbps == 1780


def test_baseline_profile_ignores_the_mode():
    core = GovernorCore(load_budget("baseline"), settings=LOSS_AWARE)
    assert core.bootstrap().bitrate_kbps == 2000
    decision = _update(core, 0, rx_kbps=100.0, frame_loss=50.0)
    assert decision.enabled is False
    assert decision.bitrate_kbps == 2000


def test_ceiling_on_two_radios_counts_only_the_video_radio():
    """The control classes are on the other radio and take nothing from video."""
    core = GovernorCore(
        load_budget("tuned-dual"),
        capacity_cfg=CapacityConfig(initial_kbps=1000.0, max_kbps=1000.0),
        settings=LOSS_AWARE,
    )
    assert core.bootstrap().allocation[TopicClass.VIDEO] == pytest.approx(0.85 * 1000.0 - 275.0)
