"""Closed-loop ABR behaviour against a simulated link (issue #99).

The stack-level closed-loop test needs a video source that can fill the
bitrates it observes; the production moving SMPTE source (issue #89) does
that, and the real-stack scenario lives in
``tests/integration/test_abr_closed_loop.py``. This module keeps a
deterministic version of the same production pieces (capacity estimator,
budget allocator and ABR controller through ``GovernorCore``) against a small
link and content model, so the controller's closed-loop behaviour is pinned
without Docker: the model gives the fixed-priority reserves their bandwidth
first and the video stream the remainder, reports loss and RTT inflation once
demand exceeds a cap, and lets uncapped content fill whatever bitrate the
controller asks for up to ``CONTENT_MAX_KBPS``. The test names say
"simulated" so they are never mistaken for the stack-level check.
"""

from __future__ import annotations

from types import SimpleNamespace

import pytest
from link_governor.capacity import load_capacity_config
from link_governor.governor import GovernorCore
from rover_link_common.budget import load_budget
from rover_link_common.classes import TopicClass

CONTENT_MAX_KBPS = 2500.0
CAP_KBPS = 800.0
RTT_BASE_MS = 50.0
BASELINE_RESERVES_KBPS = 345.0


def _report(video_rx_kbps: float, total_rx_kbps: float, loss_pct: float):
    return SimpleNamespace(
        video_rx_kbps=float(video_rx_kbps),
        total_rx_kbps=float(total_rx_kbps),
        frame_loss_pct=float(loss_pct),
        max_gap_ms=0.0,
    )


def _quality(rx_kbps: float, rtt_p50_ms: float):
    return SimpleNamespace(rx_kbps=float(rx_kbps), rtt_p50_ms=float(rtt_p50_ms))


def _simulate(
    phases: list[tuple[float | None, int]],
    *,
    content_max_kbps: float = CONTENT_MAX_KBPS,
    baseline: bool = False,
) -> list[dict]:
    """Run the governor through (cap, seconds) phases on a deterministic link."""
    profile = "baseline" if baseline else "tuned"
    core = GovernorCore(
        load_budget(profile),
        capacity_cfg=None if baseline else load_capacity_config("tuned"),
    )
    allocation = {cls: 0.0 for cls in TopicClass}
    rows: list[dict] = []
    second = 0

    for cap_kbps, phase_seconds in phases:
        for _ in range(phase_seconds):
            target = 2000.0 if baseline else min(float(core.abr.current_kbps), content_max_kbps)
            if baseline:
                other = BASELINE_RESERVES_KBPS
            else:
                other = sum(
                    value for cls, value in allocation.items() if cls is not TopicClass.VIDEO
                )
            offered_total = other + target

            if cap_kbps is None:
                delivered_video = target
                delivered_total = offered_total
                loss_pct = 0.0
                rtt_ms = RTT_BASE_MS
            else:
                delivered_total = min(offered_total, cap_kbps)
                video_room = max(0.0, cap_kbps - other)
                delivered_video = min(target, video_room)
                loss_pct = 100.0 * (1.0 - delivered_total / offered_total)
                overload = max(0.0, offered_total - cap_kbps) / cap_kbps
                rtt_ms = RTT_BASE_MS + 500.0 * overload

            rows.append(
                {
                    "second": second,
                    "cap_kbps": cap_kbps,
                    "target_kbps": target,
                    "offered_kbps": offered_total,
                    "loss_pct": loss_pct,
                    "rtt_ms": rtt_ms,
                }
            )
            second += 1

            if baseline:
                continue
            decision = core.update(
                _report(delivered_video, delivered_total, loss_pct),
                _quality(delivered_total, rtt_ms),
                float(second - 1),
            )
            assert decision.allocation is not None
            allocation = decision.allocation

    return rows


def test_abr_closed_loop_simulated_link():
    rows = _simulate([(CAP_KBPS, 20), (None, 40)])
    capped = [row for row in rows if row["cap_kbps"] is not None]
    uncapped = [row for row in rows if row["cap_kbps"] is None]

    assert capped[-1]["target_kbps"] < CAP_KBPS, (
        f"ABR target {capped[-1]['target_kbps']:.0f} did not fall below the "
        f"{CAP_KBPS:.0f} kbit/s cap"
    )
    recovered = next((row for row in uncapped if row["target_kbps"] > 1500.0), None)
    assert recovered is not None, "ABR target never climbed above 1500 kbit/s"
    assert recovered["second"] - 20 <= 40, (
        f"ABR target needed {recovered['second'] - 20} s to climb above 1500 kbit/s "
        "after the cap was removed"
    )


def test_baseline_simulated_link_loses_more_than_tuned_under_the_same_cap():
    tuned = _simulate([(CAP_KBPS, 20)])[-1]
    baseline = _simulate([(CAP_KBPS, 20)], baseline=True)[-1]

    assert baseline["target_kbps"] == pytest.approx(2000.0)
    assert baseline["loss_pct"] > tuned["loss_pct"], (
        f"baseline loss {baseline['loss_pct']:.1f} % is not above the tuned "
        f"{tuned['loss_pct']:.1f} % under the same cap"
    )


def test_simulated_loop_is_bounded_by_the_configured_maximum():
    rows = _simulate([(None, 90)])
    assert rows[-1]["target_kbps"] <= 2500.0
    assert all(row["offered_kbps"] <= CONTENT_MAX_KBPS + BASELINE_RESERVES_KBPS for row in rows)
