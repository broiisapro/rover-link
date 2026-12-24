"""Loss that error correction repaired still counts as loss.

With error correction on, the base rebuilds frames from what arrived, so
``frame_loss_pct`` stays near zero on a link that drops many packets. The
receiver report then carries ``packet_loss_pct``, counted before any repair.
"""

from __future__ import annotations

import math
from types import SimpleNamespace

import pytest
from link_governor.abr import AbrController
from link_governor.capacity import load_capacity_config
from link_governor.congestion import report_loss_pct
from link_governor.governor import GovernorCore
from link_governor.settings import GovernorSettings
from rover_link_common.budget import load_budget
from rover_link_msgs.msg import ReceiverReport

NAN = math.nan
LOSS_AWARE = GovernorSettings(loss_aware=True)


def _report(frame_loss: float, packet_loss: float, rx_kbps: float = 0.0) -> SimpleNamespace:
    return SimpleNamespace(
        video_rx_kbps=rx_kbps,
        total_rx_kbps=rx_kbps,
        frame_loss_pct=frame_loss,
        packet_loss_pct=packet_loss,
    )


def _repaired(core: GovernorCore, seconds: range, packet_loss) -> list:
    """Every frame arrives, whatever share of the packets is lost."""
    decisions = []
    target = core.bootstrap().bitrate_kbps
    for second in seconds:
        decision = core.update(
            _report(0.0, packet_loss(second), rx_kbps=target),
            SimpleNamespace(rtt_p50_ms=100.0, rx_kbps=0.0),
            float(second),
        )
        target = decision.bitrate_kbps
        decisions.append(decision)
    return decisions


def test_no_climb_while_repair_hides_ten_percent_loss():
    core = GovernorCore(load_budget("tuned"))
    start = core.bootstrap()
    decisions = _repaired(core, range(60), lambda _: 10.0)
    assert max(d.bitrate_kbps for d in decisions) <= start.bitrate_kbps
    assert max(d.capacity_kbps for d in decisions) <= start.capacity_kbps


def test_repaired_loss_above_five_percent_ends_at_the_minimum_bitrate():
    """The plain rule cannot tell steady loss from a queue, repaired or not.
    ``loss_aware`` can, so there the same link keeps its bitrate."""
    plain = _repaired(GovernorCore(load_budget("tuned")), range(60), lambda _: 10.0)
    aware = _repaired(
        GovernorCore(load_budget("tuned"), settings=LOSS_AWARE), range(60), lambda _: 10.0
    )
    assert plain[-1].bitrate_kbps == 150
    assert aware[-1].bitrate_kbps >= 2000


def test_the_bitrate_is_cut_even_with_budget_to_spare():
    abr = AbrController(initial_kbps=1000)
    link = SimpleNamespace(rtt_p50_ms=100.0)
    assert abr.step(_report(0.0, 10.0, rx_kbps=1000.0), link, 2500.0, 0.0) == 850


def test_climbs_when_the_packets_arrive_too():
    core = GovernorCore(load_budget("tuned"))
    assert _repaired(core, range(60), lambda _: 0.0)[-1].bitrate_kbps > 2000


def test_loss_aware_mode_sees_hidden_loss_rise():
    """Loss that was always there is tolerated; a rise is congestion."""
    core = GovernorCore(load_budget("tuned"), settings=LOSS_AWARE)
    decisions = _repaired(core, range(90), lambda second: 10.0 if second < 60 else 35.0)
    before, after = decisions[59], decisions[66]
    assert before.bitrate_kbps > 1000
    assert after.bitrate_kbps < before.bitrate_kbps
    assert after.capacity_kbps < before.capacity_kbps


@pytest.mark.parametrize("settings", [GovernorSettings(), LOSS_AWARE])
@pytest.mark.parametrize("unused", [NAN, 0.0])
def test_without_error_correction_every_decision_is_the_same(settings, unused):
    """NaN is what the receiver sends for whole frames. 0 is what a field reads
    that nobody fills, and it must not hide the frame loss."""

    class WithField(GovernorCore):
        def update(self, report, link, now_s, report_age_s=0.0):
            fields = {**vars(report), "packet_loss_pct": unused}
            return super().update(SimpleNamespace(**fields), link, now_s, report_age_s)

    plain, with_field = (
        kind(load_budget("tuned"), capacity_cfg=load_capacity_config("tuned"), settings=settings)
        for kind in (GovernorCore, WithField)
    )
    for second in range(120):
        frame_loss = (0.0, 3.0, 12.0, 60.0, NAN, 0.0)[second // 20]
        row = SimpleNamespace(video_rx_kbps=800.0, total_rx_kbps=800.0, frame_loss_pct=frame_loss)
        link = SimpleNamespace(rtt_p50_ms=100.0, rx_kbps=0.0)
        assert with_field.update(row, link, float(second)) == plain.update(row, link, float(second))


@pytest.mark.parametrize(
    ("frame_loss", "packet_loss", "expected"),
    [
        (3.0, 10.0, 10.0),
        (12.0, 4.0, 12.0),
        (12.0, NAN, 12.0),
        (NAN, 7.0, 7.0),
        (NAN, 0.0, NAN),
        (NAN, NAN, NAN),
    ],
)
def test_the_larger_loss_counts(frame_loss, packet_loss, expected):
    assert report_loss_pct(_report(frame_loss, packet_loss)) == pytest.approx(expected, nan_ok=True)


def test_reports_without_the_field_still_work():
    assert report_loss_pct(SimpleNamespace(frame_loss_pct=6.0)) == 6.0


def test_the_field_has_this_name_in_the_real_message():
    msg = ReceiverReport()
    assert msg.packet_loss_pct == 0.0
    msg.packet_loss_pct = 10.0
    assert report_loss_pct(msg) == 10.0
