"""The governor's default decisions, compared with a recorded series.

``data/decisions_without_loss_awareness.csv`` holds 171 ticks of input and
the decisions the governor took on them before it had any loss-aware mode
(commit 6ce2154). The file is the reference: a difference here means the
default behaviour changed, so the file must not be recorded again to make this
test pass. The inputs cover a clean link, light and heavy loss, a queue, a
silent receiver, empty and unusable reports, a starved link and the recovery
after each.

The recording is older than the smallest RTT rise that counts as a queue
(``rtt_inflation_min_ms``), so it is replayed with that rule at 0. The rule has
its own tests in ``test_capacity.py``.

The comparison is exact. Ticks are 0 or 1 s apart, so the estimator's powers
have an exponent of 0 or 1 and give the same number on every platform.
"""

from __future__ import annotations

import csv
import dataclasses
from pathlib import Path
from types import SimpleNamespace

from link_governor.capacity import load_capacity_config
from link_governor.governor import GovernorCore
from link_governor.settings import GovernorSettings
from rover_link_common.budget import load_budget
from rover_link_common.classes import TopicClass

SERIES = Path(__file__).resolve().parent / "data" / "decisions_without_loss_awareness.csv"


def _recorded() -> list[dict[str, float]]:
    with SERIES.open(encoding="utf-8", newline="") as handle:
        return [
            {name: float(value) for name, value in row.items()} for row in csv.DictReader(handle)
        ]


def _decide(core: GovernorCore, row: dict[str, float]) -> dict[str, float | int | None]:
    decision = core.update(
        SimpleNamespace(
            video_rx_kbps=row["video_rx_kbps"],
            total_rx_kbps=row["total_rx_kbps"],
            frame_loss_pct=row["frame_loss_pct"],
        ),
        SimpleNamespace(rtt_p50_ms=row["rtt_p50_ms"], rx_kbps=row["link_rx_kbps"]),
        row["t_s"],
        report_age_s=row["report_age_s"],
    )
    assert decision.allocation is not None
    return {
        "capacity_kbps": decision.capacity_kbps,
        **{f"{cls.value}_kbps": decision.allocation[cls] for cls in TopicClass},
        "bitrate_kbps": decision.bitrate_kbps,
        "tier_hz": decision.tier_hz,
        "science_rate_kbps": decision.science_rate_kbps,
    }


def _expected(row: dict[str, float], decided: dict) -> dict[str, float]:
    """The recorded decision; a traffic class added since then must get nothing."""
    return {name: row.get(name, 0.0) for name in decided}


def _tuned_core(**kwargs) -> GovernorCore:
    capacity_cfg = dataclasses.replace(load_capacity_config("tuned"), rtt_inflation_min_ms=0.0)
    return GovernorCore(load_budget("tuned"), capacity_cfg=capacity_cfg, **kwargs)


def _assert_series_matches(core: GovernorCore) -> None:
    for row in _recorded():
        decided = _decide(core, row)
        assert decided == _expected(row, decided), f"t = {row['t_s']} s"


def test_default_governor_repeats_the_recorded_decisions():
    _assert_series_matches(_tuned_core())


def test_switching_loss_awareness_off_repeats_the_recorded_decisions():
    """The headroom has no effect either while the mode is off."""
    _assert_series_matches(
        _tuned_core(settings=GovernorSettings(loss_aware=False, reliable_headroom_frac=0.5))
    )


def test_recorded_series_tells_the_two_modes_apart():
    """The inputs reach the rules the mode replaces, so the check above bites."""
    core = _tuned_core(settings=GovernorSettings(loss_aware=True))
    rows = _recorded()
    decided = [_decide(core, row) for row in rows]
    differs = [values != _expected(row, values) for values, row in zip(decided, rows, strict=True)]
    assert sum(differs) > len(rows) / 2


def test_recorded_series_is_varied_enough_to_notice_a_change():
    rows = _recorded()
    assert {row["tier_hz"] for row in rows} == {10.0, 5.0, 2.0}
    assert min(row["bitrate_kbps"] for row in rows) == 150
    assert max(row["bitrate_kbps"] for row in rows) > 2000
    changes = [b["bitrate_kbps"] - a["bitrate_kbps"] for a, b in zip(rows, rows[1:], strict=False)]
    assert sum(change < 0 for change in changes) >= 10
    assert sum(change > 0 for change in changes) >= 10
    assert any(row["report_age_s"] > 2.0 for row in rows)
