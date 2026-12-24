"""Which positions count as a good spot to come back to."""

from __future__ import annotations

import math

import pytest
from rover_autonomy.breadcrumbs import MAX_CRUMBS, Breadcrumb, BreadcrumbTrail

GOOD = {"rssi_dbm": -60.0, "probe_loss_pct": 0.0}


def drive(trail: BreadcrumbTrail, xs: list[float], **quality: float) -> list[Breadcrumb]:
    """Offer one position per x; return the ones that were kept."""
    link = GOOD | quality
    kept = [trail.offer(t_ns=i, x=x, y=0.0, **link) for i, x in enumerate(xs)]
    return [crumb for crumb in kept if crumb is not None]


def test_empty_trail_has_no_latest() -> None:
    assert BreadcrumbTrail().latest() is None


def test_first_good_position_is_kept_with_its_link_values() -> None:
    trail = BreadcrumbTrail()

    crumb = trail.offer(t_ns=7, x=1.0, y=-2.0, rssi_dbm=-70.5, probe_loss_pct=3.0)

    assert crumb == Breadcrumb(t_ns=7, x=1.0, y=-2.0, rssi_dbm=-70.5, probe_loss_pct=3.0)
    assert trail.latest() == crumb


def test_one_crumb_every_two_metres() -> None:
    kept = drive(BreadcrumbTrail(), [i * 0.25 for i in range(41)])

    assert [crumb.x for crumb in kept] == [0.0, 2.0, 4.0, 6.0, 8.0, 10.0]


def test_spacing_is_measured_from_the_last_crumb_in_a_straight_line() -> None:
    trail = BreadcrumbTrail()
    trail.offer(t_ns=0, x=0.0, y=0.0, **GOOD)

    assert trail.offer(t_ns=1, x=1.9, y=0.0, **GOOD) is None
    assert trail.offer(t_ns=2, x=1.2, y=1.5, **GOOD) is None
    assert trail.offer(t_ns=3, x=1.2, y=1.6, **GOOD) is not None


def test_standing_still_drops_nothing_more() -> None:
    assert len(drive(BreadcrumbTrail(), [5.0] * 100)) == 1


@pytest.mark.parametrize(
    ("rssi_dbm", "kept"), [(-84.9, True), (-85.0, False), (-85.1, False), (math.nan, False)]
)
def test_signal_limit(rssi_dbm: float, kept: bool) -> None:
    assert bool(drive(BreadcrumbTrail(), [0.0], rssi_dbm=rssi_dbm)) is kept


@pytest.mark.parametrize(
    ("probe_loss_pct", "kept"), [(9.9, True), (10.0, False), (100.0, False), (math.nan, False)]
)
def test_loss_limit(probe_loss_pct: float, kept: bool) -> None:
    assert bool(drive(BreadcrumbTrail(), [0.0], probe_loss_pct=probe_loss_pct)) is kept


def test_both_limits_must_hold() -> None:
    trail = BreadcrumbTrail()

    assert drive(trail, [0.0], rssi_dbm=-90.0) == []
    assert drive(trail, [0.0], probe_loss_pct=50.0) == []
    assert trail.latest() is None


def test_latest_stays_at_the_last_good_spot_while_the_link_is_degraded() -> None:
    trail = BreadcrumbTrail()
    drive(trail, [0.0, 2.0, 4.0])

    assert drive(trail, [6.0, 8.0, 10.0], probe_loss_pct=40.0) == []
    assert trail.latest().x == 4.0

    assert [crumb.x for crumb in drive(trail, [12.0])] == [12.0]
    assert trail.latest().x == 12.0


@pytest.mark.parametrize("bad", [math.nan, math.inf])
def test_an_unusable_position_is_never_kept(bad: float) -> None:
    trail = BreadcrumbTrail()

    assert trail.offer(t_ns=0, x=bad, y=0.0, **GOOD) is None
    assert trail.offer(t_ns=1, x=0.0, y=bad, **GOOD) is None
    assert trail.latest() is None


def test_a_long_drive_keeps_only_the_newest_crumbs() -> None:
    trail = BreadcrumbTrail()
    drive(trail, [2.0 * i for i in range(MAX_CRUMBS + 10)])

    assert len(trail) == MAX_CRUMBS
    assert trail.latest().x == 2.0 * (MAX_CRUMBS + 9)


def test_limits_can_be_set() -> None:
    trail = BreadcrumbTrail(spacing_m=1.0, min_rssi_dbm=-50.0, max_loss_pct=1.0)

    assert drive(trail, [0.0], rssi_dbm=-60.0) == []
    assert drive(trail, [0.0], rssi_dbm=-40.0, probe_loss_pct=2.0) == []
    assert len(drive(trail, [0.0, 1.0, 2.0], rssi_dbm=-40.0)) == 3


def test_spacing_must_be_positive() -> None:
    with pytest.raises(ValueError):
        BreadcrumbTrail(spacing_m=0.0)


def test_crumbs_dropped_after_the_link_died_can_be_taken_back() -> None:
    """Loss is noticed late, so the newest crumbs can lie where nothing works."""
    trail = BreadcrumbTrail()
    drive(trail, [0.0, 2.0, 4.0, 6.0])

    trail.forget_after(1)
    assert trail.latest().x == 2.0
    assert len(trail) == 2

    # The spacing counts from what is left.
    assert trail.offer(t_ns=9, x=3.0, y=0.0, **GOOD) is None
    assert trail.offer(t_ns=9, x=4.0, y=0.0, **GOOD) is not None

    trail.forget_after(-1)
    assert trail.latest() is None
