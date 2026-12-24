from pathlib import Path

import pytest
from rover_link_harness import plots

PNG_MAGIC = b"\x89PNG\r\n\x1a\n"


def make_row(
    profile: str,
    *,
    loss_pct: float = 0.0,
    delay_ms: int = 100,
    rate_kbit: int | None = 2000,
    teleop_p95_ms: float = 150.0,
    telemetry_delivery: float = 1.0,
    video_stall_pct: float = 1.0,
) -> dict:
    return {
        "profile": profile,
        "loss_pct": loss_pct,
        "loss_model": "bernoulli",
        "delay_ms": delay_ms,
        "rate_kbit": rate_kbit,
        "teleop_p95_ms": teleop_p95_ms,
        "telemetry_delivery": telemetry_delivery,
        "video_stall_pct": video_stall_pct,
    }


def sweep_rows() -> list[dict]:
    rows = []
    for loss in (0.0, 5.0, 10.0, 20.0, 30.0, 40.0):
        for profile, factor in (("baseline", 2.0), ("tuned", 1.0)):
            rows.append(
                make_row(
                    profile,
                    loss_pct=loss,
                    teleop_p95_ms=(100.0 + 10.0 * loss) * factor,
                    telemetry_delivery=max(0.0, 1.0 - 0.8 * loss / 100.0)
                    if profile == "tuned"
                    else max(0.0, 1.0 - loss / 100.0),
                )
            )
    for rate in (None, 4000, 2000, 1000, 800, 500):
        for profile, stall in (("baseline", 25.0), ("tuned", 5.0)):
            rows.append(
                make_row(
                    profile,
                    loss_pct=5.0,
                    rate_kbit=rate,
                    video_stall_pct=stall,
                )
            )
    return rows


def test_write_plots_creates_three_pngs(tmp_path: Path) -> None:
    paths = plots.write_plots(sweep_rows(), tmp_path)

    assert [path.name for path in paths] == [
        plots.TELEOP_PLOT,
        plots.VIDEO_PLOT,
        plots.TELEMETRY_PLOT,
    ]
    for path in paths:
        assert path.parent == tmp_path / "plots"
        assert path.read_bytes()[:8] == PNG_MAGIC
        assert path.stat().st_size > 1000


def test_write_plots_is_deterministic(tmp_path: Path) -> None:
    first = plots.write_plots(sweep_rows(), tmp_path / "a")
    second = plots.write_plots(sweep_rows(), tmp_path / "b")

    for left, right in zip(first, second, strict=True):
        assert left.read_bytes() == right.read_bytes(), left.name


def test_write_plots_with_empty_rows_still_writes(tmp_path: Path) -> None:
    paths = plots.write_plots([], tmp_path)

    for path in paths:
        assert path.exists()
        assert path.read_bytes()[:8] == PNG_MAGIC


def test_series_points_uses_median_and_min_max() -> None:
    rows = [
        make_row("tuned", loss_pct=5.0, teleop_p95_ms=10.0),
        make_row("tuned", loss_pct=5.0, teleop_p95_ms=30.0),
        make_row("tuned", loss_pct=5.0, teleop_p95_ms=20.0),
        make_row("baseline", loss_pct=5.0, teleop_p95_ms=40.0),
        make_row("tuned", loss_pct=10.0, teleop_p95_ms=50.0),
        make_row("tuned", loss_pct=10.0, teleop_p95_ms=60.0),
    ]

    points = plots.series_points(rows, lambda row: float(row["loss_pct"]), "teleop_p95_ms")

    assert points["tuned"]["x"] == [5.0, 10.0]
    assert points["tuned"]["median"] == [20.0, 55.0]
    assert points["tuned"]["low"] == [10.0, 50.0]
    assert points["tuned"]["high"] == [30.0, 60.0]
    assert points["baseline"]["median"] == [40.0]


def test_series_points_skips_nan_values() -> None:
    rows = [
        make_row("tuned", teleop_p95_ms=float("nan")),
        make_row("tuned", teleop_p95_ms=12.0),
    ]

    points = plots.series_points(rows, lambda row: 100.0, "teleop_p95_ms")

    assert points["tuned"]["median"] == [12.0]


def test_select_context_is_exact() -> None:
    rows = [
        make_row("tuned", delay_ms=100, rate_kbit=2000),
        make_row("tuned", delay_ms=50, rate_kbit=2000),
        make_row("tuned", delay_ms=100, rate_kbit=800),
        make_row("tuned", delay_ms=100, rate_kbit=None),
    ]

    selected = plots.select_context(rows, plots.LOSS_CONTEXT)

    assert len(selected) == 1
    assert selected[0]["delay_ms"] == 100
    assert selected[0]["rate_kbit"] == 2000


def test_rate_positions_places_unlimited_last() -> None:
    rows = [
        make_row("tuned", loss_pct=5.0, rate_kbit=800),
        make_row("tuned", loss_pct=5.0, rate_kbit=None),
        make_row("tuned", loss_pct=5.0, rate_kbit=2000),
    ]

    positions, ticks, labels = plots.rate_positions(rows)

    assert positions[None] == 4000.0
    assert positions[800] == 800.0
    assert ticks == [800.0, 2000.0, 4000.0]
    assert labels == ["800", "2000", "unlimited"]


def test_plot_helpers_accept_summary_rows(tmp_path: Path) -> None:
    from rover_link_harness.schemas import SummaryRow

    rows = [
        SummaryRow(
            condition_id="c03_l20_d100_r2000",
            profile="tuned",
            rep=1,
            loss_pct=20.0,
            loss_model="bernoulli",
            delay_ms=100,
            jitter_ms=0,
            rate_kbit=2000,
            rtt_p50_ms=200.0,
            teleop_p50_ms=100.0,
            teleop_p95_ms=250.0,
            teleop_delivery=1.0,
            telemetry_delivery=0.8,
            science_delivery=1.0,
            science_p95_ms=200.0,
            science_crc_fail=0,
            video_stall_pct=5.0,
            video_stalls_per_min=1.0,
            video_displayable_fps=14.0,
            video_bitrate_mean_kbps=2000.0,
            failsafe_trips=0,
            zenoh_reconnects=0,
            readback_ok=True,
            bag_ok=True,
            backend="netem",
            contended=False,
        )
    ]

    path = plots.plot_teleop_p95_vs_loss(rows, tmp_path / plots.TELEOP_PLOT)

    assert path.exists()
    assert path.read_bytes()[:8] == PNG_MAGIC


def test_variants_get_their_own_colours() -> None:
    names = ["tuned", "tuned:fec_on", "tuned:fec_off", "baseline"]
    colours = plots.profile_colors(names)
    assert colours["baseline"] == plots.PROFILE_COLORS["baseline"]
    assert colours["tuned"] == plots.PROFILE_COLORS["tuned"]
    assert len(set(colours.values())) == 4
    assert plots.profile_colors(reversed(names)) == colours


def test_bursty_loss_is_not_drawn_on_the_random_loss_curve() -> None:
    row = {"delay_ms": 100, "rate_kbit": 2000, "loss_pct": 10.1}
    rows = [row | {"loss_model": "gemodel"}, row | {"loss_model": "bernoulli"}]
    assert plots.select_context(rows, plots.LOSS_CONTEXT) == rows[1:]


def test_the_rate_axis_is_readable() -> None:
    """The caps double: evenly spaced only on a log axis, whose own ticks would
    print a second set of labels across ours."""
    fig, ax = plots._figure()
    rows = [make_row("tuned", loss_pct=5.0, rate_kbit=rate) for rate in (500, 1000, 2000)]
    plots._draw(
        ax,
        rows,
        lambda row: float(row["rate_kbit"]),
        "video_stall_pct",
        xlabel="x",
        ylabel="y",
        title="t",
        xticks=[500, 1000, 2000],
    )
    fig.canvas.draw()
    places = [ax.transData.transform((rate, 0))[0] for rate in (500, 1000, 2000)]
    assert places[1] - places[0] == pytest.approx(places[2] - places[1])
    labels = [tick.get_text() for tick in ax.get_xticklabels(which="both")]
    assert [text for text in labels if text] == ["500", "1000", "2000"]
    plots.plt.close(fig)
