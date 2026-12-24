"""Plot generation for analyzed sweep results.

Baseline and tuned share one axes per figure with fixed colours, the median is
marked and the min-max range over reps is drawn as an error bar. Output is
deterministic for a given set of rows: ``Agg`` backend, no timestamps, fixed
figure size and DPI. The measurement context of each figure is fixed so the
sweeps stay comparable:

- teleop p95 and telemetry delivery are plotted against loss at 100 ms delay
  and a 2000 kbit/s cap, for random (Bernoulli) loss only;
- video stall is plotted against the rate cap at 5% loss and 100 ms delay, with
  uncapped cells drawn at the ``unlimited`` position.

A row contributes to a figure only when its condition columns match exactly.
"""

from __future__ import annotations

import math
from collections.abc import Iterable
from pathlib import Path
from typing import Any

import matplotlib

matplotlib.use("Agg")

import matplotlib.pyplot as plt  # noqa: E402

from rover_link_harness.schemas import SummaryRow  # noqa: E402

PROFILE_COLORS = {"baseline": "#d62728", "tuned": "#1f77b4"}
PROFILE_MARKERS = {"baseline": "s", "tuned": "o"}
VARIANT_COLORS = ("#2ca02c", "#9467bd", "#ff7f0e", "#17becf", "#8c564b", "#e377c2")

# Bursty loss is another kind of link: at the same average it is not a point on
# the random-loss curve.
LOSS_CONTEXT = {"delay_ms": 100, "rate_kbit": 2000, "loss_model": "bernoulli"}
RATE_CONTEXT = {"delay_ms": 100, "loss_pct": 5.0}

PLOTS_DIR = "plots"
TELEOP_PLOT = "teleop_p95_vs_loss.png"
VIDEO_PLOT = "video_stall_vs_rate.png"
TELEMETRY_PLOT = "telemetry_delivery_vs_loss.png"


def _as_dicts(rows: list[dict[str, Any]] | list[SummaryRow]) -> list[dict[str, Any]]:
    return [row.model_dump() if isinstance(row, SummaryRow) else dict(row) for row in rows]


def _finite(value: Any) -> bool:
    if value is None or isinstance(value, bool):
        return False
    try:
        return math.isfinite(float(value))
    except (TypeError, ValueError):
        return False


def select_context(rows: list[dict[str, Any]], context: dict[str, Any]) -> list[dict[str, Any]]:
    """Return the rows whose condition columns equal the fixed plot context."""
    selected = []
    for row in rows:
        if all(row.get(column) == value for column, value in context.items()):
            selected.append(row)
    return selected


def rate_positions(rows: list[dict[str, Any]]) -> tuple[dict[Any, float], list[float], list[str]]:
    """Map ``rate_kbit`` (``None`` = unlimited) to x positions and axis ticks."""
    finite_rates = sorted(
        {float(row["rate_kbit"]) for row in rows if _finite(row.get("rate_kbit"))}
    )
    positions: dict[Any, float] = {rate: rate for rate in finite_rates}
    ticks = [float(rate) for rate in finite_rates]
    labels = [f"{rate:g}" for rate in finite_rates]

    if any(row.get("rate_kbit") is None for row in rows):
        unlimited_x = (max(finite_rates) * 2.0) if finite_rates else 1.0
        positions[None] = unlimited_x
        ticks.append(unlimited_x)
        labels.append("unlimited")

    return positions, ticks, labels


def series_points(
    rows: list[dict[str, Any]], x_of, y_column: str
) -> dict[str, dict[str, list[float]]]:
    """Group rows by profile and x into median/min/max of ``y_column``."""
    grouped: dict[tuple[str, float], list[float]] = {}
    for row in rows:
        if not _finite(row.get(y_column)):
            continue
        key = (str(row["profile"]), x_of(row))
        grouped.setdefault(key, []).append(float(row[y_column]))

    by_profile: dict[str, dict[str, list[float]]] = {}
    for (profile, x), values in sorted(grouped.items()):
        values = sorted(values)
        mid = len(values) // 2
        median = values[mid] if len(values) % 2 else (values[mid - 1] + values[mid]) / 2.0
        bucket = by_profile.setdefault(profile, {"x": [], "median": [], "low": [], "high": []})
        bucket["x"].append(x)
        bucket["median"].append(median)
        bucket["low"].append(values[0])
        bucket["high"].append(values[-1])
    return by_profile


def profile_colors(profiles: Iterable[str]) -> dict[str, str]:
    """Fixed colours for the profiles; variants share a palette in name order."""
    names = sorted(set(profiles))
    variants = [name for name in names if name not in PROFILE_COLORS]
    colors = {name: PROFILE_COLORS[name] for name in names if name in PROFILE_COLORS}
    for index, name in enumerate(variants):
        colors[name] = VARIANT_COLORS[index % len(VARIANT_COLORS)]
    return colors


def _draw(
    ax,
    rows: list[dict[str, Any]],
    x_of,
    y_column: str,
    *,
    xlabel: str,
    ylabel: str,
    title: str,
    xticks: list[float] | None = None,
    xticklabels: list[str] | None = None,
) -> None:
    series = series_points(rows, x_of, y_column)
    colors = profile_colors(series)
    for profile, points in series.items():
        color = colors[profile]
        marker = PROFILE_MARKERS.get(profile, "^")
        error = [
            [median - low for median, low in zip(points["median"], points["low"], strict=False)],
            [high - median for median, high in zip(points["median"], points["high"], strict=False)],
        ]
        ax.errorbar(
            points["x"],
            points["median"],
            yerr=error,
            color=color,
            marker=marker,
            markersize=6,
            linewidth=1.5,
            capsize=3,
            label=profile,
        )
    if xticks:
        # The caps double from step to step, so even spacing needs a log axis.
        ax.set_xscale("log")
        ax.set_xticks(xticks)
        ax.set_xticklabels(xticklabels if xticklabels is not None else [f"{x:g}" for x in xticks])
        ax.minorticks_off()
    ax.set_xlabel(xlabel)
    ax.set_ylabel(ylabel)
    ax.set_title(title)
    ax.grid(True, alpha=0.3)
    if ax.get_legend_handles_labels()[0]:
        ax.legend()


def _figure() -> tuple[Any, Any]:
    return plt.subplots(figsize=(6.4, 4.0), dpi=100)


def plot_teleop_p95_vs_loss(rows: list[SummaryRow] | list[dict], path: Path) -> Path:
    selected = select_context(_as_dicts(rows), LOSS_CONTEXT)
    fig, ax = _figure()
    _draw(
        ax,
        selected,
        lambda row: float(row["loss_pct"]),
        "teleop_p95_ms",
        xlabel="Loss (%)",
        ylabel="Teleop p95 (ms)",
        title="Teleop p95 vs loss (100 ms delay, 2000 kbit/s cap)",
    )
    fig.savefig(path, bbox_inches="tight")
    plt.close(fig)
    return path


def plot_telemetry_delivery_vs_loss(rows: list[SummaryRow] | list[dict], path: Path) -> Path:
    selected = select_context(_as_dicts(rows), LOSS_CONTEXT)
    fig, ax = _figure()
    _draw(
        ax,
        selected,
        lambda row: float(row["loss_pct"]),
        "telemetry_delivery",
        xlabel="Loss (%)",
        ylabel="Telemetry delivery (fraction)",
        title="Telemetry delivery vs loss (100 ms delay, 2000 kbit/s cap)",
    )
    fig.savefig(path, bbox_inches="tight")
    plt.close(fig)
    return path


def plot_video_stall_vs_rate(rows: list[SummaryRow] | list[dict], path: Path) -> Path:
    selected = select_context(_as_dicts(rows), RATE_CONTEXT)
    positions, ticks, labels = rate_positions(selected)
    fig, ax = _figure()
    _draw(
        ax,
        selected,
        lambda row: positions[row.get("rate_kbit")],
        "video_stall_pct",
        xlabel="Rate cap (kbit/s)",
        ylabel="Video stall (%)",
        title="Video stall vs rate cap (5% loss, 100 ms delay)",
        xticks=ticks,
        xticklabels=labels,
    )
    fig.savefig(path, bbox_inches="tight")
    plt.close(fig)
    return path


def write_plots(rows: list[SummaryRow] | list[dict], directory: Path) -> list[Path]:
    """Write the three comparison figures under ``directory/plots``."""
    plots_dir = directory / PLOTS_DIR
    plots_dir.mkdir(parents=True, exist_ok=True)
    return [
        plot_teleop_p95_vs_loss(rows, plots_dir / TELEOP_PLOT),
        plot_video_stall_vs_rate(rows, plots_dir / VIDEO_PLOT),
        plot_telemetry_delivery_vs_loss(rows, plots_dir / TELEMETRY_PLOT),
    ]
