"""Does the static sweep predict what happens on a link that keeps changing?

``rover-link report DIR --compare STATIC`` writes ``report.md`` and
``plots/static_vs_trace.png`` into ``DIR``. For every ten seconds of a run the
nearest condition of the static sweep is looked up; what was measured there is
the prediction (see ``predictor``). Both sides are medians over the repetitions.

The errors are reported and not judged. They are given for all windows and for
those without an outage, because the static sweep has no condition like an
outage. Sweeps at other scaling ranges get the same numbers, over the traces
that were played at every range, so that the ranges can be compared.
"""

from __future__ import annotations

import math
from collections.abc import Iterable, Sequence
from dataclasses import dataclass
from pathlib import Path

import matplotlib

matplotlib.use("Agg")

import matplotlib.pyplot as plt  # noqa: E402
from matplotlib.ticker import LogLocator, NullFormatter, StrMethodFormatter  # noqa: E402

from rover_link_harness.plots import (  # noqa: E402
    PLOTS_DIR,
    PROFILE_MARKERS,
    profile_colors,
)
from rover_link_harness.realism.analysis import load  # noqa: E402
from rover_link_harness.realism.gates import at_range, missing_runs  # noqa: E402
from rover_link_harness.realism.predictor import (  # noqa: E402
    Metrics,
    Window,
    load_static,
    mean_error,
    median,
    nearest,
)
from rover_link_harness.realism.sweep import PLAN_FILE, Scaling, read_plan  # noqa: E402
from rover_link_harness.report import EMULATION_NOTE, REPORT_FILE, SEEDING_NOTE  # noqa: E402

HEADING = "## Static sweep vs trace-driven"
PLOT_FILE = "static_vs_trace.png"
MAIN_RANGE = (Scaling().min_kbit, Scaling().max_kbit)

# What the links of a report are: in its text, and in the caption of the plot.
SOURCES = {
    "recorded": (
        "The recorded traces come from phone networks and are rescaled; they are not rover radios.",
        "phone-network traces, rescaled",
    ),
    "synthetic": (
        "The synthetic traces are generated from a fixed seed and are recordings of nothing.",
        "generated traces",
    ),
    "scenario": ("The scenarios are textbook channel models.", "channel models"),
}

Range = tuple[int, int]


@dataclass(frozen=True)
class Pair:
    """One window of a trace: what the static sweep predicts and what was measured."""

    condition_id: str
    profile: str
    window: Window
    static_id: str
    predicted: Metrics
    observed: Metrics


def _sources(rows: Iterable[dict]) -> list[tuple[str, str]]:
    modes = {row["mobility_mode"] for row in rows}
    kinds = {mode if mode in SOURCES else "recorded" for mode in modes}
    return [SOURCES[kind] for kind in SOURCES if kind in kinds]


def source_note(rows: Iterable[dict]) -> str:
    return " ".join(
        [
            *(sentence for sentence, _ in _sources(rows)),
            "The numbers say how much a changing link differs from a fixed one, "
            "not how a rover's radio behaves.",
        ]
    )


def plot_note(rows: Iterable[dict]) -> str:
    return "; ".join(["One point per ten seconds", *(short for _, short in _sources(rows))])


def _groups(rows: Iterable[dict], *columns: str) -> dict[tuple, list[dict]]:
    found: dict[tuple, list[dict]] = {}
    for row in rows:
        found.setdefault(tuple(row[column] for column in columns), []).append(row)
    return dict(sorted(found.items()))


def pair_up(windows: Sequence[dict], compare: Path | str) -> list[Pair]:
    """Predict every window, with the static sweep of the same profile."""
    static = {
        profile: load_static(compare, profile)
        for profile in sorted({w["profile"] for w in windows})
    }
    pairs = []
    for (name, profile, _), rows in _groups(windows, "condition_id", "profile", "start_ms").items():
        window = Window(**{field: rows[0][field] for field in Window.__dataclass_fields__})
        condition = nearest(window, static[profile])
        observed = Metrics(
            teleop_p95_ms=median(row["teleop_p95_ms"] for row in rows),
            video_stall_pct=median(row["video_stall_pct"] for row in rows),
        )
        pairs.append(
            Pair(name, profile, window, condition.condition_id, condition.metrics, observed)
        )
    return pairs


def _number(value: float, digits: int = 0) -> str:
    return "–" if math.isnan(value) else f"{value:.{digits}f}"


def _table(header: Sequence[str], rows: Iterable[Sequence[str]]) -> list[str]:
    lines = [header, ["---"] * len(header), *rows]
    return ["| " + " | ".join(line) + " |" for line in lines] + [""]


def _error_table(pairs: Sequence[Pair]) -> list[str]:
    rows = []
    for profile in sorted({pair.profile for pair in pairs}):
        mine = [pair for pair in pairs if pair.profile == profile]
        for label, some in (
            ("all", mine),
            ("without an outage", [pair for pair in mine if pair.window.outage_share == 0]),
        ):
            error = mean_error([(pair.predicted, pair.observed) for pair in some])
            rows.append(
                (
                    profile,
                    label,
                    str(error.windows),
                    f"{_number(error.teleop_p95_mape_pct)} ({error.teleop_p95_scored})",
                    f"{_number(error.video_stall_mape_pct)} ({error.video_stall_scored})",
                    f"{_number(error.video_stall_mae_points, 1)} ({error.video_stall_compared})",
                )
            )
    header = (
        "profile",
        "windows",
        "number",
        "teleop p95 MAPE % (of)",
        "video stall MAPE % (of)",
        "video stall, mean difference in points (of)",
    )
    return _table(header, rows)


def _trace_table(rows: Sequence[dict], pairs: Sequence[Pair]) -> list[str]:
    lines = []
    for (name, profile), reps in _groups(rows, "condition_id", "profile").items():
        mine = [p for p in pairs if (p.condition_id, p.profile) == (name, profile)]
        error = mean_error([(pair.predicted, pair.observed) for pair in mine])

        def middle(column: str, digits: int = 0, reps: list[dict] = reps) -> str:
            return _number(median(row[column] for row in reps), digits)

        lines.append(
            (
                name,
                reps[0]["mobility_mode"],
                profile,
                str(len(reps)),
                _number(reps[0]["loss_pct"], 1),
                _number(reps[0]["rate_kbit"]),
                reps[0]["outage_windows"] or "none",
                middle("teleop_p95_ms"),
                middle("teleop_delivery", 3),
                middle("telemetry_delivery", 3),
                middle("science_delivery", 3),
                middle("video_stall_pct", 1),
                _number(error.teleop_p95_mape_pct),
                _number(error.video_stall_mae_points, 1),
            )
        )
    header = (
        "trace_id or scenario",
        "mobility_mode",
        "profile",
        "reps",
        "mean loss %",
        "mean rate kbit/s",
        "outages s",
        "teleop p95 ms",
        "teleop delivery",
        "telemetry delivery",
        "science delivery",
        "video stall %",
        "teleop p95 MAPE %",
        "stall, difference in points",
    )
    return _table(header, lines)


def _ranges(rows: Sequence[dict]) -> list[Range]:
    """The scaling ranges in the results, the usual one first."""
    found = {
        (int(r["min_kbit"]), int(r["max_kbit"])) for r in rows if r["mobility_mode"] != "scenario"
    }
    return sorted(found, key=lambda limits: (limits != MAIN_RANGE, limits))


def _traces_at(rows: Sequence[dict], limits: Range) -> list[dict]:
    return [row for row in at_range(rows, limits) if row["mobility_mode"] != "scenario"]


def _range_section(rows: Sequence[dict], pairs: Sequence[Pair]) -> list[str]:
    lines = ["### Other scaling ranges", ""]
    ranges = _ranges(rows)
    if len(ranges) < 2:
        return [*lines, "Not measured: the results have one range only.", ""]
    played = [{row["trace_id"] for row in _traces_at(rows, limits)} for limits in ranges]
    common = set.intersection(*played)
    if not common:
        return [*lines, "Not comparable: no trace was played at every range.", ""]
    lines += [f"The same traces at every range: {', '.join(sorted(common))}.", ""]
    for limits in ranges:
        mine = [row for row in _traces_at(rows, limits) if row["trace_id"] in common]
        names = {row["condition_id"] for row in mine}
        some = [pair for pair in pairs if pair.condition_id in names]
        lines += [f"#### {limits[0]} to {limits[1]} kbit/s", ""]
        lines += [*_error_table(some), *_trace_table(mine, some)]
    return lines


def _unusable(rows: Sequence[dict]) -> list[str]:
    return [
        f"{row['condition_id']} {row['profile']} rep{row['rep']:02d}"
        for row in rows
        if row["contended"]
        or not (row["player_ok"] and row["readback_ok"])
        or math.isnan(row["video_stall_pct"])
    ]


def plot(pairs: Sequence[Pair], path: Path, note: str) -> None:
    """Predicted against measured, a point per window; on the line they agree."""
    fig, axes = plt.subplots(1, 2, figsize=(9.6, 4.4), dpi=100)
    colors = profile_colors(pair.profile for pair in pairs)
    left_out = 0
    for ax, field, title in (
        (axes[0], "teleop_p95_ms", "Teleop p95 (ms)"),
        (axes[1], "video_stall_pct", "Video stall (%)"),
    ):
        shown = []
        for profile, color in colors.items():
            for outage in (False, True):
                points = [
                    (getattr(pair.predicted, field), getattr(pair.observed, field))
                    for pair in pairs
                    if pair.profile == profile and (pair.window.outage_share > 0) == outage
                ]
                finite = [p for p in points if not any(math.isnan(value) for value in p)]
                left_out += len(points) - len(finite)
                shown += finite
                if finite:
                    ax.scatter(
                        *zip(*finite, strict=True),
                        s=26,
                        marker=PROFILE_MARKERS.get(profile, "^"),
                        facecolors="none" if outage else color,
                        edgecolors=color,
                        alpha=0.7,
                        label=f"{profile}, outage" if outage else profile,
                    )
        if field == "teleop_p95_ms":
            ax.set_xscale("log")
            ax.set_yscale("log")
            for axis in (ax.xaxis, ax.yaxis):
                axis.set_major_locator(LogLocator(subs=(1, 2, 5)))
                axis.set_major_formatter(StrMethodFormatter("{x:g}"))
                axis.set_minor_formatter(NullFormatter())
        if shown:
            ends = (min(map(min, shown)), max(map(max, shown)))
            ax.plot(ends, ends, color="0.5", linewidth=1, linestyle="--", zorder=0)
        ax.set_xlabel("Predicted from the static sweep")
        ax.set_ylabel("Measured on the changing link")
        ax.set_title(title)
        ax.grid(True, alpha=0.3)
    if left_out:
        note += f"; {left_out} without a number on one side are not shown"
    fig.suptitle(note, fontsize=9)
    entries = {}
    for ax in axes:
        entries |= {
            label: mark for mark, label in zip(*ax.get_legend_handles_labels(), strict=True)
        }
    if entries:
        fig.legend(entries.values(), entries.keys(), loc="lower center", ncols=4, fontsize=8)
    fig.tight_layout(rect=(0, 0.05, 1, 1))
    path.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(path)
    plt.close(fig)


def render(rows: Sequence[dict], pairs: Sequence[Pair], missing: Sequence[str] = ()) -> str:
    main_rows = at_range(rows, MAIN_RANGE)
    names = {row["condition_id"] for row in main_rows}
    main_pairs = [pair for pair in pairs if pair.condition_id in names]
    lines = ["# Rover Link: traces and scenarios", "", EMULATION_NOTE, "", source_note(rows), ""]
    lines += [SEEDING_NOTE.split(";")[0] + "; the tables show medians.", ""]
    unusable = _unusable(rows)
    if unusable:
        lines += [
            f"**Do not quote these numbers.** {len(unusable)} runs were on a busy machine, off "
            f"their schedule, without confirmed settings or without a log of the video: "
            f"{', '.join(unusable)}.",
            "",
        ]
    if missing:
        lines += [f"**{len(missing)} planned runs are missing:** {', '.join(missing)}.", ""]
    lines += [
        HEADING,
        "",
        "Every ten seconds of a run are predicted from the nearest condition of the static "
        "sweep. MAPE is the mean of the error relative to what was measured; in brackets, how "
        "many windows have one. A window has none when under 5 % of the commands arrived, or for "
        "video when it stalled for under 1 % of it. The difference in points covers every window "
        "with a log of the video.",
        "",
    ]
    lines += [
        f"Traces rescaled to {MAIN_RANGE[0]} to {MAIN_RANGE[1]} kbit/s, and the scenarios:",
        "",
        *_error_table(main_pairs),
        f"![Predicted and measured]({PLOTS_DIR}/{PLOT_FILE})",
        "",
        "### Each trace and scenario",
        "",
        *_trace_table(main_rows, main_pairs),
    ]
    return "\n".join([*lines, *_range_section(rows, pairs)])


def main(*, dir: str, compare: str) -> int:
    directory = Path(dir)
    rows, windows = load(directory)
    main_rows = at_range(rows, MAIN_RANGE)
    names = {row["condition_id"] for row in main_rows}
    if not names:
        raise ValueError(f"no results at {MAIN_RANGE[0]} to {MAIN_RANGE[1]} kbit/s in {directory}")
    pairs = pair_up(windows, compare)
    # Published results come without the plan.
    planned = read_plan(directory) if (directory / PLAN_FILE).is_file() else []
    missing = missing_runs(planned, rows)
    shown = [pair for pair in pairs if pair.condition_id in names]
    plot(shown, directory / PLOTS_DIR / PLOT_FILE, plot_note(main_rows))
    (directory / REPORT_FILE).write_text(render(rows, pairs, missing), encoding="utf-8")
    print(f"report: {directory / REPORT_FILE}")
    return 0
