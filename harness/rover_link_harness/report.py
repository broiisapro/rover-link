"""Markdown report and resume line for analyzed sweep results.

``report.md`` contains the full summary table, states the backend, the
netem-seeding limitation and that every result is emulated. ``--resume-line``
prints the resume line filled from fixed definitions: X is the tuned ``teleop_p95_ms``
median at ``l20_d100_r2000``, B the baseline median there, Y is
``100 * (1 - tuned / baseline)`` of ``video_stall_pct`` at ``l5_d100_r800``
(integers, rounded half up), and Z is ``failsafe_ms`` from ``bypass.json``
when the file is present. A contended row, or a NaN on the tuned side, refuses
the line with an error. A baseline teleop NaN is accepted only when the
baseline delivery is below :data:`UNDELIVERABLE_DELIVERY`; the
stock clause then reads ``stock: under 5% delivered`` instead of a number.
"""

from __future__ import annotations

import json
import math
from pathlib import Path
from statistics import median
from typing import Any

import pandas as pd

from rover_link_harness.schemas import SUMMARY_COLUMNS

REPORT_FILE = "report.md"
COUNT_KEYS: tuple[str, ...] = ("run_count", "condition_count", "reps")
BYPASS_FILE = "bypass.json"
TELEOP_CONDITION = "l20_d100_r2000"
VIDEO_CONDITION = "l5_d100_r800"
UNDELIVERABLE_DELIVERY = 0.05
DELIVERY_FOR_METRIC = {"teleop_p95_ms": "teleop_delivery"}

EMULATION_NOTE = (
    "Every result in this report is emulated: the rover and base are two "
    "containers on one machine and the radio is a Linux traffic-shaping "
    "emulation. There is no rover, radio or camera hardware."
)
SEEDING_NOTE = (
    "netem's randomness cannot be seeded, so each cell is repeated and the "
    "figures in summary.csv report one row per repetition; the plots use the "
    "median with the min-max range over repetitions."
)


def read_summary(directory: Path) -> list[dict[str, Any]]:
    path = directory / "summary.csv"
    if not path.exists():
        raise ValueError(f"{path} not found")
    return pd.read_csv(path).to_dict("records")


def read_bypass(directory: Path) -> dict[str, Any] | None:
    path = directory / BYPASS_FILE
    if not path.exists():
        return None
    return json.loads(path.read_text())


def read_meta(directory: Path) -> dict[str, Any] | None:
    path = directory / "meta.json"
    if not path.exists():
        return None
    return json.loads(path.read_text())


def meta_count(meta: dict[str, Any] | None, key: str) -> int:
    """One of the :data:`COUNT_KEYS` of ``meta.json``; missing is an error, not a guess."""
    value = (meta or {}).get(key)
    if value is None:
        raise ValueError(f"meta.json has no {key}")
    return int(value)


def _is_nan(value: Any) -> bool:
    if value is None or isinstance(value, bool):
        return value is None
    try:
        return math.isnan(float(value))
    except (TypeError, ValueError):
        return False


def _format(value: Any, column: str) -> str:
    if _is_nan(value):
        return "nan"
    if isinstance(value, bool):
        return str(value)
    if column in ("loss_pct", "teleop_delivery", "telemetry_delivery", "science_delivery"):
        return f"{float(value):.4g}"
    if isinstance(value, float):
        return f"{value:.4g}"
    return str(value)


def _backends(rows: list[dict[str, Any]]) -> list[str]:
    return sorted({str(row["backend"]) for row in rows if row.get("backend")})


def render_report(rows: list[dict[str, Any]], meta: dict[str, Any] | None = None) -> str:
    backends = _backends(rows)
    lines = [
        "# Rover Link — sweep report",
        "",
        EMULATION_NOTE,
        "",
        f"Backend(s): {', '.join(backends) if backends else 'unknown'}.",
    ]
    if meta is not None and all(meta.get(key) is not None for key in COUNT_KEYS):
        lines += [
            "",
            f"Runs: {meta['run_count']}; conditions: {meta['condition_count']}; "
            f"repetitions per profile and condition: {meta['reps']}.",
        ]
    restarts = (meta or {}).get("router_restarts")
    if restarts is not None:
        where = ", ".join(f"{cell} ({count})" for cell, count in sorted(restarts.items()))
        total = f"{sum(restarts.values())}, in {where}" if restarts else "none"
        lines += [
            "",
            f"Router restarts: {total}. The tuned profiles start a router again when it has "
            "lost track of the other side, which stops all traffic for a second or two. "
            "The baseline has nothing like it.",
        ]
    lines += [
        "",
        SEEDING_NOTE,
    ]
    lines += ["", "## Summary", ""]
    header = "| " + " | ".join(SUMMARY_COLUMNS) + " |"
    divider = "|" + "|".join(["---"] * len(SUMMARY_COLUMNS)) + "|"
    lines.append(header)
    lines.append(divider)
    for row in rows:
        cells = [_format(row.get(column), column) for column in SUMMARY_COLUMNS]
        lines.append("| " + " | ".join(cells) + " |")
    lines.append("")
    return "\n".join(lines)


def round_half_up(value: float) -> int:
    return math.floor(value + 0.5)


def _select(rows: list[dict[str, Any]], suffix: str, profile: str) -> list[dict[str, Any]]:
    return [
        row
        for row in rows
        if (str(row.get("condition_id")) == suffix or str(row.get("condition_id")).endswith(suffix))
        and str(row.get("profile")) == profile
    ]


def _aggregate(
    rows: list[dict[str, Any]],
    suffix: str,
    profile: str,
    column: str,
    *,
    undeliverable_ok: bool = False,
) -> float | None:
    selected = _select(rows, suffix, profile)
    if not selected:
        raise ValueError(f"no {profile} rows for condition *{suffix} in summary.csv")
    values = [float(row[column]) for row in selected]
    contended = [row for row in selected if bool(row.get("contended"))]
    if contended:
        labels = ", ".join(
            f"{row['condition_id']}/{row['profile']}#{row['rep']}" for row in contended
        )
        raise ValueError(f"resume line refuses contended data: {labels}")
    if any(math.isnan(value) for value in values):
        if undeliverable_ok and _is_undeliverable(selected, column):
            return None
        raise ValueError(f"resume line refuses NaN in {column} for condition *{suffix} ({profile})")
    return float(median(values))


def _is_undeliverable(rows: list[dict[str, Any]], column: str) -> bool:
    """True when a NaN metric is explained by delivery below 0.05."""
    delivery_column = DELIVERY_FOR_METRIC.get(column)
    if delivery_column is None:
        return False
    deliveries = [float(row[delivery_column]) for row in rows]
    if any(math.isnan(value) for value in deliveries):
        return False
    return float(median(deliveries)) < UNDELIVERABLE_DELIVERY


def render_resume_line(rows: list[dict[str, Any]], bypass: dict[str, Any] | None) -> str:
    tuned_teleop = _aggregate(rows, TELEOP_CONDITION, "tuned", "teleop_p95_ms")
    baseline_teleop = _aggregate(
        rows, TELEOP_CONDITION, "baseline", "teleop_p95_ms", undeliverable_ok=True
    )
    tuned_stall = _aggregate(rows, VIDEO_CONDITION, "tuned", "video_stall_pct")
    baseline_stall = _aggregate(rows, VIDEO_CONDITION, "baseline", "video_stall_pct")
    if baseline_stall == 0:
        raise ValueError("resume line cannot compute the stall reduction: baseline stall is 0")

    teleop_ms = round_half_up(tuned_teleop)
    stock = (
        "stock: under 5% delivered"
        if baseline_teleop is None
        else f"stock {round_half_up(baseline_teleop)} ms"
    )
    stall_cut = round_half_up(100.0 * (1.0 - tuned_stall / baseline_stall))

    line = (
        f"Rover Link — teleop p95 {teleop_ms} ms at 20% loss ({stock}); "
        f"video stalls cut {stall_cut}% under an 800 kbit/s cap"
    )
    if bypass and bypass.get("passed") is False:
        raise ValueError("resume line refuses a failed blackout check (bypass.json)")
    failsafe_ms = bypass.get("failsafe_ms") if bypass else None
    if failsafe_ms is not None:
        line += f"; failsafe {round_half_up(float(failsafe_ms))} ms"
    return line


def main(**options: object) -> int:
    directory = Path(str(options["directory"]))
    rows = read_summary(directory)
    bypass = read_bypass(directory)
    meta = read_meta(directory)
    (directory / REPORT_FILE).write_text(render_report(rows, meta))
    if bool(options.get("resume_line")):
        print(render_resume_line(rows, bypass))
    return 0
