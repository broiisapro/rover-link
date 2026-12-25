"""Cell summarisation for analyzed sweep results.

``analyze`` walks the sweep's cell layout (``<dir>/<condition_id>/<profile>/rep<NN>/``
with a ``done.marker``), summarises every cell into one ``summary.csv`` row in
the frozen column order via ``metrics.summarize_cell``, records the per-topic
MCAP counts in ``bags.json`` and a ``meta.json`` with the git SHAs, date,
backends, reps, run count (``run_count``, also kept as ``cell_count``),
unique condition count, worst load average and a ``docker stats`` summary.
Cells with two radios also get a row in ``summary_phase2.csv`` (see ``failover``).
The command also writes the tables of ``realism.analysis`` when there are cells of
a trace or scenario.
"""

from __future__ import annotations

import json
from datetime import UTC, datetime
from pathlib import Path
from typing import Any

import pandas as pd

from rover_link_harness.failover import (
    FAILOVER_COLUMNS,
    FAILOVER_FILE,
    FailoverRow,
    summarize_failover,
)
from rover_link_harness.metrics import (
    BAG_REQUIRED_TOPICS,
    bag_topic_counts,
    cell_settings,
    router_restarts,
    summarize_cell,
)
from rover_link_harness.plots import write_plots
from rover_link_harness.report import REPORT_FILE, render_report
from rover_link_harness.schemas import SUMMARY_COLUMNS, ConditionJson, SummaryRow

SUMMARY_FILE = "summary.csv"
BAGS_FILE = "bags.json"
META_FILE = "meta.json"
DONE_MARKER = "done.marker"


def find_cells(directory: Path) -> list[Path]:
    """Return the completed cells (``rep*/done.marker`` present) under a directory."""
    return sorted(marker.parent for marker in directory.glob(f"*/*/rep*/{DONE_MARKER}"))


def bag_report(cell_dir: Path) -> dict[str, dict]:
    """Per-side bag status and per-topic message counts for one cell."""
    report: dict[str, dict] = {}
    for side in ("rover", "base"):
        name = f"bag_{side}"
        try:
            counts = bag_topic_counts(cell_dir / name)
        except Exception as exc:
            report[name] = {"ok": False, "error": f"{type(exc).__name__}: {exc}"}
        else:
            report[name] = {"ok": True, "topics": counts}
    return report


def write_summary(path: Path, rows: list[SummaryRow]) -> None:
    frame = pd.DataFrame([row.model_dump() for row in rows], columns=list(SUMMARY_COLUMNS))
    frame.to_csv(path, index=False)


def write_failover(path: Path, rows: list[FailoverRow]) -> None:
    """The table about two radios, or none: an old one would describe other results."""
    path.unlink(missing_ok=True)
    if rows:
        frame = pd.DataFrame([row.model_dump() for row in rows], columns=list(FAILOVER_COLUMNS))
        frame.to_csv(path, index=False)


def build_meta(directory: Path, cells: list[Path], rows: list[SummaryRow]) -> dict[str, Any]:
    conditions: list[ConditionJson] = []
    loads: list[float] = []
    cpu_pcts: list[float] = []
    mem_mibs: list[float] = []
    containers: set[str] = set()

    for cell in cells:
        conditions.append(ConditionJson.model_validate_json((cell / "condition.json").read_text()))

        stats_path = cell / "host_stats.json"
        if not stats_path.exists():
            continue
        stats = json.loads(stats_path.read_text())
        if stats.get("load_avg_max") is not None:
            loads.append(float(stats["load_avg_max"]))
        for sample in stats.get("docker_stats", []):
            if sample.get("cpu_pct") is not None:
                cpu_pcts.append(float(sample["cpu_pct"]))
            if sample.get("mem_mib") is not None:
                mem_mibs.append(float(sample["mem_mib"]))
            if sample.get("name"):
                containers.add(sample["name"])

    settings: list[dict[str, Any]] = []
    for found in conditions:
        warmup_s = (found.t_warm_ns - found.t_start_ns) / 1e9
        measured = cell_settings(found, warmup_s, (found.t_end_ns - found.t_warm_ns) / 1e9)
        if measured not in settings:
            settings.append(measured)

    return {
        "date": datetime.now(UTC).isoformat(timespec="seconds"),
        "cell_count": len(cells),
        "run_count": len(cells),
        "condition_count": len({row.condition_id for row in rows}),
        "reps": max(row.rep for row in rows),
        "git_shas": sorted({found.git_sha for found in conditions}),
        "image_ids": sorted({found.image_id for found in conditions}),
        "backends": sorted({found.backend for found in conditions}),
        "seeds": sorted({found.seed for found in conditions}),
        # One entry per condition and profile, unless its repetitions differ.
        "settings": settings,
        "max_load_avg": max(loads) if loads else None,
        "router_restarts": {
            f"{row.condition_id}/{row.profile}#{row.rep}": count
            for cell, row in zip(cells, rows, strict=True)
            if (count := router_restarts(cell))
        },
        "docker_stats": {
            "max_cpu_pct": max(cpu_pcts) if cpu_pcts else None,
            "max_mem_mib": max(mem_mibs) if mem_mibs else None,
            "containers": sorted(containers),
        },
    }


def analyze(directory: Path) -> dict[str, Any]:
    cells = find_cells(directory)
    if not cells:
        raise ValueError(f"no completed cells under {directory}")

    rows: list[SummaryRow] = []
    bags_cells: list[dict[str, Any]] = []
    for cell in cells:
        row = summarize_cell(cell)
        rows.append(row)
        bags_cells.append(
            {
                "condition_id": row.condition_id,
                "profile": row.profile,
                "rep": row.rep,
                "bag_ok": row.bag_ok,
                "bags": bag_report(cell),
            }
        )

    # Written last. If this stops before, an old one must not describe the new table.
    (directory / META_FILE).unlink(missing_ok=True)
    write_summary(directory / SUMMARY_FILE, rows)
    two_radios = [
        cell for cell in cells if json.loads((cell / "condition.json").read_text()).get("networks")
    ]
    write_failover(directory / FAILOVER_FILE, [summarize_failover(cell) for cell in two_radios])
    (directory / BAGS_FILE).write_text(
        json.dumps({"required_topics": list(BAG_REQUIRED_TOPICS), "cells": bags_cells}, indent=2)
        + "\n"
    )
    plots = write_plots(rows, directory)
    meta = build_meta(directory, cells, rows)
    (directory / REPORT_FILE).write_text(render_report([row.model_dump() for row in rows], meta))
    (directory / META_FILE).write_text(json.dumps(meta, indent=2, sort_keys=True) + "\n")
    return {"cells": cells, "rows": rows, "meta": meta, "plots": plots}


def main(**options: object) -> int:
    directory = Path(str(options["directory"]))
    result = analyze(directory)
    if any((cell / "realism.json").is_file() for cell in find_cells(directory)):
        from rover_link_harness.realism import analysis as realism  # it builds on this module

        realism.analyze(directory)
    print(f"ANALYZE COMPLETE: {len(result['rows'])} cells -> {directory / SUMMARY_FILE}")
    return 0
