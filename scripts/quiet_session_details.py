"""What the rules of a quiet session need beyond summary.csv.

    uv run python scripts/quiet_session_details.py <results folder>

Reads every sweep in the folder and writes two tables to ``details/`` in it:

- ``cells.csv``: summary.csv of all sweeps, plus the load just before and the
  highest during the cell, the shares of video frames sent at 300 and at 400
  kbit/s or less with the median bitrate (a frame that was sent twice counts
  once), how often a router had to be restarted (at any time in the cell: such a
  cell says little about the setting), and how many science samples arrived.
  (``science_delivery`` is a share of what was sent, and some settings change
  how much is sent.)
- ``medians.csv``: one line per condition and setting, with the median of its
  repeats, and the lowest and highest. Contended repeats do not count, in any of
  the three: ``reps_counted`` says how many are left. When none is, all three say
  "none". A median is empty when one of the repeats that count has no number:
  leaving it out would hide the worst repeat.

It decides nothing.
"""

from __future__ import annotations

import json
import sys
from pathlib import Path

import pandas as pd
from rover_link_harness.metrics import _read_jsonl, profile_label

LOW_RATES_KBPS = (300, 400)  # where some video settings start to act
KEY = ["condition_id", "profile", "rep"]
# Text and yes/no columns, and settings of the condition: no median.
NOT_MEASURED = {"loss_pct", "loss_model", "delay_ms", "jitter_ms", "rate_kbit", "backend"}


def sent_between(rows: list[dict], lo: int, hi: int) -> list[dict]:
    return [row for row in rows if lo <= row["t_sent_ns"] <= hi]


def video_frames(path: Path) -> list[dict]:
    """Every frame once, as it was first sent: a second copy has a line of its own.

    The number of a frame is not enough to know it by. An encoder that restarts
    counts from 1 again, and thumbnails have numbers of their own. A copy also has
    the capture time of the first one.
    """
    frames: dict[tuple, dict] = {}
    for row in _read_jsonl(path):
        frames.setdefault((row.get("stream"), row["frame_seq"], row["t_capture_ns"]), row)
    return list(frames.values())


def router_restarts(folder: Path) -> int:
    return sum(
        event["event"] == "router_restarted"
        for side in ("rover", "base")
        for event in _read_jsonl(folder / side / "zenoh_events.jsonl")
    )


def cell_details(folder: Path) -> dict:
    condition = json.loads((folder / "condition.json").read_text())
    stats = json.loads((folder / "host_stats.json").read_text())
    window = condition["t_warm_ns"], condition["t_end_ns"]
    frames = sent_between(video_frames(folder / "rover" / "video_tx.jsonl"), *window)
    rates = pd.Series([row["bitrate_kbps"] for row in frames], dtype=float)
    samples = sent_between(_read_jsonl(folder / "base" / "science_rx.jsonl"), *window)
    science = {row["seq"] for row in samples}
    loads = stats["load_avg_samples"]
    return {
        "condition_id": condition["condition_id"],
        "profile": profile_label(condition["profile"], condition.get("variant")),
        "rep": condition["rep"],
        "load_before": loads[0] if loads else None,
        "load_max": stats["load_avg_max"],
        "video_median_kbps": rates.median(),
        **{
            f"video_low_{limit}_pct": round(100 * (rates <= limit).mean(), 1)
            for limit in LOW_RATES_KBPS
        },
        "router_restarts": router_restarts(folder),
        "science_arrived": len(science),
    }


def medians(cells: pd.DataFrame) -> pd.DataFrame:
    rows = []
    for (block, condition, profile), group in cells.groupby(
        ["block", "condition_id", "profile"], sort=False
    ):
        row = {"block": block, "condition_id": condition, "profile": profile, "reps": len(group)}
        contended = group["contended"].astype(bool)
        counted = group[~contended]
        row |= {"contended": int(contended.sum()), "reps_counted": len(counted)}
        for column in group.columns:
            values = counted[column]
            if column in {"rep", *NOT_MEASURED} or not pd.api.types.is_numeric_dtype(cells[column]):
                continue
            if pd.api.types.is_bool_dtype(cells[column]):
                continue
            numbers = values.median(skipna=False), values.min(), values.max()
            if counted.empty:
                numbers = ("none",) * 3
            row[column], row[f"{column}_min"], row[f"{column}_max"] = numbers
        rows.append(row)
    return pd.DataFrame(rows)


def main(argv: list[str]) -> None:
    root = Path(argv[0])
    tables = []
    for summary in sorted(root.glob("*/summary.csv")):
        extra = [cell_details(path.parent) for path in summary.parent.glob("*/*/*/condition.json")]
        table = pd.read_csv(summary).merge(
            pd.DataFrame(extra), on=KEY, how="left", validate="one_to_one"
        )
        table.insert(0, "block", summary.parent.name)
        tables.append(table)
    if not tables:
        raise SystemExit(f"no results in {root}")
    cells = pd.concat(tables, ignore_index=True)
    out = root / "details"
    out.mkdir(exist_ok=True)
    cells.to_csv(out / "cells.csv", index=False)
    medians(cells).to_csv(out / "medians.csv", index=False)
    print(f"{len(cells)} cells -> {out / 'cells.csv'} and medians.csv")


if __name__ == "__main__":
    main(sys.argv[1:])
