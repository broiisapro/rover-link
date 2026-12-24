"""Read traces from Raca et al., "Beyond Throughput" (4G, CC BY 4.0).

The files have about one row a second, not exactly one: many rows are two
seconds apart, a few share a second, and trains leave longer gaps. Time comes
from the timestamps, never from the row number. Rows in the same second are
averaged, and a second without a row repeats the one before it (``held``). A gap
of more than ``MAX_GAP_S`` is refused, because repeating one value for that long
would be made up.

``DL_bitrate`` and ``UL_bitrate`` are in kbit/s. A ``-`` is a value the phone
didn't report, for example the SNR outside LTE, and becomes NaN.

The rates are what a download got, not what the link could carry. A second at
zero can be a lost link or a pause between downloads, and the files don't tell
the two apart. Their ``State`` column is ``I`` in 72 of the 419 such seconds of
the committed samples and ``D`` in the others. The dataset's page doesn't say
what that means, so it isn't used, and every second at zero counts as an outage.

The mobility mode isn't in the file: the dataset has a folder for each mode, so
the caller passes it in from the manifest.
"""

from __future__ import annotations

import csv
import math
from dataclasses import dataclass
from datetime import datetime
from pathlib import Path

import numpy as np

STEP_MS = 1000
TIME_FORMAT = "%Y.%m.%d_%H.%M.%S"
RATES = ("DL_bitrate", "UL_bitrate")
SIGNALS = ("RSRP", "RSRQ", "SNR")
MAX_GAP_S = 30


@dataclass(frozen=True)
class LinkSeries:
    """One value per second for each array."""

    dl_kbps: np.ndarray
    ul_kbps: np.ndarray
    rsrp_dbm: np.ndarray
    rsrq_db: np.ndarray
    snr_db: np.ndarray
    held: np.ndarray
    mobility: str
    step_ms: int = STEP_MS


def _value(row: dict, column: str, where: str) -> float:
    text = (row[column] or "").strip()
    if column in SIGNALS and text in ("", "-"):
        return math.nan
    try:
        value = float(text)
    except ValueError:
        value = math.nan
    if not math.isfinite(value) or (column in RATES and value < 0):
        raise ValueError(f"{where}: bad {column}: {text!r}")
    return value


def _mean(values: list[float]) -> float:
    known = [value for value in values if not math.isnan(value)]
    return sum(known) / len(known) if known else math.nan


def _read(path: Path) -> dict[int, list[dict[str, float]]]:
    """Rows grouped by whole seconds since the first one."""
    seconds: dict[int, list[dict[str, float]]] = {}
    with path.open(encoding="utf-8-sig", newline="") as handle:
        reader = csv.DictReader(handle)
        missing = {"Timestamp", *RATES, *SIGNALS} - set(reader.fieldnames or ())
        if missing:
            raise ValueError(f"{path.name}: missing columns: {', '.join(sorted(missing))}")
        start = None
        latest = 0
        for row in reader:
            where = f"{path.name} line {reader.line_num}"
            try:
                moment = datetime.strptime(row["Timestamp"], TIME_FORMAT)
            except ValueError as exc:
                raise ValueError(f"{where}: bad Timestamp: {row['Timestamp']!r}") from exc
            start = start or moment
            second = int((moment - start).total_seconds())
            if second < latest:
                raise ValueError(f"{where}: time goes backwards")
            if second - latest > MAX_GAP_S:
                raise ValueError(f"{where}: no samples for {second - latest} s")
            latest = second
            values = {column: _value(row, column, where) for column in (*RATES, *SIGNALS)}
            seconds.setdefault(second, []).append(values)
    if not seconds:
        raise ValueError(f"{path.name} has no samples")
    return seconds


def load(path: Path | str, mobility: str) -> LinkSeries:
    seconds = _read(Path(path))
    columns: dict[str, list[float]] = {column: [] for column in (*RATES, *SIGNALS)}
    held: list[bool] = []
    for second in range(max(seconds) + 1):
        rows = seconds.get(second)
        held.append(rows is None)
        for column, values in columns.items():
            values.append(_mean([row[column] for row in rows]) if rows else values[-1])
    arrays = {column: np.array(values, dtype=float) for column, values in columns.items()}
    return LinkSeries(
        dl_kbps=arrays["DL_bitrate"],
        ul_kbps=arrays["UL_bitrate"],
        rsrp_dbm=arrays["RSRP"],
        rsrq_db=arrays["RSRQ"],
        snr_db=arrays["SNR"],
        held=np.array(held, dtype=bool),
        mobility=mobility,
    )
