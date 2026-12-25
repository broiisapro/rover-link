"""Summarise the cells of a sweep over traces and scenarios.

``rover-link gate`` and ``rover-link report --compare`` call this first. It
writes two files next to ``summary.csv``:

``summary_realism.csv``
    One row per cell: the columns of ``summary.csv``, from the same code, plus
    the trace, the player and the outages. The link changes all the time, so
    ``loss_pct``, ``delay_ms`` and ``rate_kbit`` are averages over the run here
    and ``loss_model`` is ``schedule``. An outage counts as loss, and its rate
    is left out.
``windows_realism.csv``
    One row per ten seconds of a cell: the average link and what was measured,
    for comparing with the static sweep.

**Failsafe.** The rover hears of an outage one delay after it begins, and of its
end one delay after it ends. The failsafe has to be engaged at some moment in
between when the outage lasts a second or more; if not, the outage is counted in
``failsafe_missed``. An engagement is explained when, within the second before
it, the link had an outage or lost half of its packets or more: the failsafe
waits half a second in silence before it acts. Others are counted in
``failsafe_false_trips``.
"""

from __future__ import annotations

import json
import math
from collections.abc import Sequence
from pathlib import Path

import pandas as pd
from pydantic import BaseModel, ConfigDict

from rover_link_harness.analysis import find_cells
from rover_link_harness.compose import SIDES
from rover_link_harness.metrics import (
    delivery_ratio,
    displayable_ns,
    latency_ms,
    percentile,
    summarize_cell,
    window,
)
from rover_link_harness.realism.predictor import loss_pct, windows
from rover_link_harness.realism.sweep import PLAYER_LOG, SCHEDULE_FILE, SOURCE_FILE
from rover_link_harness.schemas import ConditionJson, SummaryRow
from rover_link_harness.traces.schedule import Step, outage_windows, read_schedule

SUMMARY_FILE = "summary_realism.csv"
WINDOWS_FILE = "windows_realism.csv"

LONG_OUTAGE_MS = 1000
LOOK_BACK_MS = 1000
HEAVY_LOSS_PCT = 50.0
# The rover stops after this long without a heartbeat (rover_sim/watchdog.py).
FAILSAFE_TIMEOUT_MS = 500

FRAME_MS = 1000 / 15
STALL_MS = 3 * FRAME_MS


class RealismRow(SummaryRow):
    """``outage_windows`` are seconds from the start of measuring: ``43.6-49.6``.

    The two about the failsafe are empty when the rover didn't log what it did.
    """

    trace_id: str
    mobility_mode: str
    min_kbit: int | None
    max_kbit: int | None
    duration_s: float
    player_ok: bool
    player_late_p95_ms: float
    outage_windows: str
    long_outages: int
    failsafe_missed: int | None
    failsafe_false_trips: int | None


class WindowRow(BaseModel):
    """The link and the measurements of one window; times from the start of measuring."""

    model_config = ConfigDict(extra="forbid")

    condition_id: str
    trace_id: str
    profile: str
    rep: int
    start_ms: int
    end_ms: int
    loss_pct: float
    delay_ms: float
    rate_kbit: float
    bursty: bool
    outage_share: float
    teleop_p95_ms: float
    teleop_delivery: float
    video_stall_pct: float


def _records(path: Path) -> list[dict]:
    """The lines of a log; the last one may have been cut off by the stop."""
    if not path.is_file():
        return []
    lines = [line for line in path.read_text(encoding="utf-8").splitlines() if line.strip()]
    found = []
    for number, line in enumerate(lines, start=1):
        try:
            found.append(json.loads(line))
        except ValueError:
            if number < len(lines):
                raise
    return found


def _player(cell: Path) -> tuple[bool, float]:
    """Whether both players kept to the schedule, and the later one's p95."""
    ok, late = True, []
    for side in SIDES:
        log = _records(cell / side / PLAYER_LOG)
        summary = log[-1] if log else {}
        ok = ok and bool(summary.get("summary")) and bool(summary.get("player_ok"))
        p95 = summary.get("late_p95_ms")
        late.append(math.nan if p95 is None else float(p95))
    return ok, math.nan if any(math.isnan(value) for value in late) else max(late)


def _engaged(events: Sequence[dict], t_zero_ns: int) -> list[tuple[float, float]]:
    """When the failsafe held the rover, in ms from the start of measuring."""
    held: list[tuple[float, float]] = []
    for event in sorted(events, key=lambda event: event["t_ns"]):
        at_ms = (event["t_ns"] - t_zero_ns) / 1e6
        if event["event"] == "failsafe_engaged":
            held.append((at_ms, math.inf))
        elif event["event"] == "failsafe_rearmed" and held:
            held[-1] = (held[-1][0], min(held[-1][1], at_ms))
    return held


def _links_between(steps: Sequence[Step], start_ms: float, end_ms: float) -> list[Step]:
    """The steps in force at some moment of a stretch; step 0 also before its time."""
    found = []
    for number, step in enumerate(steps):
        begins = -math.inf if number == 0 else step.t_ms
        ends = steps[number + 1].t_ms if number + 1 < len(steps) else math.inf
        if begins <= end_ms and ends > start_ms:
            found.append(step)
    return found


def _mean_loss_pct(steps: Sequence[Step], start_ms: float, end_ms: float) -> float:
    """Mean loss over a stretch; before its first step the link has step 0 already."""
    lost = 0.0
    for number, step in enumerate(steps):
        begins = -math.inf if number == 0 else step.t_ms
        ends = steps[number + 1].t_ms if number + 1 < len(steps) else math.inf
        lost += loss_pct(step) * max(0.0, min(ends, end_ms) - max(begins, start_ms))
    return lost / (end_ms - start_ms)


def judge_failsafe(
    steps: Sequence[Step], duration_s: float, events: Sequence[dict], t_zero_ns: int
) -> tuple[int, int, int]:
    """Outages of a second or more, those without the failsafe, and unexplained trips.

    What was sent just before an outage still arrives in it, so the failsafe has
    to hold the rover at some time after that. A trip is explained by an outage in
    the second before it, or by losing half of the packets or more while the
    heartbeats were sent that it missed: for the timeout, one delay earlier.
    """
    held = _engaged(events, t_zero_ns)
    long = [
        (start, end)
        for start, end in outage_windows(steps, duration_s)
        if end - start >= LONG_OUTAGE_MS
    ]
    missed = 0
    for start, end in long:
        delay_ms = _links_between(steps, start, start)[-1].delay_ms
        missed += not any(
            since <= end + delay_ms and until > start + delay_ms for since, until in held
        )
    false_trips = 0
    for since, until in held:
        if until <= 0 or since > duration_s * 1000:
            continue
        at_ms = max(since, 0.0)
        outage = any(s.is_outage for s in _links_between(steps, at_ms - LOOK_BACK_MS, at_ms))
        sent_ms = at_ms - _links_between(steps, at_ms, at_ms)[-1].delay_ms
        loss = _mean_loss_pct(steps, sent_ms - FAILSAFE_TIMEOUT_MS, sent_ms)
        false_trips += not outage and loss < HEAVY_LOSS_PCT
    return len(long), missed, false_trips


def stalled_ms(shown_ms: Sequence[float], start_ms: float, end_ms: float, last_ms: float) -> float:
    """How long the picture stood still between two times.

    A gap counts as in ``stall_stats``: when it is longer than three frames, all
    of it but the first frame. ``stall_stats`` sees only gaps that begin and end
    between its two times. Here a gap that goes on into the next window counts in
    both, each its part, and one that never ends counts until ``last_ms``.
    """
    stood = 0.0
    edges = [0.0, *shown_ms, last_ms]
    for earlier, later in zip(edges, edges[1:], strict=False):
        if later - earlier > STALL_MS:
            stood += max(0.0, min(later, end_ms) - max(earlier + FRAME_MS, start_ms))
    return stood


def _shown_ms(video_rx: Sequence[dict], t_zero_ns: int, last_ms: float) -> list[float]:
    """When each displayable frame arrived for the first time, as ``stall_stats`` counts them."""
    until_ns = t_zero_ns + round(last_ms * 1_000_000)
    measured = window(video_rx, t_zero_ns, until_ns, key="t_recv_ns")
    return [(at_ns - t_zero_ns) / 1e6 for at_ns in displayable_ns(measured)]


def analyze_cell(cell: Path) -> tuple[RealismRow, list[WindowRow]]:
    """The summary row of a cell, and one row for each ten seconds of it."""
    condition = ConditionJson.model_validate_json((cell / "condition.json").read_bytes())
    source = json.loads((cell / SOURCE_FILE).read_text(encoding="utf-8"))
    steps = read_schedule(cell / SCHEDULE_FILE)
    duration_s = float(source["duration_s"])
    zero_ns = condition.t_warm_ns
    base = summarize_cell(cell)

    [whole] = windows(steps, duration_s, duration_s)
    events = cell / "rover" / "estop_events.jsonl"
    long, missed, false_trips = judge_failsafe(steps, duration_s, _records(events), zero_ns)
    # The rover opens the file when it starts: no file is not the same as no trip.
    recorded = events.is_file()
    player_ok, late_ms = _player(cell)
    scaling = source.get("schedule", {})
    row = RealismRow(
        **base.model_dump(exclude={"loss_pct", "loss_model", "delay_ms", "rate_kbit"}),
        loss_pct=whole.loss_pct,
        loss_model="schedule",
        delay_ms=round(whole.delay_ms),
        rate_kbit=round(whole.rate_kbit),
        trace_id=source["trace_id"],
        mobility_mode=source["mobility_mode"],
        min_kbit=scaling.get("min_kbit"),
        max_kbit=scaling.get("max_kbit"),
        duration_s=duration_s,
        player_ok=player_ok,
        player_late_p95_ms=late_ms,
        outage_windows=" ".join(
            f"{start / 1000:g}-{end / 1000:g}" for start, end in outage_windows(steps, duration_s)
        ),
        long_outages=long,
        failsafe_missed=missed if recorded else None,
        failsafe_false_trips=false_trips if recorded else None,
    )

    sent = _records(cell / "base" / "teleop_tx.jsonl")
    received = _records(cell / "rover" / "teleop_rx.jsonl")
    last_ms = duration_s * 1000
    video = _records(cell / "base" / "video_rx.jsonl")
    # As in summarize_cell: thumbnails have frame numbers of their own.
    video = [frame for frame in video if frame.get("stream", "full") == "full"]
    shown = _shown_ms(video, zero_ns, last_ms)
    rows = []
    for part in windows(steps, duration_s):
        # Both ends count in the metrics, so a command sent on an edge is kept out of one.
        span = (zero_ns + part.start_ms * 1_000_000, zero_ns + part.end_ms * 1_000_000 - 1)
        # As in stall_stats: a receiver that logged nothing at all may not have run.
        stood = stalled_ms(shown, part.start_ms, part.end_ms, last_ms) if video else math.nan
        rows.append(
            WindowRow(
                condition_id=row.condition_id,
                trace_id=row.trace_id,
                profile=row.profile,
                rep=row.rep,
                **vars(part),
                teleop_p95_ms=percentile(latency_ms(sent, received, *span), 95),
                teleop_delivery=delivery_ratio(sent, received, *span),
                video_stall_pct=100 * stood / (part.end_ms - part.start_ms),
            )
        )
    return row, rows


def _write(path: Path, model: type[BaseModel], rows: Sequence[BaseModel]) -> None:
    columns = list(model.model_fields)
    frame = pd.DataFrame([row.model_dump() for row in rows], columns=columns)
    frame.to_csv(path, index=False)


def analyze(directory: Path | str) -> tuple[list[RealismRow], list[WindowRow]]:
    """Summarise every finished cell of a trace or scenario and write both files."""
    directory = Path(directory)
    cells = [cell for cell in find_cells(directory) if (cell / SOURCE_FILE).is_file()]
    if not cells:
        raise ValueError(f"no completed trace or scenario cells under {directory}")
    results = [analyze_cell(cell) for cell in cells]
    rows = [row for row, _ in results]
    windowed = [window for _, found in results for window in found]
    _write(directory / SUMMARY_FILE, RealismRow, rows)
    _write(directory / WINDOWS_FILE, WindowRow, windowed)
    return rows, windowed


def _read(path: Path) -> list[dict]:
    # An empty list of outages has to stay an empty text.
    return pd.read_csv(path, converters={"outage_windows": str}).to_dict("records")


def load(directory: Path | str) -> tuple[list[dict], list[dict]]:
    """Both files as rows, made again when the cells are there.

    Published results have the files but not the cells.
    """
    directory = Path(directory)
    if any((cell / SOURCE_FILE).is_file() for cell in find_cells(directory)):
        analyze(directory)
    missing = [name for name in (SUMMARY_FILE, WINDOWS_FILE) if not (directory / name).is_file()]
    if missing:
        raise ValueError(f"no trace or scenario results in {directory}: {', '.join(missing)}")
    return _read(directory / SUMMARY_FILE), _read(directory / WINDOWS_FILE)
