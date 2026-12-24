"""Predict a run on a changing link from the static sweep.

This asks whether measuring under fixed conditions says anything about a link
that keeps changing. The run is cut into windows of about ten seconds. For each
window the nearest condition of the static sweep is looked up, and what was
measured there is the prediction.

**Distance.** Each axis is measured in steps of the static sweep, so that one
unit is about one step along any of them, and the axes are combined as an
ordinary straight-line distance:

- loss: 10 percentage points
- rate: one doubling (500, 1000, 2000, 4000 kbit/s)
- delay: one doubling (50, 100, 200 ms)

Rate and delay are compared by ratio because that is how they act: from 500 to
1000 kbit/s changes a great deal, from 3500 to 4000 very little. An unlimited
rate counts as one doubling above 4000 kbit/s.

Bursty windows are compared with the bursty conditions only, and the others
with the others, because equal average loss doesn't mean equal behaviour.

**Limits.** The sweep varies one thing at a time and stops at 40 % loss. An
outage is therefore predicted from a condition that is much milder than it is.
That is a finding about static sweeps, so it isn't corrected here;
``Window.outage_share`` lets a report show such windows separately.

The summary of a sweep doesn't say how long its bursts were, so burst length is
not part of the distance. Bursty conditions that differ in nothing else tie, and
the first id is used: a window with bursts of eight packets is predicted from
bursts of four. The schedules made here have no bursty steps, so this matters
only for schedules from elsewhere.
"""

from __future__ import annotations

import math
from collections.abc import Iterable, Sequence
from dataclasses import dataclass
from pathlib import Path

import numpy as np

from rover_link_harness.channel.models import GEParams, ge_mean_loss
from rover_link_harness.report import read_summary
from rover_link_harness.traces.schedule import Step

WINDOW_S = 10.0

LOSS_STEP_PCT = 10.0
UNLIMITED_KBIT = 8000
MIN_DELAY_MS = 1.0

# A picture stalls for at least two frames, 1.3 % of a window. Less than this is
# the edge of a stall in the next window, and dividing by it gives any number.
SMALLEST_STALL_PCT = 1.0


@dataclass(frozen=True)
class Metrics:
    """NaN latency means under 5 % arrived; NaN stall means no picture at all."""

    teleop_p95_ms: float
    video_stall_pct: float


@dataclass(frozen=True)
class StaticCondition:
    condition_id: str
    loss_pct: float
    bursty: bool
    delay_ms: float
    rate_kbit: float | None
    metrics: Metrics


@dataclass(frozen=True)
class Window:
    """Average link settings between two times, from the start of measuring."""

    start_ms: int
    end_ms: int
    loss_pct: float
    delay_ms: float
    rate_kbit: float
    bursty: bool
    outage_share: float


@dataclass(frozen=True)
class Prediction:
    window: Window
    condition_id: str
    distance: float
    metrics: Metrics


@dataclass(frozen=True)
class PredictionError:
    """Mean error over windows, with how many of them each mean covers."""

    windows: int
    teleop_p95_mape_pct: float
    teleop_p95_scored: int
    video_stall_mape_pct: float
    video_stall_scored: int
    video_stall_mae_points: float
    video_stall_compared: int


def median(values: Iterable[float]) -> float:
    """Median in which NaN counts as worse than any number."""
    middle = float(np.median([math.inf if math.isnan(value) else value for value in values]))
    return math.nan if math.isinf(middle) else middle


def load_static(directory: Path | str, profile: str) -> list[StaticCondition]:
    """The conditions of an analysed static sweep, as the median over repetitions.

    A repetition that was measured under the wrong link settings or on a busy
    machine raises ``ValueError``: it has to be measured again, because leaving
    it out would quietly change how many repetitions a median stands for.
    """
    groups: dict[str, list[dict]] = {}
    for row in read_summary(Path(directory)):
        if row["profile"] == profile:
            groups.setdefault(str(row["condition_id"]), []).append(row)
    if not groups:
        raise ValueError(f"no {profile!r} rows in {directory}")
    unusable = [
        f"{condition_id} rep {row['rep']}"
        for condition_id, rows in groups.items()
        for row in rows
        if row["contended"] or not row["readback_ok"]
    ]
    if unusable:
        raise ValueError(f"contended or without a good readback: {', '.join(unusable)}")
    conditions = []
    for condition_id, rows in groups.items():
        rate = float(rows[0]["rate_kbit"])
        conditions.append(
            StaticCondition(
                condition_id=condition_id,
                loss_pct=float(rows[0]["loss_pct"]),
                bursty=rows[0]["loss_model"] == "gemodel",
                delay_ms=float(rows[0]["delay_ms"]),
                rate_kbit=None if math.isnan(rate) else rate,
                metrics=Metrics(
                    teleop_p95_ms=median(float(row["teleop_p95_ms"]) for row in rows),
                    video_stall_pct=median(float(row["video_stall_pct"]) for row in rows),
                ),
            )
        )
    return conditions


def loss_pct(step: Step) -> float:
    if step.ge_params is None:
        return step.loss_pct
    return 100.0 * ge_mean_loss(GEParams(**step.ge_params.model_dump()))


def _window(steps: Sequence[Step], start_ms: int, end_ms: int) -> Window:
    starts = np.array([step.t_ms for step in steps], dtype=float)
    ends = np.append(starts[1:], math.inf)
    in_force = np.clip(np.minimum(ends, end_ms) - np.maximum(starts, start_ms), 0.0, None)
    outage = np.array([step.is_outage for step in steps])
    bursty = np.array([step.ge_params is not None for step in steps])
    # The rate during an outage says nothing about how fast the link was.
    counted = in_force * ~outage if (in_force * ~outage).any() else in_force
    return Window(
        start_ms=start_ms,
        end_ms=end_ms,
        loss_pct=float(np.average([loss_pct(step) for step in steps], weights=in_force)),
        delay_ms=float(np.average([step.delay_ms for step in steps], weights=in_force)),
        rate_kbit=float(np.average([step.rate_kbit for step in steps], weights=counted)),
        bursty=bool(np.average(bursty, weights=in_force) > 0.5),
        outage_share=float(np.average(outage, weights=in_force)),
    )


def windows(steps: Sequence[Step], duration_s: float, window_s: float = WINDOW_S) -> list[Window]:
    """Equal windows over the whole run, each as close to ``window_s`` as fits."""
    count = max(1, round(duration_s / window_s))
    edges = [round(number * duration_s * 1000 / count) for number in range(count + 1)]
    return [_window(steps, start, end) for start, end in zip(edges, edges[1:], strict=False)]


def distance(window: Window, condition: StaticCondition) -> float:
    """How far apart they are, in steps of the static sweep (see the top)."""
    rate = UNLIMITED_KBIT if condition.rate_kbit is None else condition.rate_kbit
    delay_ratio = max(window.delay_ms, MIN_DELAY_MS) / max(condition.delay_ms, MIN_DELAY_MS)
    return math.hypot(
        (window.loss_pct - condition.loss_pct) / LOSS_STEP_PCT,
        math.log2(window.rate_kbit / rate),
        math.log2(delay_ratio),
    )


def nearest(window: Window, conditions: Sequence[StaticCondition]) -> StaticCondition:
    """The nearest condition with the same kind of loss; ties go to the first id."""
    if not conditions:
        raise ValueError("no static conditions to predict from")
    alike = [condition for condition in conditions if condition.bursty == window.bursty]
    return min(alike or conditions, key=lambda c: (distance(window, c), c.condition_id))


def predict(
    steps: Sequence[Step],
    duration_s: float,
    conditions: Sequence[StaticCondition],
    window_s: float = WINDOW_S,
) -> list[Prediction]:
    """One prediction for each window of a run."""
    predictions = []
    for window in windows(steps, duration_s, window_s):
        condition = nearest(window, conditions)
        predictions.append(
            Prediction(
                window, condition.condition_id, distance(window, condition), condition.metrics
            )
        )
    return predictions


def _mean(values: Sequence[float]) -> float:
    return float(np.mean(values)) if len(values) else math.nan


def mean_error(pairs: Sequence[tuple[Metrics, Metrics]]) -> PredictionError:
    """Mean error of ``(predicted, observed)`` pairs; use one profile at a time.

    A relative error needs a number on both sides and an observed value above
    zero, for stalls at least ``SMALLEST_STALL_PCT``. Windows without one are
    left out of that mean, and the ``_scored`` counts say how many were in it. A
    video that never stalled has no relative error, so stalls also get the mean
    difference in percentage points. It covers every window but those where
    nobody logged the video, and ``video_stall_compared`` says how many.
    """
    latency = [
        abs(predicted.teleop_p95_ms - observed.teleop_p95_ms) / observed.teleop_p95_ms
        for predicted, observed in pairs
        if not math.isnan(predicted.teleop_p95_ms) and observed.teleop_p95_ms > 0
    ]
    stalls = [
        (predicted.video_stall_pct, observed.video_stall_pct)
        for predicted, observed in pairs
        if not math.isnan(predicted.video_stall_pct + observed.video_stall_pct)
    ]
    relative = [
        abs(predicted - observed) / observed
        for predicted, observed in stalls
        if observed >= SMALLEST_STALL_PCT
    ]
    return PredictionError(
        windows=len(pairs),
        teleop_p95_mape_pct=100.0 * _mean(latency),
        teleop_p95_scored=len(latency),
        video_stall_mape_pct=100.0 * _mean(relative),
        video_stall_scored=len(relative),
        video_stall_mae_points=_mean([abs(predicted - observed) for predicted, observed in stalls]),
        video_stall_compared=len(stalls),
    )
