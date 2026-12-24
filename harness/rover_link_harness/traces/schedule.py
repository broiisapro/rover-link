"""Turn a trace into the schedule the trace player applies.

A trace's capacity is far above what the emulated link is tested at, so it is
rescaled: the 5th to 95th percentile of the whole trace maps linearly onto
``min_kbit`` to ``max_kbit``, and anything outside is clipped. The order of the
rates is kept, but the absolute numbers no longer mean anything about the
network the trace came from.

A bin without any capacity is an outage. It becomes 100 % loss whatever the
scaling says, because a link that is gone is not a slow link. Only such bins
get exactly 100 %, so an outage can be recognised from the schedule alone.

Loss comes from the signal where the trace has one, through the notional curve
in ``channel.models``; otherwise it is ``loss_pct``. The defaults for loss
(5 %) and delay (100 ms each way) are those of the rate conditions in the
static sweep, so the two can be compared.

``t_ms`` counts from the start of measuring, after the warm-up.
"""

from __future__ import annotations

import json
import math
from collections.abc import Sequence
from pathlib import Path
from typing import Annotated, Literal

import numpy as np
from pydantic import BaseModel, ConfigDict, Field, model_validator

from rover_link_harness.channel.models import packet_error_rate
from rover_link_harness.traces.mahimahi import CapacitySeries
from rover_link_harness.traces.raca4g import LinkSeries

LOW_PERCENTILE = 5
HIGH_PERCENTILE = 95
OUTAGE_LOSS_PCT = 100.0
MAX_SIGNAL_LOSS_PCT = 99.9

Fraction = Annotated[float, Field(ge=0, le=1)]


class _Strict(BaseModel):
    model_config = ConfigDict(extra="forbid", frozen=True)


class GEFractions(_Strict):
    """Gilbert-Elliott parameters as fractions; ``h`` and ``k`` are P(delivered)."""

    p: Fraction
    r: Fraction
    h: Fraction
    k: Fraction


class Step(_Strict):
    t_ms: Annotated[int, Field(ge=0)]
    delay_ms: Annotated[float, Field(ge=0)]
    loss_pct: Annotated[float, Field(ge=0, le=100)] | None = None
    ge_params: GEFractions | None = None
    rate_kbit: Annotated[int, Field(gt=0)]

    @model_validator(mode="after")
    def _one_loss_model(self) -> Step:
        if (self.loss_pct is None) == (self.ge_params is None):
            raise ValueError("a step has either loss_pct or ge_params")
        return self

    @property
    def is_outage(self) -> bool:
        return self.loss_pct == OUTAGE_LOSS_PCT


class ScheduleConfig(_Strict):
    duration_s: Annotated[float, Field(gt=0)]
    offset_s: Annotated[float, Field(ge=0)] = 0.0
    min_kbit: Annotated[int, Field(gt=0)] = 200
    max_kbit: Annotated[int, Field(gt=0)] = 4000
    delay_ms: Annotated[float, Field(ge=0)] = 100.0
    loss_pct: Annotated[float, Field(ge=0, lt=100)] = 5.0
    modulation: str = "qpsk_coded"
    direction: Literal["down", "up"] = "down"

    @model_validator(mode="after")
    def _range(self) -> ScheduleConfig:
        if self.min_kbit >= self.max_kbit:
            raise ValueError("min_kbit must be below max_kbit")
        return self


def _rescale(kbps: np.ndarray, cfg: ScheduleConfig) -> np.ndarray:
    low, high = np.percentile(kbps, [LOW_PERCENTILE, HIGH_PERCENTILE])
    if not high > low:
        raise ValueError("the trace has no spread between its 5th and 95th percentile")
    share = np.clip((kbps - low) / (high - low), 0.0, 1.0)
    return np.rint(cfg.min_kbit + share * (cfg.max_kbit - cfg.min_kbit)).astype(int)


def _loss_from_signal(snr_db: np.ndarray, cfg: ScheduleConfig) -> np.ndarray:
    known = ~np.isnan(snr_db)
    loss = np.full(len(snr_db), cfg.loss_pct)
    loss[known] = 100.0 * packet_error_rate(snr_db[known], cfg.modulation)
    return np.minimum(loss, MAX_SIGNAL_LOSS_PCT)


def from_series(series: CapacitySeries | LinkSeries, cfg: ScheduleConfig) -> list[Step]:
    """One step per bin for ``duration_s``, starting again when the trace ends."""
    if isinstance(series, CapacitySeries):
        kbps, step_ms = series.full_bins, series.bin_ms
        loss = np.full(len(kbps), cfg.loss_pct)
    else:
        kbps = series.dl_kbps if cfg.direction == "down" else series.ul_kbps
        step_ms = series.step_ms
        loss = _loss_from_signal(series.snr_db, cfg)

    rates = _rescale(kbps, cfg)
    loss = np.where(kbps == 0, OUTAGE_LOSS_PCT, loss)
    first = round(cfg.offset_s * 1000) // step_ms
    count = math.ceil(round(cfg.duration_s * 1000) / step_ms)
    steps = []
    for number in range(count):
        source = (first + number) % len(kbps)
        steps.append(
            Step(
                t_ms=number * step_ms,
                delay_ms=cfg.delay_ms,
                loss_pct=round(float(loss[source]), 4),
                rate_kbit=int(rates[source]),
            )
        )
    return steps


def active_step(steps: Sequence[Step], t_zero_ns: int, t_ns: int) -> int:
    """Index of the step in force at ``t_ns``, when measuring began at ``t_zero_ns``.

    Step 0 is also in force during the warm-up, and the last one stays.
    """
    elapsed_ns = t_ns - t_zero_ns
    index = 0
    for number, step in enumerate(steps):
        if step.t_ms * 1_000_000 > elapsed_ns:
            break
        index = number
    return index


def outage_windows(steps: Sequence[Step], duration_s: float) -> list[tuple[int, int]]:
    """Outages as ``(start_ms, end_ms)`` from the start of measuring."""
    end_ms = round(duration_s * 1000)
    windows: list[tuple[int, int]] = []
    for number, step in enumerate(steps):
        if step.t_ms >= end_ms:
            break
        if not step.is_outage:
            continue
        following = steps[number + 1].t_ms if number + 1 < len(steps) else end_ms
        stop = min(following, end_ms)
        if windows and windows[-1][1] == step.t_ms:
            windows[-1] = (windows[-1][0], stop)
        else:
            windows.append((step.t_ms, stop))
    return windows


def write_schedule(steps: Sequence[Step], path: Path | str) -> None:
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    lines = [json.dumps(step.model_dump(exclude_none=True)) for step in steps]
    path.write_text("\n".join(lines) + "\n", encoding="utf-8")


def read_schedule(path: Path | str) -> list[Step]:
    lines = Path(path).read_text(encoding="utf-8").splitlines()
    return [Step.model_validate_json(line) for line in lines if line.strip()]
