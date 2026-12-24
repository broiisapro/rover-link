"""Mobility scenarios: a planned drive through a modelled radio channel.

A scenario in ``configs/scenarios/mobility`` names a drive, describes the
channel and says where the terrain is in the way. The planned position gives
the signal, and the signal gives the link:

    path loss + correlated shadowing + terrain -> SNR
    SNR -> rate, as a fixed share of the Shannon capacity of the bandwidth
    SNR + Rician fading -> loss, averaged over the fades within one step

Only a stretch listed under ``outages`` gets exactly 100 % loss. A weak signal
stops at 99.9 %, so an outage can be recognised from the schedule alone.

These are textbook models with round numbers. They describe no real radio.

The schedule follows the *planned* path and runs on its own clock. If the
failsafe stops the rover, the link goes on as planned while the rover is late.
"""

from __future__ import annotations

import math
from pathlib import Path
from typing import Annotated, Literal

import numpy as np
import yaml
from pydantic import BaseModel, ConfigDict, Field, model_validator

from rover_link_harness.channel.models import (
    MODULATIONS,
    mean_rssi_dbm,
    packet_error_rate,
    rician_fading_db,
    shadowing_path_db,
    snr_db,
)
from rover_link_harness.realism.path import PlannedPath, planned_path
from rover_link_harness.traces.manifest import REPO_ROOT
from rover_link_harness.traces.schedule import MAX_SIGNAL_LOSS_PCT, OUTAGE_LOSS_PCT, Step

SCENARIO_DIR = REPO_ROOT / "configs" / "scenarios" / "mobility"

STEP_MS = 100
FADES_PER_STEP = 64
# What a practical modem gets out of the Shannon limit, roughly.
SHANNON_SHARE = 0.6

# Separate random streams, so changing one model doesn't reshuffle the other.
SHADOWING_STREAM = 1
FADING_STREAM = 2

Positive = Annotated[float, Field(gt=0)]
NotNegative = Annotated[float, Field(ge=0)]


class _Strict(BaseModel):
    model_config = ConfigDict(extra="forbid", frozen=True, allow_inf_nan=False)


class Channel(_Strict):
    rssi_d0_dbm: float
    path_loss_exponent: Positive
    shadowing_sigma_db: NotNegative
    shadowing_d_corr_m: Positive
    rician_k: NotNegative
    noise_floor_dbm: float
    bandwidth_khz: Positive
    modulation: str

    @model_validator(mode="after")
    def _known_modulation(self) -> Channel:
        if self.modulation not in MODULATIONS:
            raise ValueError(f"unknown modulation {self.modulation!r}")
        return self


class Link(_Strict):
    delay_ms: NotNegative
    min_kbit: Annotated[int, Field(gt=0)]
    max_kbit: Annotated[int, Field(gt=0)]

    @model_validator(mode="after")
    def _range(self) -> Link:
        if self.min_kbit >= self.max_kbit:
            raise ValueError("min_kbit must be below max_kbit")
        return self


class Stretch(_Strict):
    """A piece of the x axis, from ``from_x_m`` up to but not including ``to_x_m``."""

    from_x_m: float
    to_x_m: float

    @model_validator(mode="after")
    def _forward(self) -> Stretch:
        if self.from_x_m >= self.to_x_m:
            raise ValueError("from_x_m must be below to_x_m")
        return self

    def covers(self, x_m: np.ndarray) -> np.ndarray:
        return (x_m >= self.from_x_m) & (x_m < self.to_x_m)


class Terrain(Stretch):
    """Extra loss, changing evenly from the first value to the second."""

    extra_loss_db: tuple[NotNegative, NotNegative]

    def loss_db(self, x_m: np.ndarray) -> np.ndarray:
        inside = np.interp(x_m, (self.from_x_m, self.to_x_m), self.extra_loss_db)
        return np.where(self.covers(x_m), inside, 0.0)


class Scenario(_Strict):
    kind: Literal["mobility"]
    name: Annotated[str, Field(pattern=r"^[a-z0-9]+(_[a-z0-9]+)*$")]
    drive: Annotated[str, Field(min_length=1)]
    channel: Channel
    link: Link
    terrain: tuple[Terrain, ...] = ()
    outages: tuple[Stretch, ...] = ()

    def path(self, seed: int) -> PlannedPath:
        return planned_path(self.drive, seed)

    def duration_s(self, seed: int) -> float:
        """Length of the drive, rounded up to whole steps."""
        return math.ceil(round(self.path(seed).duration_s * 1000, 6) / STEP_MS) * STEP_MS / 1000


def load_scenario(path: Path | str) -> Scenario:
    return Scenario.model_validate(yaml.safe_load(Path(path).read_text(encoding="utf-8")))


def _rate_kbit(snr: np.ndarray, channel: Channel, link: Link) -> np.ndarray:
    capacity = channel.bandwidth_khz * np.log2(1.0 + 10.0 ** (snr / 10.0))
    return np.rint(np.clip(SHANNON_SHARE * capacity, link.min_kbit, link.max_kbit)).astype(int)


def _loss_pct(snr: np.ndarray, channel: Channel, rng: np.random.Generator) -> np.ndarray:
    fades = rician_fading_db(channel.rician_k, len(snr) * FADES_PER_STEP, rng)
    faded = snr[:, None] + fades.reshape(len(snr), FADES_PER_STEP)
    loss = 100.0 * packet_error_rate(faded, channel.modulation).mean(axis=1)
    return np.minimum(loss, MAX_SIGNAL_LOSS_PCT)


def schedule(scenario: Scenario, seed: int) -> list[Step]:
    """One step per 100 ms over the whole drive, for the run with this seed.

    Each step has the link of the position half-way through it.
    """
    count = round(scenario.duration_s(seed) * 1000 / STEP_MS)
    middles_s = (np.arange(count) + 0.5) * STEP_MS / 1000
    points = scenario.path(seed).along(middles_s)
    x_m = np.array([point.x_m for point in points])
    distance_m = np.array([math.hypot(point.x_m, point.y_m) for point in points])
    travelled_m = np.array([point.travelled_m for point in points])

    channel = scenario.channel
    shadowing_db = shadowing_path_db(
        travelled_m,
        channel.shadowing_sigma_db,
        channel.shadowing_d_corr_m,
        np.random.default_rng([seed, SHADOWING_STREAM]),
    )
    rssi_dbm = mean_rssi_dbm(
        distance_m, rssi_d0_dbm=channel.rssi_d0_dbm, exponent=channel.path_loss_exponent
    )
    terrain_db = sum((part.loss_db(x_m) for part in scenario.terrain), np.zeros(count))
    snr = snr_db(rssi_dbm + shadowing_db - terrain_db, channel.noise_floor_dbm)

    rates = _rate_kbit(snr, channel, scenario.link)
    loss = _loss_pct(snr, channel, np.random.default_rng([seed, FADING_STREAM]))
    for outage in scenario.outages:
        loss = np.where(outage.covers(x_m), OUTAGE_LOSS_PCT, loss)
    return [
        Step(
            t_ms=number * STEP_MS,
            delay_ms=scenario.link.delay_ms,
            loss_pct=round(float(loss[number]), 4),
            rate_kbit=int(rates[number]),
        )
        for number in range(count)
    ]
