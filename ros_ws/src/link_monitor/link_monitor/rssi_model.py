"""Simulated RSSI from a log-distance path-loss model (FR-1.13).

There is no radio hardware: RSSI is always labelled ``simulated`` and every
sample is derived from the rover's simulated distance to base. The model is

    rssi = P0 - 10 * n * log10(d / d0) + N(0, sigma)

with d clamped to at least ``d0`` (the stub rover state is all zeros), and
noise drawn from a ``numpy`` generator seeded from ``RL_SEED``.
"""

from __future__ import annotations

import os

import numpy as np

SOURCE_SIMULATED = "simulated"

DEFAULT_P0_DBM = -40.0
DEFAULT_D0_M = 1.0
DEFAULT_PATH_LOSS_EXPONENT = 2.7
DEFAULT_SIGMA_DB = 2.0
DEFAULT_SEED = 42


def seed_from_env(default: int = DEFAULT_SEED) -> int:
    """Read the seed from RL_SEED, falling back to ``default``."""
    raw = os.environ.get("RL_SEED", "")
    try:
        return int(raw)
    except (TypeError, ValueError):
        return default


class RssiModel:
    """A seeded log-distance path-loss model with log-normal shadowing."""

    source = SOURCE_SIMULATED

    def __init__(
        self,
        p0_dbm: float = DEFAULT_P0_DBM,
        d0_m: float = DEFAULT_D0_M,
        path_loss_exponent: float = DEFAULT_PATH_LOSS_EXPONENT,
        sigma_db: float = DEFAULT_SIGMA_DB,
        seed: int | None = None,
    ) -> None:
        if d0_m <= 0:
            raise ValueError("d0_m must be positive")
        if sigma_db < 0:
            raise ValueError("sigma_db must not be negative")
        self.p0_dbm = float(p0_dbm)
        self.d0_m = float(d0_m)
        self.path_loss_exponent = float(path_loss_exponent)
        self.sigma_db = float(sigma_db)
        self.seed = seed_from_env() if seed is None else int(seed)
        self._rng = np.random.default_rng(self.seed)

    def on_position(self, x: float, y: float) -> None:
        """This model has no memory of the path; only the distance counts."""

    def mean_dbm(self, distance_m: float) -> float:
        """Noise-free path loss at a distance, in dBm."""
        distance = max(float(distance_m), self.d0_m)
        return self.p0_dbm - 10.0 * self.path_loss_exponent * np.log10(distance / self.d0_m)

    def rssi_dbm(self, distance_m: float) -> float:
        """One simulated RSSI sample: the path-loss mean plus seeded noise."""
        return float(self.mean_dbm(distance_m) + self._rng.normal(0.0, self.sigma_db))
