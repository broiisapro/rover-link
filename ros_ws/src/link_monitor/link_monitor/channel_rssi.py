"""Where the monitor's RSSI comes from, and the channel-model source (FR-4.5).

There is no radio hardware: both sources compute RSSI from the rover's
simulated position. ``legacy`` is the plain path loss with independent noise in
``rssi_model.py``. ``channel-model`` uses the functions in ``channel_model.py``,
an exact copy of the harness's file, so that the RSSI follows the same model a
scenario's impairments are computed from::

    mean RSSI (path loss) + shadowing (along the distance driven) + fast fading

The channel settings are inputs of the simulation, given as node parameters.
Nothing here reads the impairments that are applied to the link.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, fields

import numpy as np

from link_monitor.channel_model import CorrelatedShadowing, mean_rssi_dbm, rician_fading_db
from link_monitor.rssi_model import RssiModel, seed_from_env

LEGACY = "legacy"
CHANNEL_MODEL = "channel-model"
SOURCES = (LEGACY, CHANNEL_MODEL)
SOURCE_CHANNEL_MODEL = "simulated:channel-model"

SHADOWING_STEPS_PER_D_CORR = 20


@dataclass(frozen=True)
class RssiSettings:
    """Each field is a ROS parameter of the node with the same name and default.

    The path-loss defaults are the channel model's own. The model has none for
    shadowing and fading; those here are round textbook values for open terrain
    and describe no real site or radio.
    """

    rssi_source: str = LEGACY
    channel_rssi_d0_dbm: float = -40.0
    channel_d0_m: float = 1.0
    channel_path_loss_exponent: float = 2.7
    channel_shadowing_sigma_db: float = 4.0
    channel_shadowing_d_corr_m: float = 20.0
    channel_rician_k: float = 5.0

    def __post_init__(self) -> None:
        if self.rssi_source not in SOURCES:
            raise ValueError(
                f"rssi_source must be one of {', '.join(SOURCES)}, got {self.rssi_source!r}"
            )
        for field in fields(self):
            value = getattr(self, field.name)
            if field.name == "rssi_source":
                continue
            if (
                isinstance(value, bool)
                or not isinstance(value, (int, float))
                or not math.isfinite(value)
            ):
                raise ValueError(f"{field.name} must be a finite number, got {value!r}")
        for name in ("channel_d0_m", "channel_shadowing_d_corr_m"):
            if not getattr(self, name) > 0.0:
                raise ValueError(f"{name} must be above 0, got {getattr(self, name)!r}")
        for name in (
            "channel_path_loss_exponent",
            "channel_shadowing_sigma_db",
            "channel_rician_k",
        ):
            if getattr(self, name) < 0.0:
                raise ValueError(f"{name} must not be negative, got {getattr(self, name)!r}")


class ChannelRssi:
    """Seeded RSSI along the path the rover drives.

    Shadowing moves on in fixed steps of distance travelled, a twentieth of the
    decorrelation distance. How often positions arrive or samples are taken
    therefore does not change it, and it equals ``shadowing_path_db`` with the
    same seed at those steps. Fading is drawn once per sample from a random
    stream of its own.
    """

    source = SOURCE_CHANNEL_MODEL

    def __init__(self, settings: RssiSettings, seed: int) -> None:
        self.settings = settings
        self._shadowing = CorrelatedShadowing(
            settings.channel_shadowing_sigma_db, settings.channel_shadowing_d_corr_m, seed
        )
        self._fading_rng = np.random.default_rng([seed, 1])
        self._step_m = settings.channel_shadowing_d_corr_m / SHADOWING_STEPS_PER_D_CORR
        self._steps = 0
        self._travelled_m = 0.0
        self._position: tuple[float, float] | None = None

    def on_position(self, x: float, y: float) -> None:
        """Move the rover; the first position is where the drive starts."""
        if not (math.isfinite(x) and math.isfinite(y)):
            return
        if self._position is not None:
            self._travelled_m += math.dist(self._position, (x, y))
        self._position = (x, y)
        # The small tolerance keeps rounding in the sum from delaying a step.
        steps = math.floor(self._travelled_m / self._step_m + 1e-6)
        while self._steps < steps:
            self._shadowing.step(self._step_m)
            self._steps += 1

    def rssi_dbm(self, distance_m: float) -> float:
        """One sample at a distance from the base, with the current shadowing."""
        settings = self.settings
        mean = mean_rssi_dbm(
            distance_m,
            settings.channel_rssi_d0_dbm,
            settings.channel_d0_m,
            settings.channel_path_loss_exponent,
        )
        fading = rician_fading_db(settings.channel_rician_k, 1, self._fading_rng)[0]
        return float(mean + self._shadowing.value_db + fading)


def make_rssi(settings: RssiSettings, seed: int | None = None) -> RssiModel | ChannelRssi:
    """The configured source; ``seed`` defaults to ``RL_SEED``."""
    if settings.rssi_source == LEGACY:
        return RssiModel(seed=seed)
    return ChannelRssi(settings, seed_from_env() if seed is None else int(seed))
