"""Radio channel models: path loss, shadowing, fading, packet error and bursty loss.

The usual chain for a rover driving away from its base station is::

    mean RSSI (log-distance path loss)
      + shadowing (slow, correlated over the distance driven)
      + fast fading (Rician or Rayleigh)
      - noise floor = SNR -> packet error rate

and, separately, the Gilbert-Elliott model that ``tc netem`` runs, with
:func:`fit_ge` to estimate its parameters from an observed loss sequence.

Units are in the names: ``_m`` metres, ``_dbm`` absolute power, ``_db`` ratios.
Probabilities are fractions 0..1, never percentages.

This file depends only on the standard library and numpy (1.26 or later) so
that it can be copied unchanged to the rover, where the harness is not
installed. Every random function takes ``seed``: an integer, or a
``numpy.random.Generator`` that it advances. There is no global random state.
"""

from __future__ import annotations

import math
import warnings
from collections.abc import Mapping
from dataclasses import dataclass
from types import MappingProxyType

import numpy as np

Seed = int | np.random.Generator


def _generator(seed: Seed) -> np.random.Generator:
    if seed is None:
        raise TypeError("seed must be an integer or a numpy Generator, not None")
    return np.random.default_rng(seed)


# --- path loss and SNR -------------------------------------------------------


def path_loss_db(distance_m, d0_m: float = 1.0, exponent: float = 2.7):
    """Mean loss in dB relative to the reference distance: ``10 n log10(d / d0)``.

    Distances below ``d0_m`` are clamped to it, because the model does not
    describe the near field. Accepts a scalar or an array.
    """
    if not d0_m > 0.0:
        raise ValueError("d0_m must be positive")
    if not exponent >= 0.0:
        raise ValueError("exponent must not be negative")
    distance = np.asarray(distance_m, dtype=float)
    if not np.all(distance >= 0.0):
        raise ValueError("distance_m must not be negative or NaN")
    return 10.0 * exponent * np.log10(np.maximum(distance, d0_m) / d0_m)


def mean_rssi_dbm(distance_m, rssi_d0_dbm: float = -40.0, d0_m: float = 1.0, exponent: float = 2.7):
    """Mean RSSI in dBm at a distance, given the RSSI at the reference distance.

    With a known transmit power and loss at ``d0_m``, ``rssi_d0_dbm`` is
    transmit power (dBm) + antenna gains (dB) - loss at ``d0_m`` (dB).
    """
    return rssi_d0_dbm - path_loss_db(distance_m, d0_m, exponent)


def snr_db(rssi_dbm, noise_floor_dbm: float = -95.0):
    """Signal-to-noise ratio in dB: RSSI above the noise floor."""
    return rssi_dbm - noise_floor_dbm


# --- shadowing ---------------------------------------------------------------


class CorrelatedShadowing:
    """Log-normal shadowing along a path, one movement at a time.

    Gudmundson's model: a zero-mean Gaussian in dB with autocorrelation
    ``sigma^2 exp(-moved / d_corr)``. That process is first-order Markov, so
    each movement needs only the previous value, whatever its length.

    The correlation is over distance *travelled*. Driving back to an earlier
    spot gives a new value there, not the old one.
    """

    def __init__(self, sigma_db: float, d_corr_m: float, seed: Seed) -> None:
        if not 0.0 <= sigma_db < math.inf:
            raise ValueError("sigma_db must be finite and not negative")
        if not 0.0 < d_corr_m < math.inf:
            raise ValueError("d_corr_m must be finite and positive")
        self.sigma_db = float(sigma_db)
        self.d_corr_m = float(d_corr_m)
        self._rng = _generator(seed)
        self.value_db = self.sigma_db * self._rng.standard_normal()

    def step(self, moved_m: float) -> float:
        """Move ``moved_m`` metres and return the shadowing in dB there.

        Zero movement returns the same value and draws no random number, so
        how often a parked rover asks does not change what it sees later.
        """
        if not moved_m >= 0.0:
            raise ValueError("moved_m must not be negative or NaN")
        if moved_m > 0.0:
            exponent = -float(moved_m) / self.d_corr_m
            innovation_db = self.sigma_db * math.sqrt(-math.expm1(2.0 * exponent))
            self.value_db = (
                math.exp(exponent) * self.value_db + innovation_db * self._rng.standard_normal()
            )
        return self.value_db


def shadowing_path_db(travelled_m, sigma_db: float, d_corr_m: float, seed: Seed) -> np.ndarray:
    """Shadowing in dB at each point of a path.

    ``travelled_m`` is the distance driven so far at each point (an odometer
    reading, so it never decreases); steps need not be even. The result equals
    stepping a :class:`CorrelatedShadowing` with the same seed through the
    differences.
    """
    travelled = np.asarray(travelled_m, dtype=float)
    if travelled.ndim != 1:
        raise ValueError("travelled_m must be one-dimensional")
    moves = np.diff(travelled)
    if not np.all(moves >= 0.0):
        raise ValueError("travelled_m must not decrease or contain NaN")
    state = CorrelatedShadowing(sigma_db, d_corr_m, seed)
    if travelled.size == 0:
        return np.empty(0)
    return np.array([state.value_db] + [state.step(moved) for moved in moves.tolist()])


# --- fast fading -------------------------------------------------------------


def rician_power_gain(k_factor: float, size: int, seed: Seed) -> np.ndarray:
    """``size`` independent power gains (linear, mean 1) under Rician fading.

    ``k_factor`` is linear, not dB: line-of-sight power over scattered power.
    Zero means no line of sight, which is Rayleigh fading. Draws are
    independent of each other; correlation over time (Doppler) is not modelled.
    """
    if not 0.0 <= k_factor < math.inf:
        raise ValueError("k_factor must be finite and not negative")
    scattered = _generator(seed).standard_normal((size, 2)) * math.sqrt(0.5 / (k_factor + 1.0))
    line_of_sight = math.sqrt(k_factor / (k_factor + 1.0))
    return (scattered[:, 0] + line_of_sight) ** 2 + scattered[:, 1] ** 2


def rayleigh_power_gain(size: int, seed: Seed) -> np.ndarray:
    """Power gains (linear, mean 1) with no line of sight: Rician with K = 0."""
    return rician_power_gain(0.0, size, seed)


def rician_fading_db(k_factor: float, size: int, seed: Seed) -> np.ndarray:
    """:func:`rician_power_gain` in dB, to add to an RSSI or an SNR.

    The mean is 0 dB only as power; the average of the dB values is below zero
    (about -2.5 dB for Rayleigh).
    """
    return 10.0 * np.log10(rician_power_gain(k_factor, size, seed))


# --- packet error rate -------------------------------------------------------


@dataclass(frozen=True)
class PerCurve:
    """Logistic packet-error curve: 50% error at ``snr50_db``, ``width_db`` wide."""

    snr50_db: float
    width_db: float


MODULATIONS: Mapping[str, PerCurve] = MappingProxyType(
    {
        "qpsk_coded": PerCurve(snr50_db=-9.0, width_db=1.0),
        "bpsk": PerCurve(snr50_db=2.0, width_db=1.0),
        "qpsk": PerCurve(snr50_db=5.0, width_db=1.0),
        "16qam": PerCurve(snr50_db=12.0, width_db=1.0),
        "64qam": PerCurve(snr50_db=18.0, width_db=1.0),
    }
)
"""Notional curves. The order and rough spacing are textbook; the numbers are
round values chosen for simulation and do not describe any real radio, coding
rate or packet size.

``qpsk_coded`` stands for the strongly coded QPSK a cellular link falls back to
at its lowest rate, which still delivers most packets below 0 dB: the curve
gives about 9% error at -6.7 dB. The other four are uncoded and suit a link
with no coding gain; at the SNR an LTE modem reports near the cell edge they
would lose nearly everything."""


def packet_error_rate(snr_db, modulation: str):
    """Notional packet error rate (0..1) at an SNR, for one of ``MODULATIONS``.

    ``1 / (1 + exp((snr - snr50) / width))``: it falls monotonically from 1 to
    0. See ``MODULATIONS`` for why this is not a claim about a real radio.
    """
    if modulation not in MODULATIONS:
        raise ValueError(f"unknown modulation {modulation!r}; use one of {', '.join(MODULATIONS)}")
    curve = MODULATIONS[modulation]
    margin = (np.asarray(snr_db, dtype=float) - curve.snr50_db) / curve.width_db
    return 1.0 / (1.0 + np.exp(np.clip(margin, -500.0, 500.0)))


# --- Gilbert-Elliott loss ----------------------------------------------------


@dataclass(frozen=True)
class GEParams:
    """Gilbert-Elliott parameters, all fractions 0..1, in ``tc netem`` terms.

    ``p`` = P(good -> bad), ``r`` = P(bad -> good), both per packet;
    ``h`` = P(delivered | bad), ``k`` = P(delivered | good).

    ``h`` and ``k`` are delivery probabilities. ``tc ... loss gemodel`` takes
    the losses instead: ``p r 1-h 1-k``.
    """

    p: float
    r: float
    h: float
    k: float

    def __post_init__(self) -> None:
        for name in ("p", "r", "h", "k"):
            if not 0.0 <= getattr(self, name) <= 1.0:
                raise ValueError(f"{name} must be a fraction between 0 and 1")


def ge_mean_loss(params: GEParams) -> float:
    """Long-run fraction of packets lost.

    With ``p = r = 0`` the state never changes, and it starts good.
    """
    moves = params.p + params.r
    bad = params.p / moves if moves > 0.0 else 0.0
    return bad * (1.0 - params.h) + (1.0 - bad) * (1.0 - params.k)


class GilbertElliottLoss:
    """Seeded packet-loss generator with the order of events netem uses.

    It starts in the good state. Each packet is lost or delivered according to
    the current state, and then the state may change. The sequence does not
    depend on how the packets are split between calls.
    """

    def __init__(self, params: GEParams, seed: Seed) -> None:
        self.params = params
        self._rng = _generator(seed)
        self._bad = False

    def lost(self) -> bool:
        """Whether the next packet is lost."""
        return bool(self.take(1)[0])

    def take(self, packets: int) -> np.ndarray:
        """The next ``packets`` outcomes as booleans, True for lost."""
        if packets == 0:
            return np.zeros(0, dtype=bool)
        params = self.params
        fate, move = self._rng.random((packets, 2)).T
        # One draw decides the move from either state. Below both p and r it
        # swaps the states; between them it forces one state whatever came
        # before. So a state is the last forced one, flipped once per swap since.
        swap = move < min(params.p, params.r)
        forced = (move < max(params.p, params.r)) & ~swap
        swaps = np.cumsum(swap)
        last_forced = np.maximum.accumulate(np.where(forced, np.arange(packets), -1))
        since_start = last_forced < 0
        base = np.where(since_start, self._bad, params.p > params.r)
        swaps_since = swaps - np.where(since_start, 0, swaps[last_forced])
        after = base ^ (swaps_since % 2 == 1)
        bad = np.concatenate([[self._bad], after[:-1]])
        self._bad = bool(after[-1])
        return fate >= np.where(bad, params.h, params.k)


def ge_losses(params: GEParams, packets: int, seed: Seed) -> np.ndarray:
    """``packets`` outcomes as booleans, True for lost."""
    return GilbertElliottLoss(params, seed).take(packets)


# --- Gilbert-Elliott fit -----------------------------------------------------

# Parameters are arrays (p, r, h, k) here, and the good state has index 0.
_FLOOR = 1e-9
_TRIAL_CYCLES = 3
_MAX_CYCLES = 200
_TOLERANCE = 1e-5


def fit_ge(losses) -> GEParams:
    """Maximum-likelihood Gilbert-Elliott parameters of a loss sequence.

    ``losses`` is a one-dimensional sequence in sending order: true or 1 for a
    lost packet, false or 0 for a delivered one. Anything else, or an empty
    sequence, raises ``ValueError``. ``h`` and ``k`` need no prior knowledge;
    the states are treated as hidden and estimated by expectation-maximisation.

    **Independent loss.** When the sequence does not show two states (the fit
    beats plain independent loss by less than the Bayesian information
    criterion asks for three more parameters), the result is independent loss
    at the observed rate: ``p = rate, r = 1 - rate, h = 0, k = 1``. This covers
    very short sequences, all delivered (``p = 0, r = 1``) and all lost
    (``p = 1, r = 0``). ``p + r = 1`` exactly therefore means "no bursts found",
    not a measured burst length.

    **What the data cannot tell.** The mean loss is well determined once the
    sequence has gone into the bad state and out of it again. A sequence that
    begins or ends in its only outage never shows one of the two changes, so
    that probability comes out as zero and the fitted link stays dead, or never
    fails, for ever: 1000 packets with 5% loss and then 120 lost ones are 15%
    observed and 100% fitted. ``RuntimeWarning`` is raised then. The parameters
    still fit the sequence best, but :func:`ge_mean_loss` of them means nothing;
    use the observed rate, or a longer recording.

    The four parameters are harder. The states are visible only through the
    correlation between packets, which decays as ``(1 - p - r)^lag``. With
    ``p + r`` near 1 there is none, and very different parameters describe the
    same sequence equally well. The same happens when ``h`` is close to ``k``,
    and when only a handful of bursts were seen: the relative error of ``p``
    and ``r`` is at best about one over the square root of the number of bad
    periods, so 10% takes several hundred of them.
    Trust ``h`` and ``k`` least in those cases. The states also have no labels
    of their own: "bad" is the one that loses more, so ``h <= k`` always.
    """
    observed = _binary(losses)
    packets = observed.size
    rate = float(observed.mean())
    independent = GEParams(p=rate, r=1.0 - rate, h=0.0, k=1.0)
    if rate in (0.0, 1.0):
        return independent
    sequence = _pack(observed)
    trials = [_maximise(start, sequence, _TRIAL_CYCLES) for start in _starting_points(observed)]
    best = max(trials, key=lambda trial: trial[1])[0]
    theta, log_likelihood = _maximise(best, sequence, _MAX_CYCLES)
    baseline = packets * (rate * math.log(rate) + (1.0 - rate) * math.log1p(-rate))
    if 2.0 * (log_likelihood - baseline) <= 3.0 * math.log(packets):
        return independent
    p, r, h, k = theta.tolist()
    # The best p and r are the expected number of changes over the packets that
    # could have changed, so a change that was seen once gives at least 1 here.
    if packets * min(p, r) < 0.5:
        warnings.warn(
            "the sequence enters or leaves its bad state only at an end: "
            f"observed loss {rate:.1%}, fitted parameters have another long-run loss",
            RuntimeWarning,
            stacklevel=2,
        )
    return GEParams(p, r, h, k) if h <= k else GEParams(r, p, k, h)


def _binary(losses) -> np.ndarray:
    values = np.asarray(losses)
    if values.ndim != 1 or values.size == 0:
        raise ValueError("losses must be a non-empty one-dimensional sequence")
    if values.dtype.kind not in "biuf" or not np.all((values == 0) | (values == 1)):
        raise ValueError("losses must contain only 0 (delivered) and 1 (lost)")
    return values.astype(bool)


# Symbols 0..255 are eight packets each, first packet in the highest bit.
_TAIL = 256
_PADDING = 257


@dataclass(frozen=True)
class _PackedLosses:
    """A loss sequence as symbols of eight packets, laid out for parallel work.

    ``blocks[t, b]`` is symbol t of block b; blocks follow each other in time.
    ``tail`` holds the last few packets, which form one shorter symbol of their
    own, and the space after it is padding.
    """

    blocks: np.ndarray
    tail: list[int]


def _starting_points(losses: np.ndarray) -> list[np.ndarray]:
    """Two rough estimates; EM only finds the nearest maximum of the likelihood.

    The first takes every loss as the bad state and counts runs. The second
    matches moments. Writing ``d`` for the difference in loss between the
    states, ``b`` for the share of time in the bad one and ``v = b (1 - b)``,
    lag-m covariance is ``d^2 v (1 - p - r)^m`` and the third moment of three
    consecutive packets is ``d^3 v (1 - 2b) (1 - p - r)^2``.
    """
    rate = losses.mean()
    entries = np.count_nonzero(~losses[:-1] & losses[1:])
    exits = np.count_nonzero(losses[:-1] & ~losses[1:])
    lost = np.count_nonzero(losses)
    runs = np.array([entries / (losses.size - lost), exits / lost, 0.01, 0.999])
    starts = [np.clip(runs, 1e-4, 1.0 - 1e-4)]

    lags = min(20, losses.size - 2)
    if lags < 2:
        return starts
    x = losses - rate
    covariance = np.array([np.mean(x[:-lag] * x[lag:]) for lag in range(1, lags + 1)])
    power = float(np.sum(covariance[:-1] ** 2))
    if power == 0.0:
        return starts
    decay = float(np.sum(covariance[1:] * covariance[:-1])) / power
    if not 0.0 < abs(decay) < 1.0:
        return starts
    spread = covariance[0] / decay
    if spread <= 0.0:
        return starts
    skew = float(np.mean(x[:-2] * x[1:-1] * x[2:])) / (covariance[0] * decay)
    difference = math.sqrt(skew**2 + 4.0 * spread)
    bad = 0.5 * (1.0 - skew / difference)
    good_loss = rate - difference * bad
    moments = np.array(
        [
            bad * (1.0 - decay),
            (1.0 - bad) * (1.0 - decay),
            1.0 - good_loss - difference,
            1.0 - good_loss,
        ]
    )
    return [*starts, np.clip(moments, 1e-4, 1.0 - 1e-4)]


def _maximise(theta: np.ndarray, sequence: _PackedLosses, cycles: int) -> tuple[np.ndarray, float]:
    """Run EM to convergence with SQUAREM extrapolation (Varadhan and Roland, 2008).

    Plain EM needs hundreds of small steps when the states are well hidden. Two
    of them show the direction and how fast the steps shrink, which predicts
    where they lead. A prediction that lowers the likelihood is dropped, so the
    likelihood still never falls.
    """
    first, value = _em_step(theta, sequence)
    for _ in range(cycles):
        second, first_value = _em_step(first, sequence)
        start = _logit(theta)
        change = _logit(first) - start
        curvature = _logit(second) - _logit(first) - change
        length = math.sqrt(float(change @ change) / max(float(curvature @ curvature), 1e-30))
        length = min(max(length, 1.0), 100.0)
        jump = _from_logit(start + 2.0 * length * change + length**2 * curvature)
        after_jump, new_value = _em_step(jump, sequence)
        if new_value >= first_value:
            theta, first = jump, after_jump
        else:
            theta = second
            first, new_value = _em_step(second, sequence)
        gain, value = new_value - value, new_value
        if gain < _TOLERANCE:
            break
    return theta, value


def _logit(theta: np.ndarray) -> np.ndarray:
    return np.log(theta) - np.log1p(-theta)


def _from_logit(values: np.ndarray) -> np.ndarray:
    return np.clip(1.0 / (1.0 + np.exp(-np.clip(values, -50.0, 50.0))), _FLOOR, 1.0 - _FLOOR)


def _pack(losses: np.ndarray) -> _PackedLosses:
    whole = losses.size // 8
    symbols = np.packbits(losses[: 8 * whole]).astype(np.intp)
    length = math.isqrt(whole) + 1
    count = whole // length + 1
    padded = np.full(length * count, _PADDING, dtype=np.intp)
    padded[:whole] = symbols
    padded[whole] = _TAIL
    return _PackedLosses(padded.reshape(count, length).T, losses[8 * whole :].astype(int).tolist())


def _symbol_tables(theta: np.ndarray, tail: list[int]) -> tuple[np.ndarray, np.ndarray]:
    """Transfer matrix and event counts of every symbol.

    ``matrices[s, i, j]`` = P(the packets of s, final state j | initial state i).
    ``events[s, e, i, j]`` is the same sum over hidden paths with each path
    weighted by how often event e happens on it. The events are (state, lost,
    next state), numbered in binary. Both follow from the single packet by
    joining sequences: ``M(xy) = M(x) M(y)`` and ``E(xy) = E(x) M(y) + M(x) E(y)``.
    """
    p, r, h, k = theta
    move = np.array([[1.0 - p, p], [r, 1.0 - r]])
    fate = np.array([[k, h], [1.0 - k, 1.0 - h]])
    matrices = fate[:, :, None] * move
    events = np.zeros((2, 8, 2, 2))
    for lost in (0, 1):
        for i in (0, 1):
            for j in (0, 1):
                events[lost, 4 * i + 2 * lost + j, i, j] = matrices[lost, i, j]

    tail_matrix, tail_events = np.eye(2), np.zeros((8, 2, 2))
    for lost in tail:
        tail_events = tail_events @ matrices[lost] + tail_matrix @ events[lost]
        tail_matrix = tail_matrix @ matrices[lost]

    for _ in range(3):  # 1 -> 2 -> 4 -> 8 packets
        size = len(matrices) ** 2
        left, right = matrices[:, None], matrices[None, :]
        joined = events[:, None] @ right[:, :, None] + left[:, :, None] @ events[None, :]
        matrices, events = (left @ right).reshape(size, 2, 2), joined.reshape(size, 8, 2, 2)
    return (
        np.concatenate([matrices, tail_matrix[None], np.eye(2)[None]]),
        np.concatenate([events, tail_events[None], np.zeros((1, 8, 2, 2))]),
    )


def _em_step(theta: np.ndarray, sequence: _PackedLosses) -> tuple[np.ndarray, float]:
    """One EM update, and the log-likelihood of the parameters it started from.

    This is the exact forward-backward recursion, not an approximation at the
    block edges. Each block first computes the 2x2 matrix that takes any
    distribution at its start to its end; a short loop over blocks chains those
    to get the true distributions at every edge. All blocks advance together,
    so for n packets the Python loops run about sqrt(n / 8) times, not n.

    The first packet's state is unknown and taken as equally likely either way.
    """
    theta = np.clip(theta, _FLOOR, 1.0 - _FLOOR)
    matrices, events = _symbol_tables(theta, sequence.tail)
    blocks = sequence.blocks
    length, count = blocks.shape
    steps = matrices[blocks].transpose(0, 2, 3, 1)

    # prefix[t, i, j]: from state i at the block's start to state j at t, scaled.
    prefix = np.empty((length + 1, 2, 2, count))
    prefix[0] = np.eye(2)[:, :, None]
    scales = np.empty((length, count))
    for t in range(length):
        now, step = prefix[t], steps[t]
        after = now[:, 0, None] * step[0] + now[:, 1, None] * step[1]
        scales[t] = after.sum(axis=(0, 1))
        prefix[t + 1] = after / scales[t]
    log_likelihood = float(np.log(scales).sum())

    entry = np.empty((count, 2))
    leaving = np.empty((count, 2))
    whole = prefix[length].transpose(2, 0, 1).tolist()
    good, bad = 0.5, 0.5
    for b, ((gg, gb), (bg, bb)) in enumerate(whole):
        entry[b] = good, bad
        good, bad = good * gg + bad * bg, good * gb + bad * bb
        total = good + bad
        log_likelihood += math.log(total)
        good, bad = good / total, bad / total
    good, bad = 1.0, 1.0
    for b in range(count - 1, -1, -1):
        leaving[b] = good, bad
        (gg, gb), (bg, bb) = whole[b]
        good, bad = gg * good + gb * bad, bg * good + bb * bad
        total = good + bad
        good, bad = good / total, bad / total

    forward = entry[:, 0] * prefix[:-1, 0] + entry[:, 1] * prefix[:-1, 1]
    backward = np.empty((length + 1, 2, count))
    backward[length] = leaving.T
    arriving = np.empty((length, 2, count))
    for t in range(length - 1, -1, -1):
        after, step = backward[t + 1], steps[t]
        arriving[t] = step[:, 0] * after[0] + step[:, 1] * after[1]
        backward[t] = arriving[t] / arriving[t].sum(axis=0)
    forward /= (forward * arriving).sum(axis=1, keepdims=True)

    # Expected number of times each (state, lost, next state) happened.
    flat = blocks.ravel()
    expected = np.zeros(8)
    for i in (0, 1):
        for j in (0, 1):
            ends = (forward[:, i] * backward[1:, j]).ravel()
            expected += np.bincount(flat, ends, minlength=len(events)) @ events[:, :, i, j]
    counts = expected.reshape(2, 2, 2)
    visits = np.maximum(counts.sum(axis=(1, 2)), 1e-300)
    updated = np.array(
        [
            counts[0, :, 1].sum() / visits[0],
            counts[1, :, 0].sum() / visits[1],
            counts[1, 0].sum() / visits[1],
            counts[0, 0].sum() / visits[0],
        ]
    )
    return np.clip(updated, _FLOOR, 1.0 - _FLOOR), log_likelihood
