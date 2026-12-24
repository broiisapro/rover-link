"""Channel models: checked against closed forms, not against themselves."""

from __future__ import annotations

import ast
import dataclasses
import math
import sys
import warnings
from pathlib import Path

import numpy as np
import pytest
import yaml
from rover_link_harness.channel import models
from rover_link_harness.channel.models import (
    MODULATIONS,
    CorrelatedShadowing,
    GEParams,
    GilbertElliottLoss,
    fit_ge,
    ge_losses,
    ge_mean_loss,
    mean_rssi_dbm,
    packet_error_rate,
    path_loss_db,
    rayleigh_power_gain,
    rician_fading_db,
    rician_power_gain,
    shadowing_path_db,
    snr_db,
)

REPO_ROOT = Path(__file__).resolve().parents[2]
SEEDS = [1, 2, 3, 4, 5]


# --- path loss and SNR -------------------------------------------------------


def test_mean_rssi_known_values():
    assert mean_rssi_dbm(1.0, rssi_d0_dbm=-40.0, d0_m=1.0, exponent=2.7) == pytest.approx(-40.0)
    assert mean_rssi_dbm(100.0, rssi_d0_dbm=-40.0, d0_m=1.0, exponent=2.0) == pytest.approx(-80.0)
    assert mean_rssi_dbm(50.0, rssi_d0_dbm=-55.0, d0_m=5.0, exponent=3.0) == pytest.approx(-85.0)


def test_defaults_are_the_documented_ones():
    """The mobility scenarios and the monitor's RSSI use the same numbers."""
    assert mean_rssi_dbm(1.0) == -40.0
    assert mean_rssi_dbm(10.0) == pytest.approx(-67.0)
    assert path_loss_db(10.0) == pytest.approx(27.0)
    assert snr_db(-95.0) == 0.0


def test_distance_below_d0_is_clamped():
    at_d0 = mean_rssi_dbm(2.0, rssi_d0_dbm=-40.0, d0_m=2.0, exponent=2.7)
    np.testing.assert_array_equal(
        mean_rssi_dbm(np.array([0.0, 0.5, 2.0]), rssi_d0_dbm=-40.0, d0_m=2.0, exponent=2.7),
        np.full(3, at_d0),
    )
    assert path_loss_db(0.0, d0_m=2.0, exponent=2.7) == 0.0


@pytest.mark.parametrize(
    "kwargs",
    [
        {"distance_m": -1.0},
        {"distance_m": math.nan},
        {"distance_m": 1.0, "d0_m": 0.0},
        {"distance_m": 1.0, "exponent": -1.0},
    ],
)
def test_path_loss_rejects_bad_input(kwargs):
    with pytest.raises(ValueError):
        path_loss_db(**kwargs)


def test_snr_is_rssi_above_the_noise_floor():
    assert snr_db(-70.0, noise_floor_dbm=-95.0) == pytest.approx(25.0)
    np.testing.assert_allclose(
        snr_db(np.array([-70.0, -100.0]), noise_floor_dbm=-95.0), [25.0, -5.0]
    )


@pytest.mark.parametrize("seed", SEEDS)
@pytest.mark.parametrize("exponent", [2.0, 2.7, 3.5])
def test_path_loss_slope(seed, exponent):
    """The fitted slope is -10 n even with 4 dB of shadowing on every sample.

    Samples are 20 decorrelation distances apart, so they are independent. The
    slope's standard error is sigma / (sqrt(N) * sd(log10 d)) = 0.031 dB per
    decade, so 0.2 is more than six standard errors.
    """
    samples, sigma_db, d_corr_m = 50_000, 4.0, 10.0
    log_distance = np.linspace(1.0, 3.0, samples)
    shadowing = shadowing_path_db(
        np.arange(samples) * 20.0 * d_corr_m, sigma_db=sigma_db, d_corr_m=d_corr_m, seed=seed
    )
    rssi = mean_rssi_dbm(10.0**log_distance, exponent=exponent) + shadowing
    assert np.std(shadowing) == pytest.approx(sigma_db, rel=0.05)
    slope = np.polyfit(log_distance, rssi, 1)[0]
    assert slope == pytest.approx(-10.0 * exponent, abs=0.2)


# --- shadowing ---------------------------------------------------------------


@pytest.mark.parametrize("seed", SEEDS)
def test_shadowing_correlation_decays(seed):
    """Empirical autocorrelation follows exp(-lag / d_corr).

    100,000 samples 5 m apart at d_corr = 20 m hold roughly 25,000 independent
    values, so each correlation has a standard error below 0.01.
    """
    step_m, d_corr_m, sigma_db, samples = 5.0, 20.0, 6.0, 100_000
    shadowing = shadowing_path_db(
        np.arange(samples) * step_m, sigma_db=sigma_db, d_corr_m=d_corr_m, seed=seed
    )
    assert np.mean(shadowing) == pytest.approx(0.0, abs=0.25)
    assert np.std(shadowing) == pytest.approx(sigma_db, rel=0.04)
    for lag in (1, 2, 4, 8, 16):
        empirical = np.corrcoef(shadowing[:-lag], shadowing[lag:])[0, 1]
        assert empirical == pytest.approx(math.exp(-lag * step_m / d_corr_m), abs=0.04), lag


def test_shadowing_distance_and_strength_are_exact():
    """Tight enough to notice a distance 10% off or a spread 2% off.

    Five sequences together hold about 125,000 independent values: the standard
    error is about 0.003 for the correlation and 0.2% for the spread.
    """
    step_m, d_corr_m, sigma_db, samples = 5.0, 20.0, 6.0, 100_000
    paths = [
        shadowing_path_db(np.arange(samples) * step_m, sigma_db, d_corr_m, seed=seed)
        for seed in SEEDS
    ]
    # One decorrelation distance apart, where a wrong distance shows most.
    lag = int(d_corr_m / step_m)
    pairs = [np.corrcoef(path[:-lag], path[lag:])[0, 1] for path in paths]
    assert np.mean(pairs) == pytest.approx(math.exp(-1), abs=0.015)
    assert np.sqrt(np.mean(np.square(paths))) == pytest.approx(sigma_db, rel=0.01)


def test_shadowing_correlation_with_uneven_steps():
    """Over many paths, every pair of points correlates by the distance between them."""
    travelled_m = np.array([0.0, 1.0, 11.0, 15.0, 45.0])
    d_corr_m = 20.0
    rng = np.random.default_rng(7)
    paths = np.array(
        [shadowing_path_db(travelled_m, 4.0, d_corr_m, seed=rng) for _ in range(20_000)]
    )
    expected = np.exp(-np.abs(travelled_m[:, None] - travelled_m[None, :]) / d_corr_m)
    np.testing.assert_allclose(np.corrcoef(paths.T), expected, atol=0.04)
    np.testing.assert_allclose(paths.std(axis=0), 4.0, rtol=0.04)


@pytest.mark.parametrize("seed", SEEDS)
def test_shadowing_path_equals_incremental(seed):
    moves = np.random.default_rng(99).exponential(3.0, size=500)
    moves[::7] = 0.0
    travelled_m = np.concatenate([[0.0], np.cumsum(moves)])
    path = shadowing_path_db(travelled_m, sigma_db=5.0, d_corr_m=12.0, seed=seed)
    state = CorrelatedShadowing(sigma_db=5.0, d_corr_m=12.0, seed=seed)
    incremental = [state.value_db] + [state.step(moved) for moved in np.diff(travelled_m)]
    np.testing.assert_array_equal(path, incremental)


def test_shadowing_standing_still_keeps_the_value():
    """However often a parked rover asks, neither this value nor the next one changes."""
    parked = CorrelatedShadowing(sigma_db=5.0, d_corr_m=12.0, seed=3)
    moving = CorrelatedShadowing(sigma_db=5.0, d_corr_m=12.0, seed=3)
    first = parked.value_db
    assert [parked.step(0.0) for _ in range(10)] == [first] * 10
    assert parked.step(4.0) == moving.step(4.0) != first


def test_shadowing_edge_cases():
    assert shadowing_path_db([], 4.0, 10.0, seed=1).shape == (0,)
    np.testing.assert_array_equal(shadowing_path_db([0.0, 5.0], 0.0, 10.0, seed=1), [0.0, 0.0])
    with pytest.raises(ValueError):
        shadowing_path_db([0.0, 5.0, 4.0], 4.0, 10.0, seed=1)
    with pytest.raises(ValueError):
        CorrelatedShadowing(-1.0, 10.0, seed=1)
    with pytest.raises(ValueError):
        CorrelatedShadowing(4.0, 0.0, seed=1)
    with pytest.raises(ValueError):
        CorrelatedShadowing(4.0, 10.0, seed=1).step(-0.1)
    with pytest.raises(ValueError):
        CorrelatedShadowing(4.0, 10.0, seed=1).step(math.nan)


# --- fast fading -------------------------------------------------------------


@pytest.mark.parametrize("seed", SEEDS)
@pytest.mark.parametrize("k_factor", [0.0, 1.0, 5.0, 20.0])
def test_rician_power_mean_and_variance(seed, k_factor):
    gain = rician_power_gain(k_factor, 400_000, seed=seed)
    assert gain.min() >= 0.0
    assert gain.mean() == pytest.approx(1.0, abs=0.01)
    variance = (1.0 + 2.0 * k_factor) / (1.0 + k_factor) ** 2
    assert gain.var() == pytest.approx(variance, rel=0.03)


def test_rayleigh_is_rician_without_line_of_sight():
    gain = rayleigh_power_gain(400_000, seed=11)
    np.testing.assert_array_equal(gain, rician_power_gain(0.0, 400_000, seed=11))
    # Rayleigh power is exponential with mean 1.
    for threshold in (0.1, 1.0, 3.0):
        assert np.mean(gain > threshold) == pytest.approx(math.exp(-threshold), abs=0.005)


def test_fading_db_is_ten_log_ten_of_the_gain():
    np.testing.assert_allclose(
        rician_fading_db(4.0, 1000, seed=5), 10.0 * np.log10(rician_power_gain(4.0, 1000, seed=5))
    )


@pytest.mark.parametrize("k_factor", [-0.1, math.nan, math.inf])
def test_fading_rejects_bad_k_factor(k_factor):
    with pytest.raises(ValueError):
        rician_power_gain(k_factor, 10, seed=1)


# --- packet error rate -------------------------------------------------------


@pytest.mark.parametrize("modulation", sorted(MODULATIONS))
def test_per_is_bounded_and_monotonic(modulation):
    snr = np.linspace(-200.0, 200.0, 4001)
    per = packet_error_rate(snr, modulation)
    assert np.all((per >= 0.0) & (per <= 1.0))
    assert np.all(np.diff(per) <= 0.0)
    assert per[0] == pytest.approx(1.0)
    assert per[-1] == pytest.approx(0.0, abs=1e-12)
    np.testing.assert_allclose(
        packet_error_rate(np.array([-math.inf, math.inf]), modulation), [1.0, 0.0], atol=1e-12
    )
    assert packet_error_rate(MODULATIONS[modulation].snr50_db, modulation) == pytest.approx(0.5)


def test_faster_modulations_need_more_snr():
    order = ["qpsk_coded", "bpsk", "qpsk", "16qam", "64qam"]
    assert sorted(MODULATIONS) == sorted(order)
    snr50 = [MODULATIONS[name].snr50_db for name in order]
    assert snr50 == sorted(set(snr50))
    for snr in (-10.0, 0.0, 10.0, 20.0):
        per = [packet_error_rate(snr, name) for name in order]
        assert all(lower < higher for lower, higher in zip(per, per[1:], strict=False)), snr


def test_coded_qpsk_works_below_zero_db():
    """About 10% error near -6.7 dB, where an uncoded link delivers almost nothing."""
    assert packet_error_rate(-6.7, "qpsk_coded") == pytest.approx(0.09, abs=0.01)
    assert packet_error_rate(-6.7, "bpsk") > 0.99


def test_unknown_modulation_is_an_error():
    with pytest.raises(ValueError, match="bpsk"):
        packet_error_rate(10.0, "256qam")


# --- Gilbert-Elliott generator -----------------------------------------------

GE_SETS = [
    GEParams(p=0.0278, r=0.25, h=0.0, k=0.999),  # ge10_b4 in configs/sweeps/full.yaml
    GEParams(p=0.01389, r=0.125, h=0.0, k=0.999),  # ge10_b8 in configs/sweeps/full.yaml
    GEParams(p=0.05, r=0.3, h=0.0, k=1.0),
    GEParams(p=0.02, r=0.1, h=0.3, k=0.99),
    GEParams(p=0.03, r=0.15, h=0.1, k=0.97),
]


def _ge_id(params):
    return f"p{params.p}-r{params.r}-h{params.h}-k{params.k}"


def test_ge_mean_loss_known_values():
    assert ge_mean_loss(GEParams(0.1, 0.4, 0.0, 1.0)) == pytest.approx(0.2)
    assert ge_mean_loss(GEParams(0.1, 0.4, 0.5, 0.9)) == pytest.approx(0.2 * 0.5 + 0.8 * 0.1)
    # p = r = 0 never leaves the good state it starts in, as in netem.
    assert ge_mean_loss(GEParams(0.0, 0.0, 0.0, 0.99)) == pytest.approx(0.01)


def test_ge_convention_matches_the_sweep_cells():
    """h and k are delivery probabilities: the sweep's own loss_pct only fits that reading."""
    sweep = yaml.safe_load((REPO_ROOT / "configs/sweeps/full.yaml").read_text(encoding="utf-8"))
    cells = [c for c in sweep["conditions"] if c.get("loss_model") == "gemodel"]
    assert len(cells) == 2
    for cell in cells:
        assert 100.0 * ge_mean_loss(GEParams(**cell["ge"])) == pytest.approx(
            cell["loss_pct"], abs=0.1
        )


@pytest.mark.parametrize("seed", SEEDS)
@pytest.mark.parametrize("params", GE_SETS, ids=_ge_id)
def test_ge_empirical_loss_matches_the_formula(params, seed):
    """Within five standard errors, counting the correlation between packets."""
    packets = 400_000
    expected = ge_mean_loss(params)
    decay = 1.0 - params.p - params.r
    bad = params.p / (params.p + params.r)
    covariance = bad * (1.0 - bad) * (params.k - params.h) ** 2 * decay / (1.0 - decay)
    error = math.sqrt((expected * (1.0 - expected) + 2.0 * covariance) / packets)
    losses = ge_losses(params, packets, seed=seed)
    assert losses.dtype == bool
    assert losses.mean() == pytest.approx(expected, abs=5.0 * error)


def _run_lengths(losses):
    padded = np.concatenate([[0], losses.astype(np.int8), [0]])
    edges = np.diff(padded)
    return np.flatnonzero(edges == -1) - np.flatnonzero(edges == 1)


@pytest.mark.parametrize("seed", SEEDS)
@pytest.mark.parametrize("r", [0.125, 0.25, 0.5])
def test_ge_mean_burst_length(seed, r):
    bursts = _run_lengths(ge_losses(GEParams(p=0.02, r=r, h=0.0, k=1.0), 400_000, seed=seed))
    assert bursts.mean() == pytest.approx(1.0 / r, rel=0.06)


def test_ge_starts_good_and_loses_by_state():
    """The state decides this packet's fate first and moves afterwards, as in netem."""
    alternating = GEParams(p=1.0, r=1.0, h=0.0, k=1.0)
    assert ge_losses(alternating, 6, seed=1).tolist() == [False, True] * 3
    assert not ge_losses(GEParams(0.0, 1.0, 0.0, 1.0), 100, seed=1).any()
    assert ge_losses(GEParams(1.0, 0.0, 0.0, 1.0), 100, seed=1).tolist() == [False] + [True] * 99


def test_ge_generator_is_the_same_in_any_chunking():
    params = GE_SETS[3]
    whole = ge_losses(params, 1000, seed=8)
    chunked = GilbertElliottLoss(params, seed=8)
    parts = [chunked.take(n) for n in (0, 1, 499, 300)] + [[chunked.lost() for _ in range(200)]]
    np.testing.assert_array_equal(np.concatenate(parts), whole)


@pytest.mark.parametrize("field", ["p", "r", "h", "k"])
@pytest.mark.parametrize("value", [-0.01, 1.01, math.nan])
def test_ge_params_are_fractions(field, value):
    with pytest.raises(ValueError, match=field):
        dataclasses.replace(GE_SETS[0], **{field: value})


def test_ge_params_are_frozen():
    with pytest.raises(dataclasses.FrozenInstanceError):
        GE_SETS[0].p = 0.5


# --- Gilbert-Elliott fit -----------------------------------------------------


@pytest.mark.parametrize("seed", SEEDS)
@pytest.mark.parametrize("params", GE_SETS, ids=_ge_id)
def test_fit_ge_recovers_params(params, seed):
    fitted = fit_ge(ge_losses(params, 200_000, seed=seed))
    assert fitted.p == pytest.approx(params.p, rel=0.10)
    assert fitted.r == pytest.approx(params.r, rel=0.10)
    assert fitted.h == pytest.approx(params.h, abs=0.05)
    assert fitted.k == pytest.approx(params.k, abs=0.005)
    assert ge_mean_loss(fitted) == pytest.approx(ge_mean_loss(params), rel=0.05)


def _log_likelihood(losses, theta):
    """Textbook forward recursion, one packet at a time, first state unknown."""
    p, r, h, k = theta
    good, bad, total = 0.5, 0.5, 0.0
    for lost in losses:
        good *= 1.0 - k if lost else k
        bad *= 1.0 - h if lost else h
        good, bad = good * (1.0 - p) + bad * r, good * p + bad * (1.0 - r)
        total += math.log(good + bad)
        good, bad = good / (good + bad), bad / (good + bad)
    return total


@pytest.mark.parametrize("length", [1, 7, 8, 9, 64, 100, 1000, 1003])
def test_em_step_is_exact(length):
    """Packing and blocks change nothing: same likelihood, and the same EM update.

    For a Bernoulli parameter, EM moves by gradient * x (1 - x) / visits, where
    visits is the expected number of packets in the state it belongs to. So p
    and k must agree on visits to good, r and h on visits to bad, and the two
    must add up to every packet.
    """
    theta = np.array([0.2, 0.35, 0.15, 0.9])
    losses = np.random.default_rng(length).random(length) < 0.4
    updated, log_likelihood = models._em_step(theta, models._pack(losses))
    assert log_likelihood == pytest.approx(_log_likelihood(losses, theta), rel=1e-9)
    visits = []
    for index in range(4):
        nudge = np.where(np.arange(4) == index, 1e-5, 0.0)
        gradient = (
            _log_likelihood(losses, theta + nudge) - _log_likelihood(losses, theta - nudge)
        ) / 2e-5
        if length > 1:
            x = theta[index]
            visits.append(gradient * x * (1.0 - x) / (updated[index] - x))
    if length > 1:
        p_visits, r_visits, h_visits, k_visits = visits
        assert p_visits == pytest.approx(k_visits, rel=1e-3)
        assert r_visits == pytest.approx(h_visits, rel=1e-3)
        assert p_visits + r_visits == pytest.approx(length, rel=1e-3)


def test_fit_ge_accepts_any_binary_sequence():
    losses = ge_losses(GE_SETS[0], 20_000, seed=2)
    expected = fit_ge(losses)
    assert fit_ge(losses.astype(int)) == expected
    assert fit_ge(losses.astype(float)) == expected
    assert fit_ge(losses.tolist()) == expected


@pytest.mark.parametrize(
    "losses",
    [[], [0, 1, 2], [0.0, 0.5], [0.0, math.nan], [[0, 1], [1, 0]], ["0", "1"]],
    ids=["empty", "two", "half", "nan", "two-dimensional", "text"],
)
def test_fit_ge_rejects_non_binary_input(losses):
    with pytest.raises(ValueError):
        fit_ge(losses)


@pytest.mark.parametrize("packets", [1, 2, 1000])
def test_fit_ge_all_delivered_or_all_lost(packets):
    assert fit_ge(np.zeros(packets, bool)) == GEParams(p=0.0, r=1.0, h=0.0, k=1.0)
    assert fit_ge(np.ones(packets, bool)) == GEParams(p=1.0, r=0.0, h=0.0, k=1.0)


@pytest.mark.parametrize("losses", [[0, 1], [1, 0, 0, 0], [0, 0, 1, 0, 0, 0, 0, 1, 0, 0]])
def test_fit_ge_short_sequence_keeps_the_loss_rate(losses):
    """Too few packets to show bursts: independent loss at the observed rate."""
    fitted = fit_ge(losses)
    rate = np.mean(losses)
    assert (fitted.p, fitted.r) == pytest.approx((rate, 1.0 - rate))
    assert (fitted.h, fitted.k) == (0.0, 1.0)


@pytest.mark.parametrize("seed", SEEDS)
def test_fit_ge_reports_independent_loss_as_independent(seed):
    losses = np.random.default_rng(seed).random(200_000) < 0.1
    fitted = fit_ge(losses)
    assert fitted.p + fitted.r == pytest.approx(1.0)
    assert ge_mean_loss(fitted) == pytest.approx(losses.mean())


@pytest.mark.parametrize("seed", SEEDS)
def test_fit_ge_finds_bursts_in_a_short_recording(seed):
    """A minute of packets is enough evidence; asking for much more would miss it."""
    params = GEParams(p=0.02, r=0.3, h=0.3, k=0.99)
    fitted = fit_ge(ge_losses(params, 3000, seed=seed))
    assert fitted.p + fitted.r < 0.9


def _with_an_outage(where):
    """1000 packets with 5% independent loss and 120 lost ones in a row."""
    losses = np.random.default_rng(3).random(1000) < 0.05
    return np.insert(losses, where, np.ones(120, bool))


@pytest.mark.parametrize("where", [0, 1000], ids=["starts", "ends"])
def test_fit_ge_warns_when_the_only_outage_is_at_an_end(where):
    losses = _with_an_outage(where)
    with pytest.warns(RuntimeWarning, match="only at an end"):
        fitted = fit_ge(losses)
    # Why it warns: this is nowhere near the 15% that were lost.
    assert abs(ge_mean_loss(fitted) - losses.mean()) > 0.08


def test_fit_ge_does_not_warn_about_an_outage_in_the_middle():
    losses = _with_an_outage(500)
    with warnings.catch_warnings():
        warnings.simplefilter("error")
        fitted = fit_ge(losses)
    assert ge_mean_loss(fitted) == pytest.approx(losses.mean(), abs=0.03)


# --- determinism and portability ---------------------------------------------


@pytest.mark.parametrize(
    "draw",
    [
        lambda seed: shadowing_path_db(np.arange(50.0), 4.0, 10.0, seed=seed),
        lambda seed: rician_power_gain(3.0, 50, seed=seed),
        lambda seed: ge_losses(GEParams(0.3, 0.4, 0.2, 0.9), 50, seed=seed),
    ],
    ids=["shadowing", "fading", "ge"],
)
def test_randomness_comes_only_from_the_seed(draw):
    np.testing.assert_array_equal(draw(5), draw(5))
    np.testing.assert_array_equal(draw(5), draw(np.random.default_rng(5)))
    assert not np.array_equal(draw(5), draw(6))
    with pytest.raises(TypeError, match="seed"):
        draw(None)


def test_models_import_only_numpy_and_the_standard_library():
    """The rover carries a copy of this file, where the harness is not installed."""
    tree = ast.parse(Path(models.__file__).read_text(encoding="utf-8"))
    imported = set()
    for node in ast.walk(tree):
        if isinstance(node, ast.Import):
            imported |= {alias.name.split(".")[0] for alias in node.names}
        elif isinstance(node, ast.ImportFrom):
            assert node.level == 0, "relative import"
            imported.add(node.module.split(".")[0])
    assert imported <= set(sys.stdlib_module_names) | {"numpy"}
