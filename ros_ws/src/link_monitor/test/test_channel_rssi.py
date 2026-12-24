"""RSSI from the channel model along the rover's own simulated path (FR-4.5)."""

import inspect
import math
from dataclasses import replace

import numpy as np
import pytest
from link_monitor import channel_model
from link_monitor.channel_rssi import (
    SHADOWING_STEPS_PER_D_CORR,
    ChannelRssi,
    RssiSettings,
    make_rssi,
)
from link_monitor.core import MonitorCore
from link_monitor.rssi_model import RssiModel

SETTINGS = RssiSettings(rssi_source="channel-model")
NO_FADING = RssiSettings(rssi_source="channel-model", rician_k=1e12)


def _drive(settings=SETTINGS, seed=7, samples_per_position=1, metres=200, spacing_m=0.5):
    """RSSI samples along a straight drive, ``samples_per_position`` at each point."""
    core = MonitorCore("rover", rssi=make_rssi(settings, seed=seed))
    series = []
    for index in range(int(metres / spacing_m) + 1):
        core.on_rover_state(index * spacing_m, 0.0)
        for _ in range(samples_per_position):
            sample = core.quality(index)
        series.append(sample.rssi_dbm)
    return series


def test_same_seed_gives_the_same_series():
    assert _drive(seed=7) == _drive(seed=7)
    assert _drive(seed=7) != _drive(seed=8)


def test_seed_comes_from_the_environment(monkeypatch):
    monkeypatch.setenv("RL_SEED", "7")
    from_environment = _drive(seed=None)
    assert from_environment == _drive(seed=7)


def test_mean_follows_the_path_loss():
    settings = RssiSettings(
        rssi_source="channel-model",
        rssi_d0_dbm=-30.0,
        path_loss_exponent=2.0,
        shadowing_sigma_db=0.0,
        rician_k=1e12,
    )
    rssi = make_rssi(replace(settings, d0_m=10.0), seed=1)
    assert rssi.rssi_dbm(100.0) == pytest.approx(-50.0, abs=1e-3)
    rssi = make_rssi(settings, seed=1)
    for x, expected in ((0.0, -30.0), (1.0, -30.0), (10.0, -50.0), (100.0, -70.0)):
        rssi.on_position(x, 0.0)
        assert rssi.rssi_dbm(x) == pytest.approx(expected, abs=1e-3)


def test_shadowing_is_the_models_along_the_distance_travelled():
    """The host can compute the same shadowing from the planned path and the seed."""
    step_m = NO_FADING.shadowing_d_corr_m / SHADOWING_STEPS_PER_D_CORR
    travelled = np.arange(200) * step_m
    expected = channel_model.mean_rssi_dbm(travelled) + channel_model.shadowing_path_db(
        travelled,
        NO_FADING.shadowing_sigma_db,
        NO_FADING.shadowing_d_corr_m,
        seed=7,
    )
    actual = _drive(NO_FADING, metres=199 * step_m, spacing_m=step_m)
    assert actual == pytest.approx(expected.tolist(), abs=1e-3)


def test_parked_rover_does_not_change_the_shadowing_to_come():
    assert _drive(NO_FADING, samples_per_position=25) == pytest.approx(_drive(NO_FADING), abs=1e-3)


def test_rate_of_position_messages_does_not_change_the_shadowing():
    """Telemetry is thinned on a poor link; the drive stays the same drive."""
    dense = _drive(NO_FADING, spacing_m=0.25)
    sparse = _drive(NO_FADING, spacing_m=2.0)
    assert dense[::8] == pytest.approx(sparse, abs=1e-3)


def test_driving_back_counts_as_distance_travelled():
    core = MonitorCore("rover", rssi=make_rssi(NO_FADING, seed=7))
    seen = []
    for x in (50.0, 150.0, 50.0):
        core.on_rover_state(x, 0.0)
        seen.append(core.quality(0).rssi_dbm)
    assert seen[0] != pytest.approx(seen[2], abs=0.1)


def test_a_curve_counts_with_both_coordinates():
    """The same distance driven, once along x and once along y."""
    along = []
    for direction in ((1.0, 0.0), (0.0, 1.0)):
        core = MonitorCore("rover", rssi=make_rssi(NO_FADING, seed=7))
        for metres in range(101):
            core.on_rover_state(metres * direction[0], metres * direction[1])
        along.append(core.quality(0).rssi_dbm)
    assert along[0] == pytest.approx(along[1], abs=1e-3)


def test_fading_and_shadowing_do_not_share_random_numbers():
    shadowing, fading = [], []
    for seed in range(400):
        rssi = make_rssi(replace(SETTINGS, shadowing_d_corr_m=1.0), seed=seed)
        rssi.on_position(0.0, 0.0)
        rssi.on_position(0.05, 0.0)
        shadowing.append(rssi._shadowing.value_db)
        fading.append(rssi.rssi_dbm(1.0) + 40.0 - shadowing[-1])
    assert abs(np.corrcoef(shadowing, fading)[0, 1]) < 0.2


def test_fading_varies_between_samples_of_a_parked_rover():
    rssi = make_rssi(SETTINGS, seed=7)
    gains = np.array([rssi.rssi_dbm(1.0) for _ in range(20_000)])
    power = 10.0 ** (gains / 10.0)
    k = SETTINGS.rician_k
    assert np.std(power) / np.mean(power) == pytest.approx(math.sqrt(1 + 2 * k) / (1 + k), rel=0.05)


def test_an_unknown_distance_gives_no_value_and_does_not_stop_the_monitor():
    core = MonitorCore("rover", rssi=make_rssi(SETTINGS, seed=7))
    core.on_rover_state(math.nan, 0.0)
    assert math.isnan(core.quality(0).rssi_dbm)
    core.on_rover_state(10.0, 0.0)
    assert math.isfinite(core.quality(1).rssi_dbm)


def test_a_position_that_is_not_a_number_is_ignored():
    rssi = make_rssi(NO_FADING, seed=7)
    rssi.on_position(10.0, 0.0)
    before = rssi.rssi_dbm(10.0)
    rssi.on_position(math.nan, 0.0)
    rssi.on_position(math.inf, 0.0)
    rssi.on_position(10.0, 0.0)
    assert rssi.rssi_dbm(10.0) == pytest.approx(before, abs=1e-3)


@pytest.mark.parametrize(
    ("source", "kind", "label"),
    [
        ("legacy", RssiModel, "simulated"),
        ("channel-model", ChannelRssi, "simulated:channel-model"),
    ],
)
def test_label_in_the_sample_and_in_the_log(source, kind, label):
    rssi = make_rssi(RssiSettings(rssi_source=source), seed=1)
    sample = MonitorCore("rover", rssi=rssi).quality(0)
    assert type(rssi) is kind
    assert sample.rssi_source == label
    assert sample.record()["rssi_source"] == label


def test_legacy_values_are_unchanged():
    """Recorded with seed 42 before there was a second source."""
    core = MonitorCore("rover", rssi=make_rssi(RssiSettings(), seed=42))
    series = []
    for distance_m in (0.0, 0.0, 3.0, 5.0, 50.0, 600.0):
        core.on_rover_state(distance_m, 0.0)
        series.append(core.quality(0).rssi_dbm)
    assert series == pytest.approx(
        [
            -39.390565840491135,
            -42.07996821248099,
            -51.381371485817965,
            -56.991060684290076,
            -89.77426049438017,
            -117.614442774083,
        ],
        abs=1e-9,
    )


def test_path_loss_defaults_are_the_models():
    defaults = inspect.signature(channel_model.mean_rssi_dbm).parameters
    assert SETTINGS.rssi_d0_dbm == defaults["rssi_d0_dbm"].default
    assert SETTINGS.d0_m == defaults["d0_m"].default
    assert SETTINGS.path_loss_exponent == defaults["exponent"].default


@pytest.mark.parametrize("source", ["legacy", "channel-model"])
@pytest.mark.parametrize(
    ("name", "value"),
    [
        ("rssi_d0_dbm", math.inf),
        ("d0_m", 0.0),
        ("path_loss_exponent", -0.1),
        ("shadowing_sigma_db", -1.0),
        ("shadowing_d_corr_m", 0.0),
        ("rician_k", -1.0),
        ("rician_k", math.nan),
        ("rician_k", True),
    ],
)
def test_bad_channel_settings_are_refused(source, name, value):
    with pytest.raises(ValueError, match=name):
        RssiSettings(**{"rssi_source": source, name: value})


@pytest.mark.parametrize("value", ["", "Legacy", "channel_model", None])
def test_unknown_source_is_refused(value):
    with pytest.raises(ValueError, match="rssi_source"):
        RssiSettings(rssi_source=value)
