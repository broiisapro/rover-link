"""The simulated RSSI model (FR-1.13)."""

import pytest
from link_monitor import rssi_model
from link_monitor.rssi_model import RssiModel


def test_seed_makes_the_noise_reproducible():
    first = RssiModel(seed=1234)
    second = RssiModel(seed=1234)
    samples_first = [first.rssi_dbm(50.0) for _ in range(5)]
    samples_second = [second.rssi_dbm(50.0) for _ in range(5)]
    assert samples_first == samples_second

    different = RssiModel(seed=4321)
    assert [different.rssi_dbm(50.0) for _ in range(5)] != samples_first


def test_mean_path_loss_defaults():
    model = RssiModel(seed=1)
    assert model.mean_dbm(1.0) == pytest.approx(-40.0)
    assert model.mean_dbm(10.0) == pytest.approx(-67.0)
    assert model.mean_dbm(100.0) == pytest.approx(-94.0)


def test_distance_is_clamped_to_d0():
    model = RssiModel(seed=1)
    assert model.mean_dbm(0.0) == pytest.approx(model.mean_dbm(model.d0_m))
    noiseless = RssiModel(sigma_db=0.0, seed=1)
    assert noiseless.rssi_dbm(0.0) == pytest.approx(noiseless.rssi_dbm(model.d0_m))


def test_source_is_labelled_simulated():
    assert RssiModel.source == "simulated"
    assert rssi_model.SOURCE_SIMULATED == "simulated"


def test_seed_comes_from_environment(monkeypatch):
    monkeypatch.setenv("RL_SEED", "777")
    assert rssi_model.seed_from_env() == 777
    monkeypatch.setenv("RL_SEED", "not-a-number")
    assert rssi_model.seed_from_env() == rssi_model.DEFAULT_SEED
    monkeypatch.delenv("RL_SEED")
    assert rssi_model.seed_from_env() == rssi_model.DEFAULT_SEED


def test_configurable_parameters():
    model = RssiModel(p0_dbm=-30.0, d0_m=2.0, path_loss_exponent=2.0, sigma_db=0.0, seed=1)
    assert model.rssi_dbm(2.0) == pytest.approx(-30.0)
    assert model.rssi_dbm(20.0) == pytest.approx(-50.0)
