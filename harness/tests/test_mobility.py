"""Planned paths and the mobility scenarios built on them."""

import csv
import importlib.util
import math
import random
import sys

import numpy as np
import pytest
import yaml
from rover_link_harness.realism.path import planned_path
from rover_link_harness.realism.scenario import (
    SCENARIO_DIR,
    Scenario,
    Terrain,
    load_scenario,
    schedule,
)
from rover_link_harness.traces.manifest import REPO_ROOT
from rover_link_harness.traces.schedule import outage_windows, write_schedule

FILES = sorted(SCENARIO_DIR.glob("*.yaml"))
SCENARIOS = {path.stem: load_scenario(path) for path in FILES}
SEEDS = [1, 7, 42, 1234]
RECORDING = REPO_ROOT / "harness/tests/fixtures/realism/out_and_back_600m_seed42.csv"


def durations(nominal: list[float], turns: tuple[int, ...], seed: int) -> list[float]:
    """Segment lengths worked out here, apart from the code under test."""
    rng = random.Random(seed)
    draws = [rng.uniform(-0.5, 0.5) for _ in nominal]
    return [
        length if number in turns else length + draw
        for number, (length, draw) in enumerate(zip(nominal, draws, strict=True))
    ]


def changed(name: str, **changes) -> Scenario:
    return Scenario.model_validate(SCENARIOS[name].model_dump() | changes)


def loss_of(steps) -> np.ndarray:
    return np.array([step.loss_pct for step in steps])


def test_the_three_scenarios_are_there():
    assert set(SCENARIOS) == {"out_and_back_600m", "ridge_occlusion", "crater_descent"}
    assert all(name == scenario.name for name, scenario in SCENARIOS.items())
    # They differ in the drive and the terrain only, so they can be compared.
    assert len({scenario.channel for scenario in SCENARIOS.values()}) == 1
    assert len({scenario.link for scenario in SCENARIOS.values()}) == 1


@pytest.mark.parametrize("seed", SEEDS)
def test_scenario_outage_window_matches_geometry(seed):
    """The link is gone exactly while the plan has the rover on the crater floor."""
    stop, approach, *_ = durations([3, 20, 46, 20, 3], (), seed)
    # 2 m/s until the crater, then 1 m/s: the floor is from x = 60 to 66 m.
    enters_s = stop + approach + (60 - 2 * approach) / 1.0
    scenario = SCENARIOS["crater_descent"]

    [(start_ms, end_ms)] = outage_windows(schedule(scenario, seed), scenario.duration_s(seed))

    assert start_ms / 1000 == pytest.approx(enters_s, abs=0.051)
    assert end_ms / 1000 == pytest.approx(enters_s + 6, abs=0.051)


@pytest.mark.parametrize("seed", SEEDS)
def test_path_follows_the_drive(seed):
    stop, out, turn, back, _ = durations([3, 150, 10, 150, 3], (2,), seed)
    path = planned_path("out_and_back_600m", seed)

    assert path.at(stop) == path.at(0) == path.at(-1)
    halfway = path.at(stop + out / 2)
    assert (halfway.x_m, halfway.y_m) == (pytest.approx(out), 0)
    far = path.at(stop + out + turn)
    assert far.x_m == pytest.approx(2 * out)
    assert far.yaw_rad == pytest.approx(math.pi)
    end = path.at(path.duration_s + 100)
    assert end.x_m == pytest.approx(2 * out - 2 * back)
    assert end.y_m == pytest.approx(0, abs=1e-6)
    assert end.travelled_m == pytest.approx(2 * out + 2 * back)


def test_path_matches_the_recorded_drive():
    """The plan against a drive recorded from the running stack.

    A command goes out every 50 ms and is integrated every 20 ms, so each of the
    three changes of speed may move the rover by 0.14 m: 0.5 m in all. The turn
    may also end up to 0.9 degrees off, which is 5 m sideways after the 300 m
    back, but hardly changes the distance to the base while that is large.
    """
    with RECORDING.open(newline="") as handle:
        rows = [{key: float(value) for key, value in row.items()} for row in csv.DictReader(handle)]
    path = planned_path("out_and_back_600m", 42)
    assert rows[0]["t_s"] < 0.5 and rows[-1]["t_s"] > path.duration_s
    assert max(row["x_m"] for row in rows) > 290

    for row in rows:
        plan = path.at(row["t_s"])
        assert row["x_m"] == pytest.approx(plan.x_m, abs=0.5), row
        assert row["y_m"] == pytest.approx(plan.y_m, abs=5), row
        if plan.x_m > 50:
            distance_m = math.hypot(row["x_m"], row["y_m"])
            assert distance_m == pytest.approx(math.hypot(plan.x_m, plan.y_m), abs=0.5), row


def test_the_default_drive_has_no_planned_path():
    with pytest.raises(ValueError, match="named drive"):
        planned_path("", 42)
    with pytest.raises(ValueError, match="unknown drive"):
        planned_path("nowhere", 42)


@pytest.mark.parametrize("name", SCENARIOS)
def test_schedule_covers_the_drive(name):
    scenario = SCENARIOS[name]
    steps = schedule(scenario, 42)
    assert [step.t_ms for step in steps] == list(range(0, 100 * len(steps), 100))
    drive_s = scenario.path(42).duration_s
    assert drive_s <= len(steps) / 10 == scenario.duration_s(42) < drive_s + 0.1
    assert schedule(scenario, 42) == steps
    assert schedule(scenario, 43) != steps
    rates = [step.rate_kbit for step in steps]
    assert 200 <= min(rates) and max(rates) <= 4000


@pytest.mark.parametrize("seed", SEEDS)
def test_out_and_back_fades_and_recovers(seed):
    steps = schedule(SCENARIOS["out_and_back_600m"], seed)
    near, far, home = steps[:300], steps[1300:1800], steps[-300:]
    for close in (near, home):
        assert loss_of(close).mean() < 1 < 5 < loss_of(far).mean()
        assert np.mean([s.rate_kbit for s in close]) > 2 * np.mean([s.rate_kbit for s in far])
    assert outage_windows(steps, len(steps) / 10) == []


@pytest.mark.parametrize("seed", SEEDS)
def test_ridge_costs_20_db_over_40_m(seed):
    """Without the ridge the same seed gives the same link everywhere else."""
    stop, *_ = durations([3, 80, 3], (), seed)
    with_ridge = schedule(SCENARIOS["ridge_occlusion"], seed)
    without = schedule(changed("ridge_occlusion", terrain=()), seed)

    differs = [a != b for a, b in zip(with_ridge, without, strict=True)]
    behind = [stop + 30 <= (step.t_ms + 50) / 1000 < stop + 50 for step in with_ridge]
    assert differs == behind
    assert sum(behind) in (199, 200, 201)
    assert loss_of(with_ridge)[behind].mean() > 10
    # Very poor, but still a link.
    assert not any(step.is_outage for step in with_ridge)


def test_terrain_changes_evenly():
    slope = Terrain(from_x_m=40, to_x_m=60, extra_loss_db=(0, 20))
    found = slope.loss_db(np.array([39.9, 40, 45, 50, 59.9, 60]))
    assert found == pytest.approx([0, 0, 5, 10, 19.9, 0])


def test_known_link_without_randomness():
    """Path loss, SNR, rate and loss worked out by hand 100 m from the base."""
    channel = SCENARIOS["ridge_occlusion"].channel.model_dump()
    channel |= {"shadowing_sigma_db": 0, "rician_k": 1e9}
    steps = schedule(changed("ridge_occlusion", channel=channel, terrain=()), 42)
    stop, *_ = durations([3, 80, 3], (), 42)
    step = steps[round((stop + 50) * 10)]
    # -40 - 27 log10(100) = -94 dBm, 19 dB above the noise.
    assert step.rate_kbit == pytest.approx(0.6 * 500 * math.log2(1 + 10**1.9), abs=3)
    assert step.loss_pct == pytest.approx(0, abs=0.001)
    noisy = channel | {"noise_floor_dbm": -96.0}
    steps = schedule(changed("ridge_occlusion", channel=noisy, terrain=()), 42)
    assert steps[round((stop + 50) * 10)].loss_pct == pytest.approx(50, abs=1)


@pytest.mark.parametrize("steps", [slice(200, 1500), slice(1800, 3100)], ids=["out", "back"])
def test_shadowing_is_in_the_signal(steps):
    """Its spread and correlation, recovered from the rates of twenty drives."""
    channel = SCENARIOS["out_and_back_600m"].channel.model_dump() | {"noise_floor_dbm": -130.0}
    link = {"delay_ms": 100, "min_kbit": 1, "max_kbit": 10**6}
    shadowed = changed("out_and_back_600m", channel=channel, link=link)
    plain = changed("out_and_back_600m", channel=channel | {"shadowing_sigma_db": 0}, link=link)

    def snr(scenario, seed):
        rates = np.array([step.rate_kbit for step in schedule(scenario, seed)[steps]])
        return 10 * np.log10(2 ** (rates / (0.6 * 500)) - 1)

    shadow_db = np.array([snr(shadowed, seed) - snr(plain, seed) for seed in range(20)])
    assert shadow_db.std() == pytest.approx(4, abs=0.6)
    # 20 m, the correlation distance, are 100 steps at 2 m/s.
    later = np.mean(shadow_db[:, 100:] * shadow_db[:, :-100]) / np.mean(shadow_db**2)
    assert later == pytest.approx(math.exp(-1), abs=0.12)


def test_a_step_sees_about_one_fade():
    """0.2 m a step is about one fade: neighbours differ, but a stop changes nothing."""
    channel = SCENARIOS["out_and_back_600m"].channel.model_dump()
    # 300 m out the mean SNR is then 2 dB, where half the packets are lost.
    channel |= {"shadowing_sigma_db": 0, "noise_floor_dbm": -108.88}
    scenario = changed("out_and_back_600m", channel=channel)
    drives = []
    for seed in range(8):
        loss = loss_of(schedule(scenario, seed))
        stop, out, *_ = durations([3, 150, 10, 150, 3], (2,), seed)
        arrives = round((stop + out) * 10)
        assert np.ptp(loss[arrives + 1 : arrives + 99]) == 0  # turning on the spot
        drives.append(loss[arrives - 200 : arrives - 1])

    # Worked out here: the same drive with one fade for every 0.17 m. A step
    # that touches two of them has a mean of both, by the time spent in each.
    rng = np.random.default_rng(0)
    scattered = rng.standard_normal((40_000, 2)) * math.sqrt(0.5 / 5)
    fade_db = 10 * np.log10((scattered[:, 0] + math.sqrt(4 / 5)) ** 2 + scattered[:, 1] ** 2)
    lost = 100 / (1 + np.exp(0.3 + fade_db))
    fine = np.repeat(lost, 17)[: 20 * 30_000].reshape(-1, 20).mean(axis=1)  # 1 cm each

    driving = np.array(drives)
    assert driving.std() == pytest.approx(fine.std(), rel=0.08)
    together = np.mean([np.corrcoef(drive[1:], drive[:-1])[0, 1] for drive in driving])
    assert together == pytest.approx(np.corrcoef(fine[1:], fine[:-1])[0, 1], abs=0.08)


def test_every_seed_and_model_has_its_own_random_numbers(monkeypatch):
    """Neither the same fading for every seed nor one stream for both models."""
    used = []
    make = np.random.default_rng

    def recording(seed):
        if not isinstance(seed, np.random.Generator):
            used.append(tuple(seed))
        return make(seed)

    monkeypatch.setattr(np.random, "default_rng", recording)
    for seed in SEEDS:
        schedule(SCENARIOS["ridge_occlusion"], seed)
    assert len(used) == len(set(used)) == 2 * len(SEEDS)


def test_the_rover_can_not_work_out_the_fades(monkeypatch):
    """It knows the seed of the run, so that alone must not give the link away.

    The channel's own seed is in the scenario file, which the nodes never see.
    """
    drawn = []
    make = np.random.default_rng

    def recording(seed):
        if not isinstance(seed, np.random.Generator):
            drawn.append(list(seed))
        return make(seed)

    monkeypatch.setattr(np.random, "default_rng", recording)
    for name, scenario in SCENARIOS.items():
        other = changed(name, channel=scenario.channel.model_dump() | {"seed": 1})
        assert loss_of(schedule(scenario, 42)).tolist() != loss_of(schedule(other, 42)).tolist()
        # Both models need the secret one: neither stream may be the run's seed and a number.
        assert [numbers[0] for numbers in drawn] == [scenario.channel.seed] * 2 + [1] * 2
        drawn.clear()


def test_a_weak_signal_is_never_an_outage():
    channel = SCENARIOS["ridge_occlusion"].channel.model_dump() | {"noise_floor_dbm": 0.0}
    steps = schedule(changed("ridge_occlusion", channel=channel), 42)
    assert loss_of(steps).max() == 99.9 and not any(step.is_outage for step in steps)


def test_path_loss_is_the_rovers_own():
    """The rover's simulated RSSI and the scenario must fade alike with distance."""
    sys.path.append(str(REPO_ROOT / "ros_ws/src/link_monitor"))
    from link_monitor import rssi_model

    channel = SCENARIOS["ridge_occlusion"].channel
    assert channel.rssi_d0_dbm == rssi_model.DEFAULT_P0_DBM
    assert channel.path_loss_exponent == rssi_model.DEFAULT_PATH_LOSS_EXPONENT


def test_player_accepts_a_scenario(tmp_path):
    source = REPO_ROOT / "docker" / "trace_player" / "rl_trace_player.py"
    spec = importlib.util.spec_from_file_location("rl_trace_player_for_scenarios", source)
    player = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(player)
    path = tmp_path / "schedule.jsonl"
    steps = schedule(SCENARIOS["crater_descent"], 42)
    write_schedule(steps, path)
    assert len(player.load_schedule(path)) == len(steps)


@pytest.mark.parametrize(
    ("section", "value"),
    [
        ("kind", "scenario"),
        ("drive", ""),
        ("speed", 3),
        ("outages", [{"from_x_m": 66, "to_x_m": 60}]),
        ("terrain", [{"from_x_m": 0, "to_x_m": 1, "extra_loss_db": [-1, 0]}]),
        ("link", {"delay_ms": 100, "min_kbit": 200, "max_kbit": 200}),
        ("channel", {"modulation": "carrier pigeon"}),
        ("channel", {"noise_floor_dbm": float("nan")}),
        ("channel", {"shadowing_d_corr_m": 0}),
    ],
)
def test_bad_scenarios_are_refused(section, value):
    raw = yaml.safe_load((SCENARIO_DIR / "ridge_occlusion.yaml").read_text())
    if section == "channel":
        value = raw["channel"] | value
    with pytest.raises(ValueError):
        Scenario.model_validate(raw | {section: value})
