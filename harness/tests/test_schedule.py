"""From a capacity series to the steps the trace player applies."""

import importlib.util
import io
import json
import subprocess

import numpy as np
import pytest
from rover_link_harness.traces import raca4g
from rover_link_harness.traces.mahimahi import CapacitySeries
from rover_link_harness.traces.manifest import REPO_ROOT, load_manifest
from rover_link_harness.traces.raca4g import LinkSeries
from rover_link_harness.traces.schedule import (
    ScheduleConfig,
    Step,
    from_series,
    outage_windows,
    read_schedule,
    write_schedule,
)

SAMPLES = [trace for trace in load_manifest().traces if trace.sample]


def capacity(kbps) -> CapacitySeries:
    kbps = np.array(kbps, dtype=float)
    return CapacitySeries(kbps=kbps, period_ms=len(kbps) * 100)


def link(dl_kbps, snr_db=None) -> LinkSeries:
    dl = np.array(dl_kbps, dtype=float)
    snr = np.full(len(dl), np.nan) if snr_db is None else np.array(snr_db, dtype=float)
    nothing = np.full(len(dl), np.nan)
    return LinkSeries(
        dl_kbps=dl,
        ul_kbps=dl / 10,
        rsrp_dbm=nothing,
        rsrq_db=nothing,
        snr_db=snr,
        held=np.zeros(len(dl), dtype=bool),
        mobility="car",
    )


def config(steps: int, step_ms: int = 100, **changes) -> ScheduleConfig:
    return ScheduleConfig(duration_s=steps * step_ms / 1000, **changes)


@pytest.mark.parametrize("seed", [1, 2, 3, 4])
def test_rescale_preserves_order_and_outages(seed):
    rng = np.random.default_rng(seed)
    kbps = rng.lognormal(mean=9, sigma=1.2, size=1000)
    kbps[rng.random(1000) < 0.08] = 0.0

    steps = from_series(capacity(kbps), config(1000))

    rates = np.array([step.rate_kbit for step in steps])
    out = np.array([step.loss_pct == 100 for step in steps])
    assert (out == (kbps == 0)).all()
    order = np.argsort(kbps[~out], kind="stable")
    assert (np.diff(rates[~out][order]) >= 0).all()
    assert rates.min() == 200 and rates.max() == 4000


def test_rescale_known_values():
    # 0..100 has its 5th percentile at 5 and its 95th at 95.
    steps = from_series(capacity(np.arange(101)), config(101))
    assert steps[5].rate_kbit == 200
    assert steps[50].rate_kbit == 2100
    assert steps[95].rate_kbit == 4000
    assert steps[1].rate_kbit == 200 and steps[100].rate_kbit == 4000
    assert steps[0].loss_pct == 100 and steps[1].loss_pct == 5


def test_rescale_uses_the_whole_trace_not_only_the_part_played():
    series = capacity(np.arange(101))
    whole = from_series(series, config(101))
    part = from_series(series, config(10, offset_s=5.0))
    assert [step.rate_kbit for step in part] == [step.rate_kbit for step in whole[50:60]]


def test_other_scaling_range():
    steps = from_series(capacity(np.arange(101)), config(101, min_kbit=500, max_kbit=1500))
    assert (steps[5].rate_kbit, steps[50].rate_kbit, steps[95].rate_kbit) == (500, 1000, 1500)


class Clock:
    """Moves only when the player sleeps, and stops the player at the end."""

    def __init__(self, now_ns: int, stop_ns: int) -> None:
        self.now, self.stop_ns, self.stop = now_ns, stop_ns, None

    def now_ns(self) -> int:
        return self.now

    def sleep(self, seconds: float) -> None:
        self.now += round(seconds * 1e9)
        if self.now >= self.stop_ns:
            self.stop()


def test_schedule_time_alignment(tmp_path):
    """The real player: step 0 is when measuring starts, not when the stack does."""
    source = REPO_ROOT / "docker" / "trace_player" / "rl_trace_player.py"
    spec = importlib.util.spec_from_file_location("rl_trace_player_for_schedules", source)
    player_module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(player_module)

    steps = from_series(capacity(np.arange(1, 51)), config(50))
    assert [step.t_ms for step in steps] == list(range(0, 5000, 100))
    write_schedule(steps, tmp_path / "schedule.jsonl")
    ms = 1_000_000
    t_start_ns = 1_700_000_000_000_000_000
    t_warm_ns = t_start_ns + 5000 * ms
    (tmp_path / "start.json").write_text(json.dumps({"t_zero_ns": t_warm_ns}))

    clock = Clock(t_start_ns, stop_ns=t_warm_ns + 60_000 * ms)
    rates: list[tuple[float, str]] = []

    def tc(argv):
        if "rate" in argv:
            rates.append(((clock.now - t_warm_ns) / ms, argv[argv.index("rate") + 1]))
        return subprocess.CompletedProcess(argv, 0, stdout="[]", stderr="")

    player = player_module.Player(
        player_module.load_schedule(tmp_path / "schedule.jsonl"),
        start_file=tmp_path / "start.json",
        run=tc,
        clock=clock,
        interface="eth0",
    )
    clock.stop = player.stop
    log = io.StringIO()
    player.run(log)

    asked = [f"{step.rate_kbit}kbit" for step in steps]
    # The link already has step 0's settings during the warm-up, and keeps the
    # last step's until the player is stopped.
    assert rates[0] == (-5000, asked[0])
    changes = [n for n in range(1, len(asked)) if asked[n] != asked[n - 1]]
    assert len(changes) > 40
    assert set(rates[1:]) >= {(n * 100, asked[n]) for n in changes}
    assert all(rate == asked[int(at // 100)] for at, rate in rates[1:])
    lines = [json.loads(line) for line in log.getvalue().splitlines()][:-1]
    assert [(line["applied_ns"] - t_warm_ns) // ms for line in lines] == list(range(0, 5000, 100))
    assert [line["requested"]["rate_kbit"] for line in lines] == [s.rate_kbit for s in steps]
    assert clock.now >= t_warm_ns + 60_000 * ms


def test_settings_reach_every_step():
    series = link([1000, 2000, 3000], [-1.0, -1.0, np.nan])
    steps = from_series(series, config(3, step_ms=1000, delay_ms=35, modulation="bpsk"))
    assert {step.delay_ms for step in steps} == {35}
    # 3 dB below the point where half the packets are lost on that curve.
    assert steps[0].loss_pct == pytest.approx(100 / (1 + np.exp(-3)), abs=0.001)


@pytest.mark.parametrize(("offset_s", "first"), [(0, 0), (2, 2), (2.9, 2), (4, 1)])
def test_an_offset_is_in_seconds_whatever_the_step(offset_s, first):
    kbps = [1000, 2000, 3000]
    one_a_second = from_series(link(kbps), config(3, step_ms=1000))
    shifted = from_series(link(kbps), config(3, step_ms=1000, offset_s=offset_s))
    assert shifted[0].rate_kbit == one_a_second[first].rate_kbit
    ten_a_second = from_series(capacity(np.arange(101)), config(101))
    later = from_series(capacity(np.arange(101)), config(3, offset_s=offset_s))
    assert later[0].rate_kbit == ten_a_second[int(offset_s * 10)].rate_kbit


def test_the_schedule_covers_a_duration_between_two_steps():
    steps = from_series(link([1000, 2000, 3000]), ScheduleConfig(duration_s=2.1))
    assert [step.t_ms for step in steps] == [0, 1000, 2000]


def test_trace_wraparound():
    kbps = [100, 0, 300, 400, 500]
    steps = from_series(capacity(kbps), config(12))
    rates = [step.rate_kbit for step in steps]
    assert len(steps) == 12
    assert rates[5:10] == rates[:5] and rates[10:] == rates[:2]
    assert [step.t_ms for step in steps if step.loss_pct == 100] == [100, 600, 1100]


def test_wraparound_skips_the_cut_off_last_bin():
    series = CapacitySeries(kbps=np.array([1000.0, 2000.0, 3000.0, 120.0]), period_ms=302)
    steps = from_series(series, config(6))
    rates = [step.rate_kbit for step in steps]
    assert rates[:3] == rates[3:]


def test_raca_has_one_step_a_second():
    steps = from_series(link([1000, 2000, 3000]), config(3, step_ms=1000))
    assert [step.t_ms for step in steps] == [0, 1000, 2000]


def test_signal_gives_loss_and_missing_signal_the_default():
    series = link([1000, 2000, 3000, 0], [-9.0, 20.0, np.nan, 20.0])
    steps = from_series(series, config(4, step_ms=1000, loss_pct=5))
    assert steps[0].loss_pct == pytest.approx(50.0)
    assert steps[1].loss_pct == pytest.approx(0.0, abs=0.001)
    assert steps[2].loss_pct == 5
    assert steps[3].loss_pct == 100


def test_bad_signal_is_never_mistaken_for_an_outage():
    steps = from_series(link([1000, 2000], [-60.0, 20.0]), config(2, step_ms=1000))
    assert 99 <= steps[0].loss_pct < 100


def test_only_the_download_counts():
    """The uplink of a download at 0 says nothing about the link."""
    series = link([1000, 2000, 3000])
    series = LinkSeries(**{**series.__dict__, "ul_kbps": np.array([30.0, 0.0, 10.0])})
    steps = from_series(series, config(3, step_ms=1000))
    assert not any(step.is_outage for step in steps)
    with pytest.raises(ValueError, match="direction"):
        config(3, direction="up")


@pytest.mark.parametrize("trace", SAMPLES, ids=lambda trace: trace.id)
def test_committed_samples_make_usable_schedules(trace):
    series = raca4g.load(trace.sample_path, trace.mobility)
    steps = from_series(series, ScheduleConfig(duration_s=len(series.dl_kbps)))
    out = np.array([step.loss_pct == 100 for step in steps])
    assert (out == (series.dl_kbps == 0)).all()
    # The phone was moving data in these seconds, so most packets got through.
    assert np.mean([step.loss_pct for step in steps if step.loss_pct < 100]) < 20
    rates = [step.rate_kbit for step in steps]
    assert min(rates) == 200 and max(rates) == 4000


def test_outage_windows():
    steps = from_series(capacity([5, 0, 0, 7, 0, 9, 0]), config(7))
    assert outage_windows(steps, duration_s=0.7) == [(100, 300), (400, 500), (600, 700)]
    assert outage_windows(steps, duration_s=0.25) == [(100, 250)]


def test_file_format_and_round_trip(tmp_path):
    steps = [
        Step(t_ms=0, delay_ms=100, rate_kbit=200, loss_pct=1.5),
        Step(t_ms=100, delay_ms=100, rate_kbit=300, ge_params={"p": 0.1, "r": 0.5, "h": 0, "k": 1}),
    ]
    path = tmp_path / "run-1" / "schedule.jsonl"
    write_schedule(steps, path)
    lines = [json.loads(line) for line in path.read_text().splitlines()]
    assert lines[0] == {"t_ms": 0, "delay_ms": 100, "loss_pct": 1.5, "rate_kbit": 200}
    assert set(lines[1]) == {"t_ms", "delay_ms", "ge_params", "rate_kbit"}
    assert read_schedule(path) == steps


@pytest.mark.parametrize(
    "fields",
    [
        {},
        {"loss_pct": 1, "ge_params": {"p": 0.1, "r": 0.5, "h": 0, "k": 1}},
        {"loss_pct": 101},
        {"loss_pct": 1, "rate_kbit": 0},
        {"ge_params": {"p": 10, "r": 0.5, "h": 0, "k": 1}},
    ],
)
def test_bad_steps_are_refused(fields):
    with pytest.raises(ValueError):
        Step(**{"t_ms": 0, "delay_ms": 100, "rate_kbit": 200, **fields})


def test_a_flat_or_dead_trace_is_refused():
    with pytest.raises(ValueError, match="spread"):
        from_series(capacity([500] * 20), config(20))
    with pytest.raises(ValueError, match="spread"):
        from_series(capacity([0] * 20), config(20))


@pytest.mark.parametrize(
    "changes",
    [{"min_kbit": 4000}, {"min_kbit": 0}, {"offset_s": -1}, {"loss_pct": 100}, {"delay_ms": -1}],
)
def test_bad_settings_are_refused(changes):
    with pytest.raises(ValueError):
        config(10, **changes)
