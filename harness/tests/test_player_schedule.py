"""The trace player reads exactly what the schedule builder writes.

The player can't import the harness, so each has its own idea of the file
format. This is where the two meet.
"""

import importlib.util

import numpy as np
from rover_link_harness.traces.manifest import REPO_ROOT
from rover_link_harness.traces.raca4g import load as load_raca
from rover_link_harness.traces.schedule import (
    ScheduleConfig,
    Step,
    from_series,
    write_schedule,
)

PLAYER_PATH = REPO_ROOT / "docker" / "trace_player" / "rl_trace_player.py"
SAMPLE = "harness/tests/fixtures/traces/raca4g/train_A_2018.02.05_15.07.33.csv"

_spec = importlib.util.spec_from_file_location("rl_trace_player_for_schedule", PLAYER_PATH)
player = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(player)


def test_player_accepts_a_whole_real_schedule(tmp_path):
    series = load_raca(REPO_ROOT / SAMPLE, "train")
    steps = from_series(series, ScheduleConfig(duration_s=1200))
    path = tmp_path / "schedule.jsonl"
    write_schedule(steps, path)

    read = player.load_schedule(path)

    assert len(read) == 1200
    assert [step["t_ms"] for step in read] == [step.t_ms for step in steps]
    outages = np.array([step.is_outage for step in steps])
    assert outages.any() and not outages.all()
    for step, out in zip(read, outages, strict=True):
        args = player.netem_args(player.requested_link(step))
        assert (args[args.index("loss") + 1] == "100%") == out
        assert args[args.index("delay") + 1] == "100ms"


def test_player_accepts_bursty_steps(tmp_path):
    burst = {"p": 0.0278, "r": 0.25, "h": 0.0, "k": 0.999}
    path = tmp_path / "schedule.jsonl"
    write_schedule([Step(t_ms=0, delay_ms=100, rate_kbit=2000, ge_params=burst)], path)
    [step] = player.load_schedule(path)
    args = player.netem_args(player.requested_link(step))
    assert args[2:8] == ["loss", "gemodel", "2.78%", "25%", "100%", "0.1%"]
