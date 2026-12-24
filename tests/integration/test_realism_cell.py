"""One real trace cell and one real scenario cell, start to end.

Ten seconds each, so this shows that the pieces work together. It is no
measurement of either.
"""

from __future__ import annotations

import dataclasses
import json
import os
import random
from pathlib import Path

import pytest
import yaml
from mcap.reader import make_reader
from mcap_ros2.decoder import DecoderFactory
from rover_link_harness.compose import Compose
from rover_link_harness.impair.netem import NetemBackend
from rover_link_harness.metrics import summarize_cell
from rover_link_harness.realism import sweep as realism
from rover_link_harness.schemas import ConditionJson
from rover_link_harness.sweep import CellContext, HostStatsCollector, RealClock
from rover_link_harness.traces import fetch
from rover_link_harness.traces.schedule import read_schedule

REPO_ROOT = Path(__file__).resolve().parents[2]
SECONDS = 10


def records(path: Path) -> list[dict]:
    return [json.loads(line) for line in path.read_text().splitlines() if line.strip()]


def sent_commands(bag: Path) -> list:
    [recording] = bag.glob("*.mcap")
    with recording.open("rb") as handle:
        reader = make_reader(handle, decoder_factories=[DecoderFactory()])
        return [found[3] for found in reader.iter_decoded_messages(topics=["/rl/teleop/cmd"])]


@pytest.fixture
def env() -> dict[str, str]:
    project = f"rl-it-{random.randrange(0, 1 << 32):08x}"
    return {**os.environ, "COMPOSE_PROJECT_NAME": project, "RL_SEED": "42"}


def signal_sources(cell: Path) -> dict[str, set[str]]:
    """What each side's monitor says its signal strength comes from."""
    return {
        side: {line["rssi_source"] for line in records(cell / side / "link_quality.jsonl")}
        for side in ("rover", "base")
    }


def check_players(cell: Path) -> ConditionJson:
    condition = ConditionJson.model_validate_json((cell / "condition.json").read_bytes())
    steps = read_schedule(cell / "schedule.jsonl")
    for side in ("rover", "base"):
        *lines, summary = records(cell / side / "player_log.jsonl")
        print(f"{side}: {summary}")
        assert (summary["steps_applied"], summary["failed"]) == (len(steps), 0)
        # Measuring starts with step 0: within a few milliseconds of sleeping.
        assert abs(lines[0]["due_ns"] - condition.t_warm_ns) < 50_000_000
        assert [line["requested"]["loss_pct"] for line in lines] == [s.loss_pct for s in steps]
    return condition


@pytest.mark.docker
def test_a_synthetic_trace_cell(env, tmp_path):
    assert fetch.main(offline=True, data_dir=tmp_path / "traces") == 0
    matrix = tmp_path / "it-realism.yaml"
    matrix.write_text(
        yaml.safe_dump(
            {
                "kind": "realism",
                "duration_s": SECONDS,
                "profiles": ["tuned"],
                "traces": ["synthetic-outages"],
            }
        )
    )
    code = realism.main(
        action="sweep",
        matrix=str(matrix),
        out=str(tmp_path / "out"),
        repo_root=REPO_ROOT,
        env=env,
        data_dir=tmp_path / "traces",
    )
    assert code == 0

    cell = tmp_path / "out" / "synthetic-outages" / "tuned" / "rep01"
    condition = check_players(cell)
    assert condition.t_end_ns - condition.t_warm_ns == SECONDS * 10**9
    row = summarize_cell(cell)
    print(row)
    assert row.readback_ok and row.bag_ok
    assert row.teleop_delivery > 0.3
    assert signal_sources(cell) == {"rover": {"simulated"}, "base": {"simulated"}}


@pytest.mark.docker
def test_a_scenario_drives_in_time_with_its_schedule(env, tmp_path):
    """The first seconds of a scenario: the rover sets off when the plan says so."""
    compose = Compose(repo_root=REPO_ROOT, env=env, compose_files=[realism.OVERLAY])
    clock = RealClock()
    ctx = CellContext(
        compose=compose,
        backend=NetemBackend(compose.exec_in),
        runs_root=REPO_ROOT / "runs",
        out_root=tmp_path / "out",
        run_id=f"it-scenario-{clock.run_id()}",
        duration_s=SECONDS,
        warmup_s=5.0,
        seed=42,
        git_sha="unknown",
        image_id="unknown",
        clock=clock,
        collector_factory=lambda: HostStatsCollector(compose=compose, clock=clock),
    )
    compose.env["RL_RERUN_MODE"] = "off"
    matrix = realism.RealismMatrix(kind="realism", profiles=["tuned"], scenarios=["crater_descent"])
    [whole] = realism.subjects(matrix, seed=42)
    subject = dataclasses.replace(whole, steps=whole.steps[: SECONDS * 10], duration_s=SECONDS)
    ok, reason = realism.run_cell(ctx, realism.cell_spec(subject, "tuned", 1), subject)
    assert ok, reason

    cell = tmp_path / "out" / "crater_descent" / "tuned" / "rep01"
    condition = check_players(cell)
    model = {"simulated:channel-model"}
    assert signal_sources(cell) == {"rover": model, "base": model}
    release = json.loads((cell / "drive_release.json").read_text())
    print({key: release[key] - condition.t_warm_ns for key in ("asked_ns", "done_ns")})

    # The plan opens with a stop; its length for this seed is where the rover sets off.
    path = realism.load_scenario(realism.SCENARIO_DIR / "crater_descent.yaml").path(42)
    sets_off_s = next(n / 100 for n in range(1000) if path.at(n / 100).travelled_m > 0)
    speeds = [
        ((command.t_sent_ns - condition.t_warm_ns) / 1e9, command.linear_x)
        for command in sent_commands(cell / "bag_base")
    ]
    assert not any(speed for t_s, speed in speeds if t_s < sets_off_s - 0.05)
    moving_s = min(t_s for t_s, speed in speeds if speed)
    print(f"set off after {moving_s:.3f} s, planned {sets_off_s:.2f} s")
    assert moving_s == pytest.approx(sets_off_s, abs=0.3)
