"""The runner for trace and scenario cells, with a fake stack and fake players."""

from __future__ import annotations

import importlib.util
import json
import subprocess
from pathlib import Path

import pytest
import yaml
from rover_link_harness.compose import Compose
from rover_link_harness.impair.netem import (
    BURST_BYTES,
    DELAY_LINE_PKTS,
    queue_bytes,
    readback_matches,
)
from rover_link_harness.realism import sweep as realism
from rover_link_harness.realism.scenario import SCENARIO_DIR, load_scenario
from rover_link_harness.schemas import ConditionJson
from rover_link_harness.traces import fetch
from rover_link_harness.traces.manifest import REPO_ROOT, load_manifest
from rover_link_harness.traces.schedule import outage_windows, read_schedule
from test_sweep import ContextFactory

MATRIX = {
    "kind": "realism",
    "duration_s": 20,
    "profiles": ["tuned"],
    "traces": [{"id": "raca-car-1", "offset_s": 100}],
}


@pytest.fixture(scope="session")
def data_dir(tmp_path_factory):
    folder = tmp_path_factory.mktemp("traces")
    assert fetch.main(offline=True, data_dir=folder) == 0
    return folder


class FakePlayers:
    """The players of one stack, and everything else the runner asks Docker for."""

    def __init__(self, factory: ContextFactory) -> None:
        self.factory, self.clock = factory, factory.clock
        self.inner = factory.runner
        self.overlays: list[list[str]] = []
        self.folders: list[Path] = []
        self.seen_in_runs: list[str] = []
        self.up = False
        self.ready_after_s = 1.0
        self.release_ms = 20
        self.rate_error = self.queue_error = 0
        self.change_log = lambda side, lines: lines
        self.started_ns = 0
        self.released_ns: list[int] = []
        self.stopped_ns: list[int] = []

    def done(self, cmd, stdout="", code=0, stderr=""):
        return subprocess.CompletedProcess(cmd, code, stdout=stdout, stderr=stderr)

    def start(self) -> dict | None:
        path = self.folders[-1] / "start.json"
        return json.loads(path.read_text()) if path.is_file() else None

    def __call__(self, cmd, env=None):
        cmd = list(cmd)
        if cmd[:2] != ["docker", "compose"]:
            return self.inner(cmd, env)
        files = []
        while cmd[4] == "-f":
            files.append(Path(cmd[5]).name)
            del cmd[4:6]
        self.overlays.append(files[1:])
        args = cmd[4:]
        assert env["RL_SCHEDULE_DIR"], "compose refuses every command without it"
        if args[:2] == ["up", "-d"]:
            self.up = True
            self.run_dir = env["RL_RUN_DIR"]
            self.folders.append(Path(env["RL_SCHEDULE_DIR"]))
            assert [path.name for path in self.folders[-1].iterdir()] == ["schedule.jsonl"]
        if self.up:
            runs = self.factory.repo / "runs"
            self.seen_in_runs += [str(p) for p in runs.rglob("*") if "schedule" in p.name]
        if args[0] == "down":
            self.up = False
        if args[:2] == ["stop", "impair-rover"]:
            assert args[2:] == ["impair-base"]
            self.stopped_ns.append(self.clock.now)
            self.write_logs()
            return self.done(cmd)
        if args[0] == "logs":
            return self.done(cmd, stdout="rl-trace-player: bad schedule\n")
        if args[:2] == ["exec", "-T"] and args[3:] == ["printenv", "RL_RUN_DIR"]:
            return self.done(cmd, stdout=f"{self.run_dir}\n")
        if args[:5] == ["exec", "-d", "-T", "base", "bash"]:
            t_zero_ns, out = int(args[-2]), args[-1]
            compile(args[-3], "release", "exec")
            released = t_zero_ns + self.release_ms * 1_000_000
            path = self.factory.repo / out.removeprefix("/")
            line = {"t_zero_ns": t_zero_ns, "asked_ns": t_zero_ns, "done_ns": released, "ok": True}
            path.write_text(json.dumps(line))
            self.released_ns.append(released)
            return self.done(cmd)
        if args[:2] == ["exec", "-T"] and args[3:5] == ["ros2", "param"]:
            path = self.factory.repo / env["RL_PARAMS_OVERRIDE"].removeprefix("/")
            node = args[-1]
            tree = yaml.safe_load(path.read_text())[node.strip("/")]
            return self.done(cmd, stdout=yaml.safe_dump({node: tree}))
        if args[:2] == ["exec", "-T"] and args[3] == "getent":
            return self.done(cmd, stdout=f"172.24.0.2 {args[5]}\n")
        if args[:2] == ["exec", "-T"] and args[3] == "ip":
            return self.done(cmd, stdout="172.24.0.2 dev eth1 src 172.24.0.3\n")
        if args[:2] == ["exec", "-T"] and args[3] == "tc":
            if args[3:] == ["tc", "class", "show", "dev", "eth1"]:
                return self.done(cmd, stdout=self.link()[1])
            assert args[3:] == ["tc", "-j", "qdisc", "show", "dev", "eth1"]
            return self.done(cmd, stdout=json.dumps(self.link()[0]))
        return self.inner([*cmd[:4], "-f", "compose.yaml", *args], env)

    def link(self) -> tuple[list, str]:
        """What tc shows: the qdiscs, and the classes as text."""
        nothing = [{"kind": "noqueue"}], ""
        start = self.start()
        if start is None:
            return nothing
        self.started_ns = self.started_ns or self.clock.now
        if self.clock.now < self.started_ns + self.ready_after_s * 1e9:
            return nothing
        step = read_schedule(self.folders[-1] / "schedule.jsonl")[0]
        netem = {
            "limit": 10_000,
            "delay": {"delay": step.delay_ms / 1000, "jitter": 0},
            "loss-random": {"loss": step.loss_pct / 100},
        }
        rate = f"{step.rate_kbit + self.rate_error}Kbit"
        queue = {"limit": queue_bytes(step.rate_kbit) + self.queue_error}
        return (
            [
                {"kind": "netem", "root": True, "options": netem},
                {"kind": "htb", "options": {}},
                {"kind": "bfifo", "options": queue},
            ],
            "class netem 1:1 parent 1: leaf 10: \n"
            f"class htb 10:1 root prio 0 rate {rate} ceil {rate}\n",
        )

    def write_logs(self) -> None:
        steps = read_schedule(self.folders[-1] / "schedule.jsonl")
        zero_ns = self.start()["t_zero_ns"]
        for side in ("rover", "base"):
            lines = [
                {"step": n, "due_ns": zero_ns + step.t_ms * 1_000_000}
                for n, step in enumerate(steps)
            ]
            lines.append({"summary": True, "steps_applied": len(steps), "failed": 0})
            lines = self.change_log(side, lines)
            text = "".join(json.dumps(line) + "\n" for line in lines)
            (self.folders[-1] / f"player_log_{side}.jsonl").write_text(text)
        self.started_ns = 0


@pytest.fixture
def rig(tmp_path, data_dir):
    factory = ContextFactory(tmp_path)
    (factory.repo / "docker" / "compose.trace.yaml").write_text("services: {}\n")
    players = FakePlayers(factory)

    def run(matrix=None, **options):
        path = tmp_path / "realism.yaml"
        path.write_text(yaml.safe_dump(MATRIX | (matrix or {})))
        return realism.main(
            action="sweep",
            matrix=str(path),
            out=options.pop("out", str(factory.out_root)),
            run=players,
            repo_root=factory.repo,
            env=factory.compose.env,
            clock=factory.clock,
            collector_factory=factory.collector_factory,
            git_sha="deadbeef",
            image_id="sha256:image",
            data_dir=data_dir,
            **options,
        )

    run.players, run.factory = players, factory
    return run


def condition(folder: Path) -> ConditionJson:
    return ConditionJson.model_validate_json((folder / "condition.json").read_bytes())


def test_a_trace_cell_is_measured_like_a_static_one(rig, capsys):
    assert rig() == 0
    assert "SWEEP COMPLETE: 1/1 cells" in capsys.readouterr().out

    cell = rig.factory.out_root / "raca-car-1" / "tuned" / "rep01"
    measured = condition(cell)
    assert (measured.backend, measured.profile) == ("trace-player", "tuned")
    assert measured.t_end_ns - measured.t_warm_ns == 20 * 10**9
    # Step 0 is when measuring starts, and the players stay until it is over.
    log = [json.loads(line) for line in (cell / "rover/player_log.jsonl").read_text().splitlines()]
    assert log[0]["due_ns"] == measured.t_warm_ns
    assert rig.players.stopped_ns[0] >= measured.t_end_ns + 2 * 10**9
    assert (cell / "done.marker").is_file()

    steps = read_schedule(cell / "schedule.jsonl")
    assert len(steps) == 20
    assert measured.params.rate_kbit == steps[0].rate_kbit
    assert measured.params.loss_pct == steps[0].loss_pct
    source = json.loads((cell / "realism.json").read_text())
    assert (source["kind"], source["trace_id"], source["mobility_mode"], source["offset_s"]) == (
        "trace",
        "raca-car-1",
        "car",
        100,
    )


def test_offset_and_scaling_reach_the_schedule(rig):
    cell = rig.factory.out_root / "raca-car-1" / "tuned" / "rep01"

    def played(offset_s, **scaling):
        ids.append(len(ids))
        assert (
            rig({"traces": [{"id": "raca-car-1", "offset_s": offset_s}], "schedule": scaling}) == 0
        )
        return read_schedule(cell / "schedule.jsonl")

    ids: list[int] = []
    rig.factory.clock.run_id = lambda: f"run-{len(ids)}"
    early, late = played(100), played(105)
    assert [step.rate_kbit for step in late[:15]] == [step.rate_kbit for step in early[5:]]
    assert early != late
    assert {step.delay_ms for step in played(100, delay_ms=30)} == {30}


def test_the_schedule_is_never_where_the_nodes_can_read_it(rig):
    assert rig({"scenarios": ["crater_descent"]}) == 0
    schedules = rig.factory.repo / "schedules"
    assert len(rig.players.folders) == 2
    assert all(schedules in folder.parents for folder in rig.players.folders)
    assert rig.players.seen_in_runs == []
    assert not any(path.is_file() for path in schedules.rglob("*")), "moved, not copied"
    assert not list((rig.factory.repo / "runs").rglob("schedule*"))


@pytest.mark.parametrize("folder", ["runs", "runs/results", "configs/results"])
def test_results_the_nodes_could_read_are_refused(rig, folder):
    with pytest.raises(ValueError, match="rover and base can read"):
        rig(out=str(rig.factory.repo / folder))
    assert rig.players.folders == []


def test_a_scenario_starts_its_drive_with_the_schedule(rig):
    matrix = {"traces": [], "scenarios": ["crater_descent"]}
    assert rig(matrix) == 0
    cell = rig.factory.out_root / "crater_descent" / "tuned" / "rep01"
    measured = condition(cell)
    # The seed of the stack is 7, and the plan has to be made with the same one.
    scenario = load_scenario(SCENARIO_DIR / "crater_descent.yaml")
    assert measured.seed == 7
    assert measured.t_end_ns - measured.t_warm_ns == int(scenario.duration_s(7) * 1e9)
    assert measured.params_override["driver_node"] == {
        "teleop_profile": "crater_descent",
        "hold_drive": True,
    }
    assert rig.players.released_ns == [measured.t_warm_ns + 20_000_000]
    assert (cell / "drive_release.json").is_file()


@pytest.mark.parametrize("profile", ["baseline", "tuned"])
def test_the_signal_strength_of_a_scenario_follows_its_channel_model(profile):
    matrix = realism.RealismMatrix(kind="realism", profiles=[profile], scenarios=["crater_descent"])
    [subject] = realism.subjects(matrix, seed=7)
    asked = realism.cell_spec(subject, profile, 1).params_override
    signal = asked["link_monitor_rover"]
    assert signal == asked["link_monitor_base"]
    channel = load_scenario(SCENARIO_DIR / "crater_descent.yaml").channel
    assert signal == {
        "rssi_source": "channel-model",
        "rssi_d0_dbm": channel.rssi_d0_dbm,
        "path_loss_exponent": channel.path_loss_exponent,
        "shadowing_sigma_db": channel.shadowing_sigma_db,
        "shadowing_d_corr_m": channel.shadowing_d_corr_m,
        "rician_k": channel.rician_k,
    }
    # The node takes no whole number where it declares a decimal one.
    assert all(isinstance(value, float) for name, value in signal.items() if name != "rssi_source")
    # Both nodes know each of these settings, or the cell would fail.
    known = yaml.safe_load((REPO_ROOT / "ros_ws/src/link_monitor/config/params.yaml").read_text())
    assert set(signal) < set(known["/**"]["ros__parameters"])


def test_the_rover_is_told_nothing_about_where_the_link_gets_worse():
    """Neither the seed of the fades nor the terrain or the outages (they are in its file)."""
    for name in ("crater_descent", "ridge_occlusion", "out_and_back_600m"):
        [subject] = realism.subjects(
            realism.RealismMatrix(kind="realism", profiles=["tuned"], scenarios=[name]), seed=7
        )
        text = json.dumps(realism.cell_spec(subject, "tuned", 1).params_override)
        secret = load_scenario(SCENARIO_DIR / f"{name}.yaml").channel.seed
        assert str(secret) not in text
        for word in ("seed", "noise", "terrain", "outage", "extra_loss", "x_m"):
            assert word not in text, word


def test_the_drive_starts_in_whatever_folder_the_sweep_runs_the_cell(rig, monkeypatch):
    up = Compose.up

    def elsewhere(self, *, profile, run_dir):
        up(self, profile=profile, run_dir="/runs/cell001")

    monkeypatch.setattr(Compose, "up", elsewhere)
    (rig.factory.repo / "runs" / "cell001").mkdir(parents=True)
    assert rig({"traces": [], "scenarios": ["crater_descent"]}) == 0
    assert (rig.factory.repo / "runs/cell001/drive_release.json").is_file()


@pytest.mark.parametrize("run_dir", ["", "/somewhere/else"])
def test_a_base_without_a_usable_run_folder_fails_the_cell(rig, monkeypatch, capsys, run_dir):
    up = Compose.up

    def nowhere(self, **options):
        up(self, **options)
        rig.players.run_dir = run_dir

    monkeypatch.setattr(Compose, "up", nowhere)
    assert rig({"traces": [], "scenarios": ["crater_descent"]}) == 1
    assert "no usable run folder" in capsys.readouterr().err
    assert rig.players.released_ns == []


def test_a_trace_cell_keeps_the_usual_drive(rig):
    assert rig() == 0
    assert rig.players.released_ns == []
    cell = rig.factory.out_root / "raca-car-1" / "tuned" / "rep01"
    assert condition(cell).params_override is None


@pytest.mark.parametrize("release_ms", [-5, 251])
def test_a_drive_that_starts_at_the_wrong_time_fails_the_cell(rig, capsys, release_ms):
    rig.players.release_ms = release_ms
    assert rig({"traces": [], "scenarios": ["crater_descent"]}) == 1
    assert "the drive did not start with the schedule" in capsys.readouterr().err


@pytest.mark.parametrize(("late_ms", "ok"), [(0, True), (49, True), (51, False), (400, False)])
def test_measuring_has_to_begin_with_step_0(rig, monkeypatch, capsys, late_ms, ok):
    """Outages and windows are looked up by the time since then."""
    apply = realism.TracePlayers.apply

    def slow(self, cond):
        readback = apply(self, cond)
        rig.factory.clock.now += late_ms * 1_000_000
        return readback

    monkeypatch.setattr(realism.TracePlayers, "apply", slow)
    assert rig() == (0 if ok else 1)
    cell = rig.factory.out_root / "raca-car-1" / "tuned" / "rep01"
    assert (cell / "done.marker").exists() == ok
    assert (f"measuring began {late_ms} ms after step 0" in capsys.readouterr().err) == (not ok)
    # The files stay, because they show what happened.
    assert (cell / "schedule.jsonl").is_file() and (cell / "condition.json").is_file()


def drop_last_step(side, lines):
    return [*lines[:-2], {**lines[-1], "steps_applied": len(lines) - 2}]


@pytest.mark.parametrize(
    ("change", "message"),
    [
        (lambda side, lines: lines[:-1] if side == "base" else lines, "of base did not finish"),
        (
            lambda side, lines: drop_last_step(side, lines) if side == "rover" else lines,
            "of rover applied 19 of 20 steps",
        ),
        (lambda side, lines: [*lines[:-1], {**lines[-1], "failed": 1}], "1 failed"),
        (lambda side, lines: [{**lines[0], "due_ns": 5}, *lines[1:]], "another time"),
        (lambda side, lines: [], "did not finish"),
    ],
)
def test_a_player_that_failed_fails_the_cell(rig, capsys, change, message):
    rig.players.change_log = change
    assert rig() == 1
    captured = capsys.readouterr()
    assert message in captured.err
    assert "SWEEP COMPLETE: 0/1 cells" in captured.out
    cell = rig.factory.out_root / "raca-car-1" / "tuned" / "rep01"
    assert not (cell / "done.marker").exists()
    # What the player wrote is what explains the failure.
    assert (cell / "rover" / "player_log.jsonl").is_file()


def test_a_late_player_is_kept_and_marked(rig):
    """Lateness is for the gate to judge; the cell was measured."""
    rig.players.change_log = lambda side, lines: [*lines[:-1], {**lines[-1], "player_ok": False}]
    assert rig() == 0


def test_a_player_that_never_starts_fails_the_cell(rig, capsys):
    rig.players.ready_after_s = 60
    assert rig() == 1
    assert "did not set step 0: rl-trace-player: bad schedule" in capsys.readouterr().err
    assert not rig.players.up


@pytest.mark.parametrize("wrong", ["rate_error", "queue_error"])
def test_a_link_with_another_rate_or_queue_fails_the_cell(rig, capsys, wrong):
    setattr(rig.players, wrong, 100)
    assert rig() == 1
    assert "did not set step 0" in capsys.readouterr().err


def test_the_readback_in_the_results_passes_the_analysis(rig):
    """The analysis compares it again, with the code for fixed conditions."""
    assert rig() == 0
    measured = condition(rig.factory.out_root / "raca-car-1" / "tuned" / "rep01")
    for shown in (measured.readback["rover"], measured.readback["base"]):
        assert readback_matches(measured.params, shown)
        assert shown["queue_bytes"] == queue_bytes(measured.params.rate_kbit)


def test_the_player_and_fixed_conditions_have_the_same_queue():
    source = REPO_ROOT / "docker" / "trace_player" / "rl_trace_player.py"
    spec = importlib.util.spec_from_file_location("rl_trace_player_for_sweeps", source)
    player = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(player)
    assert player.BURST_BYTES == BURST_BYTES
    assert player.DELAY_LINE_PKTS == DELAY_LINE_PKTS
    for rate in [*range(1, 5000, 13), 1200, 1201, 50_000]:
        assert player.queue_bytes(rate) == queue_bytes(rate)


def test_every_command_has_the_overlay_and_extra_files_follow(rig):
    (rig.factory.repo / "docker" / "more.yaml").write_text("services: {}\n")
    assert rig(compose_files=["docker/more.yaml"]) == 0
    assert {tuple(files) for files in rig.players.overlays} == {("compose.trace.yaml", "more.yaml")}


def test_ranges_play_each_trace_at_each_range(rig, capsys):
    ranges = {"ranges": [[100, 2000], [400, 8000]]}
    matrix = {"duration_s": 60, "traces": ["raca-car-1"], "scenarios": ["crater_descent"]} | ranges
    assert rig(matrix) == 0
    cells = {path.parent.parent.name: path for path in rig.factory.out_root.glob("*/tuned/rep01")}
    assert set(cells) == {"raca-car-1_100-2000", "raca-car-1_400-8000", "crater_descent"}
    lowest = {}
    for name, cell in cells.items():
        source = json.loads((cell / "realism.json").read_text())
        lowest[name] = min(step.rate_kbit for step in read_schedule(cell / "schedule.jsonl"))
        if source["kind"] == "trace":
            assert source["trace_id"] == "raca-car-1"
            limits = f"{source['schedule']['min_kbit']}-{source['schedule']['max_kbit']}"
            assert name.endswith(limits)
    assert (lowest["raca-car-1_100-2000"], lowest["raca-car-1_400-8000"]) == (100, 400)


SWEEPS = {
    # name: conditions, repetitions, runs, sources of the traces
    "realism_quick": (6, 1, 12, {"synthetic": 2, "raca4g": 2}),
    "realism": (15, 3, 90, {"mahimahi": 6, "raca4g": 6}),
    "realism_ranges": (8, 3, 48, {"mahimahi": 2, "raca4g": 2}),
}


@pytest.mark.parametrize("name", SWEEPS)
def test_the_sweep_files(name):
    conditions, reps, runs, sources = SWEEPS[name]
    matrix = realism.load_matrix(REPO_ROOT / "configs" / "sweeps" / f"{name}.yaml")
    count = len(matrix.traces) * max(1, len(matrix.ranges)) + len(matrix.scenarios)
    assert count == conditions
    assert count * len(matrix.profiles) * reps == runs
    found: dict[str, int] = {}
    manifest = load_manifest()
    for entry in matrix.traces:
        trace = manifest.get(entry.id)  # an unknown id raises
        kind = "synthetic" if entry.id.startswith("synthetic") else trace.kind
        found[kind] = found.get(kind, 0) + 1
    assert found == sources
    assert all((SCENARIO_DIR / f"{scenario}.yaml").is_file() for scenario in matrix.scenarios)


def test_the_full_sweep_has_every_way_of_moving():
    matrix = realism.load_matrix(REPO_ROOT / "configs" / "sweeps" / "realism.yaml")
    manifest = load_manifest()
    moving = {manifest.get(entry.id).mobility for entry in matrix.traces}
    assert moving >= {"static", "pedestrian", "car", "train"}
    ranges = realism.load_matrix(REPO_ROOT / "configs" / "sweeps" / "realism_ranges.yaml")
    # The same traces from the same moment, or the ranges can't be compared.
    assert set(ranges.traces) <= set(matrix.traces)
    assert ranges.duration_s == matrix.duration_s
    default = (matrix.schedule.min_kbit, matrix.schedule.max_kbit)
    assert default == (200, 4000) and default not in ranges.ranges


def test_the_quick_sweep_works_offline_and_has_outages(data_dir):
    matrix = realism.load_matrix(REPO_ROOT / "configs" / "sweeps" / "realism_quick.yaml")
    found = realism.subjects(matrix, seed=42, data_dir=data_dir)
    assert len(found) == 6
    long = [
        subject.name
        for subject in found
        if any(
            end - start >= 1000 for start, end in outage_windows(subject.steps, subject.duration_s)
        )
    ]
    assert {"synthetic-outages", "raca-train-1", "crater_descent"} <= set(long)


def test_order_and_count(rig, capsys):
    matrix = {"profiles": ["baseline", "tuned"], "traces": ["raca-car-1", "synthetic-outages"]}
    assert rig(matrix, reps=2) == 0
    done = [line for line in capsys.readouterr().out.splitlines() if line.startswith("DONE")]
    # The profiles take turns. With all runs of one of them first, a machine that
    # slowly gets busier would look like a difference between them.
    assert done == [
        f"DONE: {trace} {profile} rep{rep:02d}"
        for trace in ("raca-car-1", "synthetic-outages")
        for rep in (1, 2)
        for profile in ("baseline", "tuned")
    ]


def test_a_cell_is_finished_only_with_its_schedule(rig, monkeypatch, capsys):
    cell = rig.factory.out_root / "raca-car-1" / "tuned" / "rep01"
    keep = realism.keep_schedule

    def full_disk(*args):
        raise OSError("no space left")

    monkeypatch.setattr(realism, "keep_schedule", full_disk)
    assert rig() == 1
    assert "no space left" in capsys.readouterr().err
    assert (cell / "condition.json").is_file() and not (cell / "done.marker").exists()

    # Ctrl-C during the last `compose down`: the cell has its marker by then.
    monkeypatch.setattr(realism, "keep_schedule", keep)
    run_cell = realism.sweep.run_cell

    def interrupted(ctx, spec):
        run_cell(ctx, spec)
        assert (cell / "done.marker").is_file()
        raise KeyboardInterrupt

    monkeypatch.setattr(realism.sweep, "run_cell", interrupted)
    rig.factory.clock.run_id = lambda: "run-2"
    with pytest.raises(KeyboardInterrupt):
        rig()
    assert (cell / "condition.json").is_file() and not (cell / "done.marker").exists()


def test_the_plan_names_every_run_of_every_sweep_into_a_folder(rig):
    out = rig.factory.out_root
    ids = iter(range(100))
    rig.factory.clock.run_id = lambda: f"run-{next(ids)}"
    rig.players.ready_after_s = 60  # nothing gets measured
    assert rig({"profiles": ["baseline", "tuned"]}, reps=2) == 1
    first = realism.read_plan(out)
    assert {(run.profile, run.rep) for run in first} == {
        (profile, rep) for profile in ("baseline", "tuned") for rep in (1, 2)
    }
    assert {(r.condition_id, r.mobility_mode, r.min_kbit, r.max_kbit) for r in first} == {
        ("raca-car-1", "car", 200, 4000)
    }
    assert rig({"ranges": [[100, 2000]]}) == 1
    assert rig() == 1  # planned already
    more = realism.read_plan(out)
    assert len(more) == 5 and set(first) < set(more)
    assert [r.min_kbit for r in more if r.condition_id == "raca-car-1_100-2000"] == [100]
    with pytest.raises(ValueError, match="realism_plan.json"):
        realism.read_plan(out.parent)


def test_a_trace_that_starts_inside_an_outage_starts_nothing(rig):
    """Step 0 is in place during the warm-up, so the link would be dead before it begins."""
    dead = {"id": "raca-train-1", "offset_s": 200}
    with pytest.raises(ValueError, match="raca-train-1 .* outage .* offset_s"):
        rig({"traces": [dead]})
    assert not rig.players.folders


def test_resume_skips_only_what_was_measured_the_same_way(rig, capsys):
    def again(matrix=None):
        capsys.readouterr()
        assert rig(matrix, resume=True) == 0
        return capsys.readouterr().out

    # Each sweep starts a second later, so it has a run folder of its own.
    ids = iter(range(100))
    rig.factory.clock.run_id = lambda: f"run-{next(ids)}"
    assert rig() == 0
    assert "SKIP (done): raca-car-1 tuned rep01" in again()
    assert "different settings" in again({"schedule": {"max_kbit": 3000}})
    assert "REDO" in again()
    cell = rig.factory.out_root / "raca-car-1" / "tuned" / "rep01"
    first, *others = (cell / "schedule.jsonl").read_text().splitlines()
    (cell / "schedule.jsonl").write_text("\n".join([first, *reversed(others)]))
    assert "another schedule" in again()
    (cell / "base" / "player_log.jsonl").unlink()
    assert "the player's files are missing" in again()
    (cell / "schedule.jsonl").write_text("{")
    assert "missing or damaged" in again()
    assert "SKIP (done)" in again()


@pytest.mark.parametrize(
    ("matrix", "message"),
    [
        ({"traces": []}, "traces, scenarios or both"),
        ({"traces": ["raca-car-1", "raca-car-1"]}, "listed twice"),
        ({"profiles": ["tuned", "tuned"]}, "listed twice"),
        ({"profiles": []}, "profiles"),
        ({"conditions": []}, "conditions"),
        ({"schedule": {"speed": 1}}, "speed"),
        ({"schedule": {"min_kbit": 5000}}, "min_kbit"),
        ({"scenarios": ["nowhere"]}, "unknown scenario 'nowhere'"),
        ({"kind": "static"}, "realism"),
        ({"ranges": [[100, 2000], [100, 2000]]}, "range is listed twice"),
        ({"ranges": [[2000, 100]]}, "min_kbit"),
    ],
)
def test_a_matrix_that_makes_no_sense_starts_nothing(rig, matrix, message):
    with pytest.raises(ValueError, match=message):
        rig(matrix)
    assert rig.players.folders == []


def test_an_unknown_or_missing_trace_starts_nothing(rig):
    with pytest.raises(KeyError, match="no trace 'nothing'"):
        rig({"traces": ["nothing"]})
    with pytest.raises(FileNotFoundError, match="traces fetch"):
        rig({"traces": ["raca-car-1", "att-lte-driving-down"]})
    assert rig.players.folders == []


def test_only_sweeps_and_whole_repetitions(rig):
    with pytest.raises(ValueError, match="reps"):
        rig(reps=-1)
    with pytest.raises(ValueError, match="can only be swept"):
        realism.main(action="run-condition", matrix="m", out="o")
