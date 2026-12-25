"""Sweep-runner tests: matrix expansion, timing, layout, resume, failures."""

from __future__ import annotations

import json
import re
import subprocess
from pathlib import Path

import pytest
import yaml
from rover_link_harness import sweep
from rover_link_harness.compose import Compose
from rover_link_harness.impair.base import ImpairError
from rover_link_harness.metrics import BAG_REQUIRED_TOPICS
from rover_link_harness.schemas import ConditionParams, GEParams, Readback
from rover_link_harness.sweep import (
    CellContext,
    CellSpec,
    HostStatsCollector,
    QuietWait,
    bag_regex,
    expand_cells,
    load_matrix,
    run_cell,
    run_cells,
    stop_bags,
)

REPO_ROOT = Path(__file__).resolve().parents[2]
QUICK = REPO_ROOT / "configs" / "sweeps" / "quick.yaml"
FULL = REPO_ROOT / "configs" / "sweeps" / "full.yaml"


def _completed(argv, returncode=0, stdout="", stderr=""):
    return subprocess.CompletedProcess(list(argv), returncode, stdout=stdout, stderr=stderr)


class FakeClock:
    def __init__(self, start: int = 1_700_000_000_000_000_000) -> None:
        self.now = start
        self.sleeps: list[float] = []

    def now_ns(self) -> int:
        return self.now

    def sleep(self, seconds: float) -> None:
        self.sleeps.append(seconds)
        self.now += int(seconds * 1e9)

    def run_id(self) -> str:
        return "test-run"


class FakeBackend:
    name = "netem"

    def __init__(self, fail_losses: set[float] | None = None) -> None:
        self.applied: list[ConditionParams] = []
        self.cleared = 0
        self.fail_losses = fail_losses or set()

    def probe(self):
        raise NotImplementedError

    def apply(self, cond: ConditionParams) -> Readback:
        if cond.loss_pct in self.fail_losses:
            raise ImpairError("backend refused the condition")
        self.applied.append(cond)
        return Readback(
            rover=[{"kind": "netem", "options": {"limit": 17}}],
            base=[{"kind": "netem", "options": {"limit": 17}}],
            ok=True,
        )

    def clear(self) -> None:
        self.cleared += 1

    def interface(self, side: str) -> str:
        return "eth0"


class FakeCollector:
    def __init__(self) -> None:
        self.started = 0
        self.stopped = 0
        self.finished: tuple[int, int] | None = None

    def start(self) -> None:
        self.started += 1

    def stop(self) -> None:
        self.stopped += 1

    def finish(self, t_start_ns: int, t_end_ns: int) -> dict:
        self.finished = (t_start_ns, t_end_ns)
        return {
            "load_avg_max": 4.0,
            "load_avg_samples": [4.0],
            "docker_stats": [],
            "t_start_ns": t_start_ns,
            "t_end_ns": t_end_ns,
        }


class FakeRun:
    """Answers compose/exec commands for a fake stack."""

    def __init__(self, *, stubborn_bag: bool = False) -> None:
        self.calls: list[tuple[list[str], dict | None]] = []
        self.bag_running = False
        self.stubborn_bag = stubborn_bag
        self.killed = False

    def __call__(self, cmd, env=None):
        commands = list(cmd)
        self.calls.append((commands, dict(env) if env is not None else None))
        if commands == ["uptime"]:
            return _completed(commands, stdout="14:28  up 5 days, load averages: 3.50 4.00 5.00\n")
        if commands == ["docker", "info"]:
            return _completed(commands)
        if commands[:3] == ["docker", "image", "inspect"]:
            return _completed(commands, stdout="sha256:image\n")
        assert commands[:3] == ["docker", "compose", "--project-directory"], commands
        args = commands[6:]
        if args[:2] == ["up", "-d"] or args[:3] == ["down", "-v", "--remove-orphans"]:
            return _completed(commands)
        if args[:2] == ["stop", "-t"]:
            return _completed(commands)
        if args[:2] == ["config", "--images"]:
            image = (env or {}).get("RL_IMAGE", "rover-link:dev")
            return _completed(commands, stdout=f"{image}\n{image}\n")
        if args[:2] == ["stats", "--no-stream"]:
            return _completed(
                commands,
                stdout=(
                    '{"Name":"rover-link-rover-1","CPUPerc":"12.50%",'
                    '"MemUsage":"120.0MiB / 15.6GiB"}\n'
                ),
            )
        if args[:3] == ["exec", "-d", "-T"]:
            if args[4:6] == ["ros2", "bag"]:
                self.bag_running = True
                return _completed(commands)
            raise AssertionError(f"unexpected detached exec: {commands}")
        if args[:3] == ["exec", "-T", "rover"] or args[:3] == ["exec", "-T", "base"]:
            inner = args[3:]
            if inner[:2] == ["ss", "-tln"]:
                return _completed(commands, stdout="LISTEN 0 4096 127.0.0.1:7447 0.0.0.0:*\n")
            if inner[:1] == ["/opt/rl/ready.sh"]:
                return _completed(commands, stdout="READY: 9/9 topics\n")
            if inner[:2] == ["pgrep", "-f"]:
                if self.bag_running and not self.stubborn_bag:
                    return _completed(commands, stdout="123\n")
                if self.stubborn_bag and not self.killed:
                    return _completed(commands, stdout="123\n")
                return _completed(commands, returncode=1)
            if inner[:2] == ["pkill", "-INT"]:
                self.bag_running = False
                return _completed(commands)
            if inner[:2] == ["pkill", "-KILL"]:
                self.killed = True
                return _completed(commands)
            raise AssertionError(f"unexpected exec: {commands}")
        raise AssertionError(f"unexpected command: {commands}")

    def compose_args(self) -> list[list[str]]:
        return [commands[6:] for commands, _ in self.calls if len(commands) > 6]

    def called(self, fragment: str) -> bool:
        needle = fragment.split()
        for args in self.compose_args():
            for index in range(len(args) - len(needle) + 1):
                if args[index : index + len(needle)] == needle:
                    return True
        return False


class ContextFactory:
    def __init__(self, tmp_path: Path, *, fail_losses: set[float] | None = None, **run_kwargs):
        self.repo = tmp_path / "repo"
        (self.repo / "docker").mkdir(parents=True, exist_ok=True)
        (self.repo / "docker" / "compose.yaml").write_text("services: {}\n", encoding="utf-8")
        self.runner = FakeRun(**run_kwargs)
        self.compose = Compose(
            run=self.runner,
            repo_root=self.repo,
            env={"RL_IMAGE": "rover-link:test", "RL_SEED": "7"},
        )
        self.backend = FakeBackend(fail_losses)
        self.clock = FakeClock()
        self.collectors: list[FakeCollector] = []
        self.out_root = tmp_path / "out"

    def collector_factory(self) -> FakeCollector:
        collector = FakeCollector()
        self.collectors.append(collector)
        return collector

    def context(self) -> CellContext:
        return CellContext(
            compose=self.compose,
            backend=self.backend,
            runs_root=self.repo / "runs",
            out_root=self.out_root,
            run_id="test-run",
            duration_s=30,
            warmup_s=5.0,
            seed=7,
            git_sha="deadbeef",
            image_id="sha256:image",
            clock=self.clock,
            collector_factory=self.collector_factory,
        )


def finish_cell(ctx: CellContext, cell: CellSpec) -> Path:
    """Run a fake cell to the end and return its output folder."""
    ok, reason = run_cell(ctx, cell)
    assert ok, reason
    return ctx.out_root / cell.relpath()


def first_cell(matrix_path: Path, condition: str, profile: str, rep: int = 1) -> CellSpec:
    matrix = load_matrix(matrix_path)
    for cell in expand_cells(matrix, reps=rep):
        if cell.condition_id == condition and cell.profile == profile and cell.rep == rep:
            return cell
    raise AssertionError("cell not found")


def test_quick_matrix_expansion():
    matrix = load_matrix(QUICK)
    assert matrix.duration_s == 30
    assert matrix.warmup_s == 5
    assert [condition.id for condition in matrix.conditions] == [
        "c00_clean_d50",
        "c01_l5_d100",
        "c02_l10_d100_r2000",
        "c03_l20_d100_r2000",
        "c04_l5_d100_r800",
        "c05_l40_d300_r1000",
    ]
    cells = expand_cells(matrix, reps=2)
    assert len(cells) == 24
    assert cells[0].label() == "c00_clean_d50 baseline rep01"
    assert cells[1].label() == "c00_clean_d50 tuned rep01"
    assert cells[2].label() == "c00_clean_d50 baseline rep02"
    assert cells[3].label() == "c00_clean_d50 tuned rep02"
    assert cells[-1].label() == "c05_l40_d300_r1000 tuned rep02"
    assert cells[2].relpath() == Path("c00_clean_d50/baseline/rep02")


def test_full_matrix_is_deduplicated():
    matrix = load_matrix(FULL)
    assert matrix.duration_s == 60
    ids = [condition.id for condition in matrix.conditions]
    assert len(ids) == 17
    assert len(set(ids)) == 17
    assert "l20_d100_r2000" in ids
    assert "l5_d100_r800" in ids
    assert "l5_d100" in ids
    cells = expand_cells(matrix, reps=3)
    assert len(cells) == 17 * 2 * 3


def test_shipped_matrices_disable_dashboard_recording():
    assert load_matrix(QUICK).rerun_mode == "off"
    assert load_matrix(FULL).rerun_mode == "off"


@pytest.mark.parametrize(
    ("extra", "expected"),
    [("", "off"), ("rerun_mode: off\n", "off"), ("rerun_mode: save\n", "save")],
)
def test_main_passes_rerun_mode_to_the_stack(tmp_path, extra, expected):
    factory = ContextFactory(tmp_path)
    matrix_path = tmp_path / "matrix.yaml"
    matrix_path.write_text(
        "duration_s: 8\nwarmup_s: 0\n"
        + extra
        + "conditions:\n  - {id: c, loss_pct: 0, delay_ms: 0}\nprofiles: [tuned]\n",
        encoding="utf-8",
    )

    code = sweep.main(
        action="sweep",
        run=factory.runner,
        repo_root=factory.repo,
        env=factory.compose.env,
        clock=factory.clock,
        backend=factory.backend,
        collector_factory=factory.collector_factory,
        git_sha="deadbeef",
        image_id="sha256:image",
        matrix=str(matrix_path),
        out=str(factory.out_root),
        reps=1,
    )

    assert code == 0
    envs = [env for commands, env in factory.runner.calls if commands[6:8] == ["up", "-d"]]
    assert envs and all(env is not None and env["RL_RERUN_MODE"] == expected for env in envs)


def test_full_matrix_bursty_conditions():
    matrix = load_matrix(FULL)
    bursty = {condition.id: condition for condition in matrix.conditions}
    condition = bursty["ge10_b4_d100_r2000"]
    assert condition.loss_model == "gemodel"
    assert condition.ge == GEParams(p=0.0278, r=0.25, h=0.0, k=0.999)
    params = condition.to_params()
    assert params.loss_model == "gemodel"
    assert params.ge.r == 0.25


def test_matrix_rejects_duplicates_and_bad_conditions(tmp_path):
    duplicate = tmp_path / "duplicate.yaml"
    duplicate.write_text(
        "duration_s: 5\nconditions:\n"
        "  - {id: a, loss_pct: 0, delay_ms: 0}\n"
        "  - {id: a, loss_pct: 0, delay_ms: 0}\n"
        "profiles: [baseline]\n",
        encoding="utf-8",
    )
    with pytest.raises(ValueError):
        load_matrix(duplicate)

    gemodel_missing = tmp_path / "gemodel.yaml"
    gemodel_missing.write_text(
        "duration_s: 5\nconditions:\n"
        "  - {id: a, loss_model: gemodel, loss_pct: 10, delay_ms: 0}\n"
        "profiles: [baseline]\n",
        encoding="utf-8",
    )
    matrix = load_matrix(gemodel_missing)
    with pytest.raises(ValueError):
        expand_cells(matrix)


def test_cell_writes_layout_and_metadata(tmp_path):
    factory = ContextFactory(tmp_path)
    ctx = factory.context()
    cell = first_cell(QUICK, "c03_l20_d100_r2000", "tuned")
    ok, reason = run_cell(ctx, cell)
    assert ok, reason

    cell_dir = factory.out_root / cell.relpath()
    assert (cell_dir / "done.marker").is_file()
    condition = json.loads((cell_dir / "condition.json").read_text())
    assert condition["condition_id"] == "c03_l20_d100_r2000"
    assert condition["profile"] == "tuned"
    assert condition["rep"] == 1
    assert condition["params"]["loss_pct"] == 20.0
    assert condition["params"]["rate_kbit"] == 2000
    assert condition["backend"] == "netem"
    assert condition["git_sha"] == "deadbeef"
    assert condition["image_id"] == "sha256:image"
    assert condition["seed"] == 7
    assert condition["readback"]["rover"][0]["kind"] == "netem"
    assert condition["t_warm_ns"] == condition["t_start_ns"] + 5_000_000_000
    assert condition["t_end_ns"] == condition["t_warm_ns"] + 30_000_000_000

    host_stats = json.loads((cell_dir / "host_stats.json").read_text())
    assert set(host_stats) == {
        "load_avg_max",
        "load_avg_samples",
        "docker_stats",
        "t_start_ns",
        "t_end_ns",
    }
    assert host_stats["t_start_ns"] == condition["t_start_ns"]
    assert host_stats["t_end_ns"] == condition["t_end_ns"]
    assert host_stats["load_avg_max"] == 4.0

    assert factory.backend.applied and factory.backend.cleared >= 1
    assert factory.collectors[0].finished == (
        condition["t_start_ns"],
        condition["t_end_ns"],
    )


def test_nothing_in_the_containers_names_the_condition(tmp_path):
    """They see all of ``runs/``, so neither a path nor a file there may tell."""
    factory = ContextFactory(tmp_path)
    ctx = factory.context()
    cells = expand_cells(load_matrix(QUICK), reps=1)[:3]
    assert run_cells(ctx, cells) == 3

    ids = {cell.condition_id for cell in cells}
    seen = [" ".join(map(str, call)) for call in factory.runner.calls]
    seen += [str(env_value) for env_value in ctx.compose.env.values()]
    for path in (factory.repo / "runs").rglob("*"):
        seen.append(str(path.relative_to(factory.repo)))
        if path.is_file():
            seen.append(path.read_text())
    assert [text for text in seen if any(name in text for name in ids)] == []
    assert not list((factory.repo / "runs").rglob("condition.json"))
    assert sorted(path.name for path in (factory.repo / "runs/test-run").iterdir()) == [
        "cell001",
        "cell002",
        "cell003",
    ]


def test_every_command_of_a_cell_gets_its_run_folder(tmp_path):
    """Not only `up`: what is started later has to write to the same folder."""
    factory = ContextFactory(tmp_path)
    ctx = factory.context()
    ctx.compose.env["RL_RUN_DIR"] = "/runs/left-over"
    seen = []

    class Backend(FakeBackend):
        def apply(self, params):
            seen.append(ctx.compose.env["RL_RUN_DIR"])
            return super().apply(params)

    ctx.backend_factory = Backend
    assert run_cells(ctx, expand_cells(load_matrix(QUICK), reps=1)[:2]) == 2
    assert seen == ["/runs/test-run/cell001", "/runs/test-run/cell002"]


def test_each_cell_gets_a_fresh_backend(tmp_path):
    factory = ContextFactory(tmp_path)
    ctx = factory.context()
    created: list[FakeBackend] = []

    def backend_factory() -> FakeBackend:
        backend = FakeBackend()
        created.append(backend)
        return backend

    ctx.backend_factory = backend_factory
    cells = expand_cells(load_matrix(QUICK), reps=1)[:2]

    assert run_cells(ctx, cells) == 2
    assert len(created) == 2
    assert factory.backend.applied == []


def test_condition_records_the_compose_image_id(tmp_path):
    factory = ContextFactory(tmp_path)
    matrix_path = tmp_path / "matrix.yaml"
    matrix_path.write_text(
        "duration_s: 8\nwarmup_s: 0\n"
        "conditions:\n  - {id: c, loss_pct: 0, delay_ms: 0}\nprofiles: [tuned]\n",
        encoding="utf-8",
    )
    env = {key: value for key, value in factory.compose.env.items() if key != "RL_IMAGE"}

    code = sweep.main(
        action="sweep",
        run=factory.runner,
        repo_root=factory.repo,
        env=env,
        clock=factory.clock,
        backend=factory.backend,
        collector_factory=factory.collector_factory,
        git_sha="deadbeef",
        matrix=str(matrix_path),
        out=str(factory.out_root),
        reps=1,
    )

    assert code == 0
    condition = json.loads(
        (factory.out_root / "c" / "tuned" / "rep01" / "condition.json").read_text()
    )
    assert condition["image_id"] == "sha256:image"


def test_cell_timing_and_bags(tmp_path):
    factory = ContextFactory(tmp_path)
    ctx = factory.context()
    cell = first_cell(QUICK, "c05_l40_d300_r1000", "baseline")
    ok, reason = run_cell(ctx, cell)
    assert ok, reason
    assert factory.clock.sleeps == [5, 30, 2.6]

    assert factory.runner.called("exec -d -T rover ros2 bag record -s mcap")
    assert factory.runner.called("exec -d -T base ros2 bag record -s mcap")
    assert factory.runner.called(
        f"--regex {bag_regex('rover')} -o /runs/test-run/cell001/bag_rover"
    )
    assert factory.runner.called("exec -T rover pkill -INT -f")
    assert factory.runner.called("exec -T base pkill -INT -f")


def test_a_side_records_only_what_it_sends_or_uses():
    """Recording a topic is subscribing to it, so it would cross the measured link."""
    topics = yaml.safe_load((REPO_ROOT / "configs" / "topics.yaml").read_text())["topics"]
    for side in ("rover", "base"):
        recorded = {t["name"] for t in topics if re.search(bag_regex(side), t["name"])}
        assert recorded == {t["name"] for t in topics if side == t["pub"] or side in t["sub"]}
        assert set(BAG_REQUIRED_TOPICS) <= recorded
    # The decoded pictures for the dashboard: 58 kB each, made and used on the base.
    assert not re.search(bag_regex("rover"), "/rl/video/thumb")
    assert re.search(bag_regex("base"), "/rl/video/thumb")
    # A name that only starts or ends like a recorded one is not recorded.
    assert not re.search(bag_regex("base"), "/rl/video/thumb_other")
    assert not re.search(bag_regex("base"), "/other/rl/video/thumb")


def test_resume_skips_done_cells(tmp_path):
    factory = ContextFactory(tmp_path)
    ctx = factory.context()
    matrix = load_matrix(QUICK)
    cells = expand_cells(matrix, reps=1)[:4]
    for cell in cells:
        finish_cell(ctx, cell)
    factory.backend.applied.clear()
    factory.collectors.clear()

    done = run_cells(ctx, cells, resume=True)
    assert done == 4
    assert factory.backend.applied == []
    assert not factory.collectors


@pytest.mark.parametrize(
    ("field", "value", "reason"),
    [
        ("image_id", "sha256:rebuilt", "another image"),
        ("git_sha", "f00d", "another commit"),
        ("seed", 8, "another seed"),
        ("warmup_s", 9.0, "different settings"),
        ("duration_s", 9.0, "different settings"),
    ],
)
def test_resume_never_mixes_two_versions(tmp_path, capsys, field, value, reason):
    """Else a rebuild with a changed default leaves old and new cells in one table."""
    factory = ContextFactory(tmp_path)
    ctx = factory.context()
    cell = expand_cells(load_matrix(QUICK), reps=1)[0]
    finish_cell(ctx, cell)
    ctx.run_id = "second-run"
    setattr(ctx, field, value)
    assert run_cells(ctx, [cell], resume=True) == 1
    assert f"it was measured with {reason}" in capsys.readouterr().out
    assert run_cells(ctx, [cell], resume=True) == 1
    assert "SKIP (done)" in capsys.readouterr().out


@pytest.mark.parametrize("waits", [True, False])
def test_resume_repairs_contended_cells_when_it_waits_for_quiet(tmp_path, capsys, waits):
    factory = ContextFactory(tmp_path)
    ctx = factory.context()
    cell = expand_cells(load_matrix(QUICK), reps=1)[0]
    stats_path = finish_cell(ctx, cell) / "host_stats.json"
    stats = json.loads(stats_path.read_text())
    stats_path.write_text(json.dumps(stats | {"load_avg_max": 9.0}))
    ctx.run_id = "second-run"
    # Without the wait it would only measure the same busy machine again.
    ctx.quiet = QuietWait(max_load=5.0, max_wait_s=0.0) if waits else None
    assert run_cells(ctx, [cell], resume=True) == 1
    assert ("the machine was busy" in capsys.readouterr().out) == waits


def test_failing_cell_is_recorded_and_sweep_continues(tmp_path, capsys):
    factory = ContextFactory(tmp_path, fail_losses={0.0})
    ctx = factory.context()
    matrix = load_matrix(QUICK)
    cells = expand_cells(matrix, reps=1)[:4]

    done = run_cells(ctx, cells)
    assert done == 2
    captured = capsys.readouterr()
    assert "ERROR: cell c00_clean_d50 baseline rep01 failed" in captured.err

    failed_dir = factory.out_root / cells[0].relpath()
    assert not (failed_dir / "done.marker").exists()
    assert (failed_dir / "host_stats.json").is_file()
    assert (factory.out_root / cells[2].relpath() / "done.marker").is_file()


@pytest.mark.parametrize("name", ["host_stats.json", "condition.json"])
def test_a_full_disk_fails_the_cell_and_brings_the_stack_down(tmp_path, monkeypatch, name):
    factory = ContextFactory(tmp_path)
    cells = expand_cells(load_matrix(QUICK), reps=1)[:2]
    write, failures = Path.write_text, []

    def full_once(path, *args, **kwargs):
        if path.name == name and not failures:
            failures.append(path)
            raise OSError(28, "No space left on device")
        return write(path, *args, **kwargs)

    monkeypatch.setattr(Path, "write_text", full_once)
    downs = []
    run_compose = factory.compose.run_compose

    def seen(*args, **kwargs):
        downs.append(args[0])
        return run_compose(*args, **kwargs)

    monkeypatch.setattr(factory.compose, "run_compose", seen)

    assert run_cells(factory.context(), cells) == 1
    assert failures and not (factory.out_root / cells[0].relpath() / "done.marker").exists()
    assert downs.count("down") >= 2


@pytest.mark.parametrize(
    ("side", "line", "ok"),
    [
        ("rover", '{"event":"router_exited","t_ns":1,"code":139}', False),
        ("base", '{"event":"router_exited","t_ns":1,"code":0}', False),
        # A planned restart, and what the nodes saw of it, belong to the measurement.
        ("rover", '{"event":"router_restarted","t_ns":1}', True),
        ("base", '{"event":"session_lost","t_ns":1}', True),
    ],
)
def test_a_cell_whose_router_died_fails(tmp_path, monkeypatch, side, line, ok):
    factory = ContextFactory(tmp_path)
    cell = expand_cells(load_matrix(QUICK), reps=1)[0]

    def stop_after_the_event(*args, **kwargs):
        (run_dir,) = (factory.repo / "runs" / "test-run").iterdir()
        (run_dir / side).mkdir(exist_ok=True)
        (run_dir / side / "zenoh_events.jsonl").write_text(line + "\n")
        return stop_bags(*args, **kwargs)

    monkeypatch.setattr("rover_link_harness.sweep.stop_bags", stop_after_the_event)

    done, reason = run_cell(factory.context(), cell)

    assert done is ok
    assert (factory.out_root / cell.relpath() / "done.marker").exists() is ok
    if not ok:
        code = json.loads(line)["code"]
        assert reason == f"the router on {side} ended by itself with code {code}"


def test_stop_bags_kills_after_timeout(tmp_path):
    factory = ContextFactory(tmp_path, stubborn_bag=True)
    ctx = factory.context()
    cell = first_cell(QUICK, "c00_clean_d50", "baseline")
    ok, reason = run_cell(ctx, cell)
    assert ok, reason
    assert factory.runner.called("exec -T rover pkill -KILL -f")


def test_main_sweep_resume_prints_complete_line(tmp_path, capsys):
    factory = ContextFactory(tmp_path)
    matrix = load_matrix(QUICK)
    for cell in expand_cells(matrix, reps=1):
        finish_cell(factory.context(), cell)
    factory.backend.applied.clear()

    code = sweep.main(
        action="sweep",
        run=factory.runner,
        repo_root=factory.repo,
        env=factory.compose.env,
        clock=factory.clock,
        backend=factory.backend,
        collector_factory=factory.collector_factory,
        git_sha="deadbeef",
        image_id="sha256:image",
        matrix=str(QUICK),
        out=str(factory.out_root),
        reps=1,
        resume=True,
    )
    assert code == 0
    assert capsys.readouterr().out.splitlines()[-1] == "SWEEP COMPLETE: 12/12 cells"
    assert factory.backend.applied == []


def test_main_run_condition_selects_one_cell(tmp_path, capsys):
    factory = ContextFactory(tmp_path)
    code = sweep.main(
        action="run-condition",
        run=factory.runner,
        repo_root=factory.repo,
        env=factory.compose.env,
        clock=factory.clock,
        backend=factory.backend,
        collector_factory=factory.collector_factory,
        git_sha="deadbeef",
        image_id="sha256:image",
        matrix=str(QUICK),
        condition="c03_l20_d100_r2000",
        profile="tuned",
        out=str(factory.out_root),
        rep=1,
    )
    assert code == 0
    assert capsys.readouterr().out.splitlines()[-1] == (
        "CONDITION COMPLETE: c03_l20_d100_r2000 tuned rep01"
    )
    assert factory.out_root / "c03_l20_d100_r2000" / "tuned" / "rep01" / "done.marker"

    with pytest.raises(ValueError):
        sweep.main(
            action="run-condition",
            run=factory.runner,
            repo_root=factory.repo,
            env=factory.compose.env,
            clock=factory.clock,
            backend=factory.backend,
            collector_factory=factory.collector_factory,
            matrix=str(QUICK),
            condition="nope",
            profile="tuned",
            out=str(factory.out_root),
            rep=1,
        )


def test_host_stats_collector_parses_uptime_and_stats(tmp_path):
    factory = ContextFactory(tmp_path)
    collector = HostStatsCollector(compose=factory.compose, clock=factory.clock, interval_s=5.0)
    collector.sample_once()
    assert collector.load_samples == [3.5]
    assert len(collector.docker_stats) == 1
    entry = collector.docker_stats[0]
    assert entry["name"] == "rover-link-rover-1"
    assert entry["cpu_pct"] == pytest.approx(12.5)
    assert entry["mem_mib"] == pytest.approx(120.0)

    stats = collector.finish(1000, 2000)
    assert stats["load_avg_max"] == 3.5
    assert stats["t_start_ns"] == 1000
    assert stats["t_end_ns"] == 2000


def test_host_stats_say_so_when_the_load_could_not_be_read(tmp_path, monkeypatch):
    monkeypatch.setattr("rover_link_harness.sweep.read_load", lambda compose: None)
    factory = ContextFactory(tmp_path)
    collector = HostStatsCollector(compose=factory.compose, clock=factory.clock)
    collector.sample_once()

    stats = collector.finish(1000, 2000)

    assert stats["load_avg_max"] is None
    assert stats["load_avg_samples"] == []
