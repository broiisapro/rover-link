"""Sweep runner: resumable measurement cells with MCAP bags (FR-1.14/FR-1.18).

One cell is one (condition, profile, repetition). For each cell the runner
starts a fresh stack with ``RL_PROFILE`` and a per-cell ``RL_RUN_DIR``, waits
for readiness, starts ``ros2 bag record -s mcap`` detached in both containers
(each side records the topics it sends or uses, see ``bag_regex``), applies the
condition, measures, waits the grace period, stops the bags with SIGINT, clears
the impairment, writes ``condition.json`` and ``host_stats.json``, copies the
cell to the output layout and writes
``done.marker``. Decisions K26 (layout) and K27 (timing) apply.

Matrix YAML schema, documented at the top of every file in
``configs/sweeps/``::

    duration_s: int            # measurement window
    warmup_s: float = 5        # excluded window after apply (K27)
    rerun_mode: str = "off"    # connect | save | both | off (K38)
    conditions:
      - id: str
        loss_pct: float
        loss_model: bernoulli | gemodel
        ge: {p: float, r: float, h: float, k: float}
        delay_ms: int
        jitter_ms: int = 0
        rate_kbit: int | null  # null = no cap
        limit_pkts: int | null # null = 100 ms of bytes, see impair/netem.py
    profiles: [baseline, tuned]

Runs write under ``runs/<run_id>/<condition>/<profile>/rep<NN>/``; the copy
lands under ``<out>/<condition>/<profile>/rep<NN>/`` with a ``done.marker``.
``--resume`` skips cells whose marker exists. A failing cell is recorded
without a marker, the sweep continues, and the final line is
``SWEEP COMPLETE: <done>/<total> cells`` with a non-zero exit code if any
cell failed.
"""

from __future__ import annotations

import json
import re
import shutil
import subprocess
import sys
import threading
import time
from collections.abc import Callable, Sequence
from dataclasses import dataclass
from pathlib import Path
from typing import Literal

import yaml
from pydantic import BaseModel, ConfigDict, field_validator

from rover_link_harness.compose import SIDES, Compose, ComposeError, Run, run_command
from rover_link_harness.impair.base import ImpairBackend
from rover_link_harness.impair.netem import NetemBackend
from rover_link_harness.render_zenoh import TOPICS_PATH
from rover_link_harness.schemas import ConditionJson, ConditionParams, GEParams

BAG_COMMAND: tuple[str, ...] = (
    "ros2",
    "bag",
    "record",
    "-s",
    "mcap",
)
BAG_STOP_TIMEOUT_S = 10.0
LOAD_RE = re.compile(r"load averages?:\s*([\d.]+)")


class MatrixCondition(BaseModel):
    model_config = ConfigDict(extra="forbid")

    id: str
    loss_pct: float = 0.0
    loss_model: Literal["bernoulli", "gemodel"] = "bernoulli"
    ge: GEParams | None = None
    delay_ms: int = 0
    jitter_ms: int = 0
    rate_kbit: int | None = None
    limit_pkts: int | None = None

    def to_params(self) -> ConditionParams:
        if self.loss_model == "gemodel" and self.ge is None:
            raise ValueError(f"condition {self.id!r}: gemodel needs ge parameters")
        return ConditionParams(
            loss_pct=self.loss_pct,
            loss_model=self.loss_model,
            ge=self.ge,
            delay_ms=self.delay_ms,
            jitter_ms=self.jitter_ms,
            rate_kbit=self.rate_kbit,
            limit_pkts=self.limit_pkts,
        )


class Matrix(BaseModel):
    model_config = ConfigDict(extra="forbid")

    duration_s: int
    warmup_s: float = 5.0
    rerun_mode: Literal["connect", "save", "both", "off"] = "off"
    conditions: list[MatrixCondition]
    profiles: list[Literal["baseline", "tuned"]]

    @field_validator("rerun_mode", mode="before")
    @classmethod
    def _unquoted_off(cls, value: object) -> object:
        # YAML 1.1 reads an unquoted ``off`` as False.
        return "off" if value is False else value

    def check_ids(self) -> None:
        seen = set()
        for cond in self.conditions:
            if cond.id in seen:
                raise ValueError(f"duplicate condition id: {cond.id!r}")
            seen.add(cond.id)


@dataclass(frozen=True)
class CellSpec:
    condition_id: str
    profile: str
    rep: int
    params: ConditionParams

    def relpath(self) -> Path:
        return Path(self.condition_id) / self.profile / f"rep{self.rep:02d}"

    def label(self) -> str:
        return f"{self.condition_id} {self.profile} rep{self.rep:02d}"


def load_matrix(path: Path) -> Matrix:
    with open(path, encoding="utf-8") as handle:
        data = yaml.safe_load(handle)
    if not isinstance(data, dict):
        raise ValueError(f"{path}: matrix must be a mapping")
    matrix = Matrix.model_validate(data)
    matrix.check_ids()
    return matrix


def expand_cells(matrix: Matrix, reps: int = 1) -> list[CellSpec]:
    """Expand conditions x profiles x reps in a deterministic order."""
    specs: list[CellSpec] = []
    for condition in matrix.conditions:
        params = condition.to_params()
        for profile in matrix.profiles:
            for rep in range(1, reps + 1):
                specs.append(
                    CellSpec(
                        condition_id=condition.id,
                        profile=profile,
                        rep=rep,
                        params=params,
                    )
                )
    return specs


class RealClock:
    def now_ns(self) -> int:
        return time.time_ns()

    def sleep(self, seconds: float) -> None:
        time.sleep(seconds)

    def run_id(self) -> str:
        return time.strftime("%Y%m%d-%H%M%S")


class HostStatsCollector:
    """Samples the host load average and project container stats while a cell runs."""

    def __init__(self, *, compose: Compose, clock: RealClock, interval_s: float = 5.0) -> None:
        self.compose = compose
        self.clock = clock
        self.interval_s = interval_s
        self.load_samples: list[float] = []
        self.docker_stats: list[dict] = []
        self._stop = threading.Event()
        self._thread: threading.Thread | None = None

    def sample_once(self) -> None:
        load = self._read_load()
        if load is not None:
            self.load_samples.append(load)
        self._read_docker_stats()

    def _read_load(self) -> float | None:
        result = self.compose.run(["uptime"], self.compose.env)
        if result.returncode != 0:
            return None
        match = LOAD_RE.search(result.stdout)
        return float(match.group(1)) if match else None

    def _read_docker_stats(self) -> None:
        result = self.compose.compose_output("stats", "--no-stream", "--format", "json")
        if result.returncode != 0:
            return
        t_ns = self.clock.now_ns()
        for line in result.stdout.splitlines():
            line = line.strip()
            if not line:
                continue
            try:
                entry = json.loads(line)
            except json.JSONDecodeError:
                continue
            self.docker_stats.append(
                {
                    "name": str(entry.get("Name", "")),
                    "cpu_pct": _percent(entry.get("CPUPerc", "0%")),
                    "mem_mib": _mib(entry.get("MemUsage", "0B")),
                    "t_ns": t_ns,
                }
            )

    def start(self) -> None:
        if self._thread is not None:
            return
        self._stop.clear()
        self.sample_once()
        self._thread = threading.Thread(target=self._loop, daemon=True)
        self._thread.start()

    def _loop(self) -> None:
        while not self._stop.wait(self.interval_s):
            self.sample_once()

    def stop(self) -> None:
        if self._thread is None:
            return
        self._stop.set()
        self._thread.join(timeout=5.0)
        self._thread = None

    def finish(self, t_start_ns: int, t_end_ns: int) -> dict:
        self.stop()
        samples = self.load_samples or [0.0]
        return {
            "load_avg_max": max(samples),
            "load_avg_samples": list(samples),
            "docker_stats": list(self.docker_stats),
            "t_start_ns": t_start_ns,
            "t_end_ns": t_end_ns,
        }


def _percent(text: str) -> float:
    try:
        return float(str(text).strip().rstrip("%"))
    except ValueError:
        return 0.0


_UNITS_MIB = {
    "b": 1.0 / (1024 * 1024),
    "kib": 1.0 / 1024,
    "mib": 1.0,
    "gib": 1024.0,
    "tib": 1024.0**2,
}


def _mib(text: str) -> float:
    token = str(text).split("/")[0].strip()
    match = re.match(r"([\d.]+)\s*([A-Za-z]+)", token)
    if not match:
        return 0.0
    value = float(match.group(1))
    return value * _UNITS_MIB.get(match.group(2).lower(), 1.0)


@dataclass
class CellContext:
    compose: Compose
    backend: ImpairBackend
    runs_root: Path
    out_root: Path
    run_id: str
    duration_s: int
    warmup_s: float
    seed: int
    git_sha: str
    image_id: str
    clock: RealClock
    collector_factory: Callable[[], HostStatsCollector]
    backend_factory: Callable[[], ImpairBackend] | None = None


def bag_regex(side: str) -> str:
    """The topics to record on one side: those it publishes or subscribes to.

    A recorder is a subscriber. A topic that only the other side needs would
    cross the impaired link just to be recorded: the base's decoded pictures for
    the dashboard, 58 kB each, took the bandwidth that teleop needed.
    """
    table = yaml.safe_load(TOPICS_PATH.read_text(encoding="utf-8"))
    names = [t["name"] for t in table["topics"] if side == t["pub"] or side in t["sub"]]
    return f"^({'|'.join(names)})$"


def start_bags(compose: Compose, cell_dir: str) -> None:
    for side in SIDES:
        result = compose.compose_output(
            "exec",
            "-d",
            "-T",
            side,
            *BAG_COMMAND,
            "--regex",
            bag_regex(side),
            "-o",
            f"{cell_dir}/bag_{side}",
        )
        if result.returncode != 0:
            reason = " ".join((result.stderr or result.stdout).split())
            raise ComposeError(f"could not start the bag on {side}: {reason}")


def wait_for_bags(compose: Compose, clock: RealClock, timeout_s: float = 10.0) -> None:
    for side in SIDES:
        deadline = clock.now_ns() + int(timeout_s * 1e9)
        while clock.now_ns() < deadline:
            result = compose.exec_in(side, ["pgrep", "-f", "ros2 bag record"])
            if result.returncode == 0:
                break
            clock.sleep(0.2)
        else:
            raise ComposeError(f"bag recording did not start on {side}")


def stop_bags(compose: Compose, clock: RealClock, timeout_s: float = BAG_STOP_TIMEOUT_S) -> None:
    for side in SIDES:
        compose.exec_in(side, ["pkill", "-INT", "-f", "ros2 bag record"])
        deadline = clock.now_ns() + int(timeout_s * 1e9)
        while clock.now_ns() < deadline:
            result = compose.exec_in(side, ["pgrep", "-f", "ros2 bag record"])
            if result.returncode != 0:
                break
            clock.sleep(0.2)
        else:
            compose.exec_in(side, ["pkill", "-KILL", "-f", "ros2 bag record"])


def run_cell(ctx: CellContext, cell: CellSpec) -> tuple[bool, str]:
    """Run one cell. Returns (ok, reason). Never raises for a failing cell."""
    rel = cell.relpath()
    run_dir_host = ctx.runs_root / ctx.run_id / rel
    run_dir_container = f"/runs/{ctx.run_id}/{rel.as_posix()}"
    out_dir = ctx.out_root / rel
    run_dir_host.mkdir(parents=True, exist_ok=True)

    # Every cell runs in fresh containers, and Docker can assign the radio
    # network to a different interface name than in the previous cell. A new
    # backend per cell re-resolves each side's radio interface instead of
    # reusing a cached name that may now point at the ground network.
    backend = ctx.backend_factory() if ctx.backend_factory is not None else ctx.backend
    collector = ctx.collector_factory()
    bags_started = False
    applied = False
    collector_started = False
    t_start_ns = t_warm_ns = t_end_ns = ctx.clock.now_ns()
    readback = None
    failure: str | None = None

    try:
        try:
            ctx.compose.run_compose("down", "-v", "--remove-orphans")
        except ComposeError:
            pass
        ctx.compose.up(profile=cell.profile, run_dir=run_dir_container)
        collector.start()
        collector_started = True
        start_bags(ctx.compose, run_dir_container)
        wait_for_bags(ctx.compose, ctx.clock)
        bags_started = True

        readback = backend.apply(cell.params)
        applied = True
        t_start_ns = ctx.clock.now_ns()
        t_warm_ns = t_start_ns + int(ctx.warmup_s * 1e9)
        t_end_ns = t_warm_ns + int(ctx.duration_s * 1e9)

        ctx.clock.sleep(ctx.warmup_s)
        ctx.clock.sleep(ctx.duration_s)
        grace_s = 2.0 + 2.0 * cell.params.delay_ms / 1000.0
        ctx.clock.sleep(grace_s)

        stop_bags(ctx.compose, ctx.clock)
        bags_started = False
        backend.clear()
        applied = False
    except Exception as exc:  # keep the sweep alive on any cell-level error
        message = str(exc).strip()
        failure = message or type(exc).__name__
    finally:
        if bags_started:
            try:
                stop_bags(ctx.compose, ctx.clock)
            except Exception:
                pass
        if applied:
            try:
                backend.clear()
            except Exception:
                pass
        if collector_started:
            collector.stop()

        stats = collector.finish(t_start_ns, t_end_ns)
        (run_dir_host / "host_stats.json").write_text(
            json.dumps(stats, indent=2) + "\n", encoding="utf-8"
        )
        if readback is not None:
            condition = ConditionJson(
                condition_id=cell.condition_id,
                profile=cell.profile,
                rep=cell.rep,
                params=cell.params,
                readback={"rover": readback.rover, "base": readback.base},
                t_start_ns=t_start_ns,
                t_warm_ns=t_warm_ns,
                t_end_ns=t_end_ns,
                backend=backend.name,
                git_sha=ctx.git_sha,
                image_id=ctx.image_id,
                seed=ctx.seed,
            )
            (run_dir_host / "condition.json").write_text(
                condition.model_dump_json(indent=2) + "\n", encoding="utf-8"
            )

        if out_dir.exists():
            shutil.rmtree(out_dir, ignore_errors=True)
        shutil.copytree(run_dir_host, out_dir, dirs_exist_ok=True)

        if failure is None:
            (out_dir / "done.marker").write_text("done\n", encoding="utf-8")

        try:
            ctx.compose.run_compose("down", "-v", "--remove-orphans")
        except ComposeError:
            pass

    return failure is None, failure or ""


def run_cells(ctx: CellContext, cells: Sequence[CellSpec], *, resume: bool = False) -> int:
    """Run cells, skipping done ones when resuming. Returns the done count."""
    done = 0
    for cell in cells:
        out_dir = ctx.out_root / cell.relpath()
        if resume and (out_dir / "done.marker").exists():
            print(f"SKIP (done): {cell.label()}")
            done += 1
            continue
        try:
            ok, reason = run_cell(ctx, cell)
        except KeyboardInterrupt:
            print("INTERRUPTED: stopping the current stack", file=sys.stderr)
            try:
                ctx.compose.run_compose("down", "-v", "--remove-orphans")
            except ComposeError:
                pass
            raise
        if ok:
            done += 1
            print(f"DONE: {cell.label()}")
        else:
            print(f"ERROR: cell {cell.label()} failed: {reason}", file=sys.stderr)
    return done


def default_git_sha(repo_root: Path) -> str:
    result = subprocess.run(
        ["git", "-C", str(repo_root), "rev-parse", "HEAD"],
        capture_output=True,
        text=True,
    )
    return result.stdout.strip() if result.returncode == 0 else "unknown"


def default_image_id(run: Run, env: dict[str, str], compose: Compose | None = None) -> str:
    image = env.get("RL_IMAGE")
    if not image and compose is not None:
        result = compose.compose_output("config", "--images")
        if result.returncode == 0:
            images = sorted({line.strip() for line in result.stdout.splitlines() if line.strip()})
            if images:
                image = images[0]
    image = image or "rover-link:dev"
    result = run(["docker", "image", "inspect", image, "--format", "{{.Id}}"], env)
    return result.stdout.strip() if result.returncode == 0 else "unknown"


def main(
    *,
    action: str,
    run: Run = run_command,
    repo_root: Path | str | None = None,
    env: dict[str, str] | None = None,
    clock: RealClock | None = None,
    backend: ImpairBackend | None = None,
    collector_factory: Callable[[], HostStatsCollector] | None = None,
    git_sha: str | None = None,
    image_id: str | None = None,
    **options: object,
) -> int:
    matrix_path = Path(str(options["matrix"]))
    matrix = load_matrix(matrix_path)
    out_root = Path(str(options["out"]))
    compose = Compose(run=run, repo_root=repo_root, env=env)
    compose.env["RL_RERUN_MODE"] = matrix.rerun_mode
    clock = clock or RealClock()
    backend_factory: Callable[[], ImpairBackend] | None = None
    if backend is None:

        def make_backend() -> ImpairBackend:
            return NetemBackend(compose.exec_in)

        backend_factory = make_backend
        backend = make_backend()
    collector_factory = collector_factory or (
        lambda: HostStatsCollector(compose=compose, clock=clock)
    )

    if action == "run-condition":
        wanted = str(options["condition"])
        profile = str(options["profile"])
        rep = int(options.get("rep") or 1)
        if profile not in matrix.profiles:
            raise ValueError(f"profile {profile!r} is not in {matrix_path}")
        cells = [cell for cell in expand_cells(matrix, reps=rep) if cell.condition_id == wanted]
        if not cells:
            known = ", ".join(condition.id for condition in matrix.conditions)
            raise ValueError(f"condition {wanted!r} is not in {matrix_path} (known: {known})")
        cells = [cell for cell in cells if cell.rep == rep and cell.profile == profile]
        if not cells:
            raise ValueError(f"repetition {rep} of {wanted!r} has no {profile} cell")
    elif action == "sweep":
        reps = int(options.get("reps") or 1)
        if reps < 1:
            raise ValueError("reps must be at least 1")
        cells = expand_cells(matrix, reps=reps)
    else:
        raise ValueError(f"unknown sweep action: {action!r}")

    ctx = CellContext(
        compose=compose,
        backend=backend,
        runs_root=compose.repo_root / "runs",
        out_root=out_root,
        run_id=f"{matrix_path.stem}-{clock.run_id()}",
        duration_s=matrix.duration_s,
        warmup_s=matrix.warmup_s,
        seed=int(compose.env.get("RL_SEED", "42")),
        git_sha=git_sha if git_sha is not None else default_git_sha(compose.repo_root),
        image_id=image_id if image_id is not None else default_image_id(run, compose.env, compose),
        clock=clock,
        collector_factory=collector_factory,
        backend_factory=backend_factory,
    )
    resume = bool(options.get("resume", False))
    done = run_cells(ctx, cells, resume=resume)

    if action == "run-condition":
        cell = cells[0]
        if done == 1:
            print(f"CONDITION COMPLETE: {cell.label()}")
            return 0
        print(f"CONDITION FAILED: {cell.label()}", file=sys.stderr)
        return 1

    print(f"SWEEP COMPLETE: {done}/{len(cells)} cells")
    return 0 if done == len(cells) else 1
