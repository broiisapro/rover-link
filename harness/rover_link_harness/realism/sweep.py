"""Sweeps in which the link changes all the time: recorded traces and drives.

``rover-link sweep`` comes here when a matrix file says ``kind: realism``::

    kind: realism
    duration_s: 60           # for traces; a scenario lasts as long as its drive
    warmup_s: 5
    rerun_mode: off
    profiles: [baseline, tuned]
    traces:                  # ids from configs/traces/manifest.yaml
      - raca-car-1
      - {id: raca-train-1, offset_s: 120}
    scenarios: [crater_descent]   # files in configs/scenarios/mobility
    schedule: {min_kbit: 200, max_kbit: 4000}   # how traces are rescaled
    ranges: [[100, 2000], [400, 8000]]          # instead: each trace once per range

A cell is measured by ``rover_link_harness.sweep.run_cell``, exactly like a cell
with fixed conditions. Only the backend differs: :class:`TracePlayers` starts
the two players of ``docker/compose.trace.yaml`` where netem is set once
otherwise. Step 0 of the schedule is when measuring starts; the link has its
settings during the warm-up already. In a scenario the drive starts then too.

While a stack runs, its schedule is in ``schedules/<run id>/``, which only the
players see. ``runs/`` is mounted into the rover and base, so it never goes
there. Once the stack is down, it moves to the cell's results:

    schedule.jsonl            what the link was asked to do
    rover/player_log.jsonl    what was applied on that side and when
    base/player_log.jsonl
    realism.json              which trace or scenario this was

``realism_plan.json`` in the results folder lists every run that was asked for,
so that ``rover-link gate`` can tell when some are missing.

A cell fails when a step was not applied, or when measuring or the drive did not
start with step 0. A player that was late does not fail it: ``player_ok`` in its
log says so.
"""

from __future__ import annotations

import dataclasses
import json
import re
import shutil
import sys
from collections.abc import Callable, Sequence
from dataclasses import dataclass
from pathlib import Path
from typing import Annotated, Any, Literal

import yaml
from pydantic import BaseModel, ConfigDict, Field, field_validator, model_validator

from rover_link_harness import sweep
from rover_link_harness.compose import SIDES, Compose, ComposeError, Run, one_line, run_command
from rover_link_harness.impair.base import ImpairError
from rover_link_harness.impair.netem import NetemBackend, parse_readback, readback_matches
from rover_link_harness.realism.scenario import SCENARIO_DIR, Scenario, load_scenario
from rover_link_harness.realism.scenario import schedule as scenario_schedule
from rover_link_harness.schemas import ConditionJson, ConditionParams, ProbeResult, Readback
from rover_link_harness.sweep import CellContext, CellSpec, HostStatsCollector, QuietWait, RealClock
from rover_link_harness.traces import mahimahi, raca4g
from rover_link_harness.traces.fetch import DATA_DIR, locate
from rover_link_harness.traces.manifest import load_manifest
from rover_link_harness.traces.schedule import (
    ScheduleConfig,
    Step,
    from_series,
    read_schedule,
    write_schedule,
)

OVERLAY = "docker/compose.trace.yaml"
SCHEDULE_ENV = "RL_SCHEDULE_DIR"
SCHEDULE_FILE = "schedule.jsonl"
START_FILE = "start.json"
SOURCE_FILE = "realism.json"
PLAYER_LOG = "player_log.jsonl"
PLAN_FILE = "realism_plan.json"
MONITORS = ("link_monitor_rover", "link_monitor_base")
RELEASE_FILE = "drive_release.json"
PLAYERS = tuple(f"impair-{side}" for side in SIDES)

# Between writing the start time and the warm-up: the players put step 0 in
# place, and both sides are read back.
SETTLE_S = 5.0
POLL_S = 0.2
# The path check allows 0.5 m, which is 0.25 s at 2 m/s.
MAX_RELEASE_ERROR_NS = 250_000_000
# Half of the shortest step. The analysis looks up the link by the time since
# measuring began, so an outage comes that much earlier than it expects.
MAX_START_ERROR_NS = 50_000_000

# Runs in the base container. A `ros2 param set` takes a second or two to start,
# so this is ready before the drive has to begin and then only makes the call.
RELEASE_DRIVE = """
import json, sys, time
import rclpy
from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
from rcl_interfaces.srv import SetParameters
t_zero_ns, out = int(sys.argv[1]), sys.argv[2]
rclpy.init()
node = rclpy.create_node("drive_release")
client = node.create_client(SetParameters, "/driver_node/set_parameters")
ready = client.wait_for_service(timeout_sec=max(0.0, (t_zero_ns - time.time_ns()) / 1e9))
value = ParameterValue(type=ParameterType.PARAMETER_BOOL, bool_value=False)
request = SetParameters.Request(parameters=[Parameter(name="hold_drive", value=value)])
while time.time_ns() < t_zero_ns:
    time.sleep(min(0.01, max(0.0, (t_zero_ns - time.time_ns()) / 1e9)))
asked_ns = time.time_ns()
future = client.call_async(request)
rclpy.spin_until_future_complete(node, future, timeout_sec=5.0)
answer = future.result() if future.done() else None
done = bool(ready and answer and all(result.successful for result in answer.results))
line = {"t_zero_ns": t_zero_ns, "asked_ns": asked_ns, "done_ns": time.time_ns(), "ok": done}
with open(out, "w") as handle:
    json.dump(line, handle)
"""


class _Strict(BaseModel):
    model_config = ConfigDict(extra="forbid", frozen=True)


class TraceEntry(_Strict):
    id: str
    offset_s: Annotated[float, Field(ge=0)] = 0.0


class Scaling(_Strict):
    """The settings of ``ScheduleConfig`` a matrix may change."""

    min_kbit: int = 200
    max_kbit: int = 4000
    delay_ms: float = 100.0
    loss_pct: float = 5.0
    modulation: str = "qpsk_coded"


class RealismMatrix(_Strict):
    kind: Literal["realism"]
    duration_s: Annotated[float, Field(gt=0)] = 60
    warmup_s: Annotated[float, Field(ge=0)] = 5.0
    rerun_mode: Literal["connect", "save", "both", "off"] = "off"
    profiles: Annotated[tuple[Literal["baseline", "tuned"], ...], Field(min_length=1)]
    traces: tuple[TraceEntry, ...] = ()
    scenarios: tuple[str, ...] = ()
    schedule: Scaling = Scaling()
    ranges: tuple[tuple[int, int], ...] = ()

    @field_validator("rerun_mode", mode="before")
    @classmethod
    def _unquoted_off(cls, value: object) -> object:
        # YAML 1.1 reads an unquoted ``off`` as False.
        return "off" if value is False else value

    @field_validator("traces", mode="before")
    @classmethod
    def _plain_ids(cls, value: object) -> object:
        if not isinstance(value, list | tuple):
            return value
        return [{"id": entry} if isinstance(entry, str) else entry for entry in value]

    @model_validator(mode="after")
    def _each_once(self) -> RealismMatrix:
        names = [entry.id for entry in self.traces] + list(self.scenarios)
        if not names:
            raise ValueError("the matrix needs traces, scenarios or both")
        for name in [*names, *self.profiles]:
            if [*names, *self.profiles].count(name) > 1:
                raise ValueError(f"{name!r} is listed twice")
        if len(set(self.ranges)) != len(self.ranges):
            raise ValueError("a range is listed twice")
        return self


@dataclass(frozen=True)
class Subject:
    """One trace or scenario, ready to be played."""

    name: str
    steps: tuple[Step, ...]
    duration_s: float
    source: dict[str, Any]
    drive: str | None = None
    # Settings of the link monitors, which come with a drive.
    signal: dict[str, str | float] = dataclasses.field(default_factory=dict)


@dataclass(frozen=True)
class Planned:
    """One run that a sweep was asked for, whether or not it has results."""

    condition_id: str
    profile: str
    rep: int
    mobility_mode: str
    min_kbit: int | None = None
    max_kbit: int | None = None

    def label(self) -> str:
        return f"{self.condition_id} {self.profile} rep{self.rep:02d}"


def read_plan(directory: Path | str) -> list[Planned]:
    path = Path(directory) / PLAN_FILE
    if not path.is_file():
        raise ValueError(f"no {PLAN_FILE} in {directory}: nobody can tell which runs are missing")
    return [Planned(**run) for run in json.loads(path.read_text(encoding="utf-8"))]


def write_plan(directory: Path | str, runs: Sequence[Planned]) -> None:
    """Add runs to the plan; several sweeps may go into one folder."""
    directory = Path(directory)
    known = read_plan(directory) if (directory / PLAN_FILE).is_file() else []
    lines = [json.dumps(dataclasses.asdict(run)) for run in dict.fromkeys([*known, *runs])]
    directory.mkdir(parents=True, exist_ok=True)
    partial = directory / f"{PLAN_FILE}.partial"
    partial.write_text("[\n" + ",\n".join(lines) + "\n]\n", encoding="utf-8")
    partial.replace(directory / PLAN_FILE)


def load_matrix(path: Path | str) -> RealismMatrix:
    return RealismMatrix.model_validate(yaml.safe_load(Path(path).read_text(encoding="utf-8")))


def _trace(
    entry: TraceEntry,
    matrix: RealismMatrix,
    data_dir: Path | str,
    limits_kbit: tuple[int, int] | None = None,
) -> Subject:
    trace = load_manifest().get(entry.id)
    path = locate(trace, data_dir)
    if trace.kind == "raca4g":
        series = raca4g.load(path, trace.mobility)
    else:
        series = mahimahi.load(path)
    scaling = matrix.schedule.model_dump()
    name = trace.id
    if limits_kbit is not None:
        scaling |= {"min_kbit": limits_kbit[0], "max_kbit": limits_kbit[1]}
        name += "_{}-{}".format(*limits_kbit)
    config = ScheduleConfig(duration_s=matrix.duration_s, offset_s=entry.offset_s, **scaling)
    source = {
        "kind": "trace",
        "trace_id": trace.id,
        "mobility_mode": trace.mobility,
        "sha256": trace.sha256,
        "offset_s": entry.offset_s,
        "schedule": scaling,
    }
    steps = tuple(from_series(series, config))
    if steps[0].is_outage:
        raise ValueError(
            f"{trace.id} is in an outage at {entry.offset_s:g} s, and the link would be dead "
            "during the whole warm-up; choose another offset_s"
        )
    return Subject(name, steps, matrix.duration_s, source)


def _scenario(name: str, seed: int) -> Subject:
    path = SCENARIO_DIR / f"{name}.yaml"
    if not path.is_file():
        known = ", ".join(sorted(file.stem for file in SCENARIO_DIR.glob("*.yaml")))
        raise ValueError(f"unknown scenario {name!r} (known: {known})")
    scenario: Scenario = load_scenario(path)
    source = {
        "kind": "scenario",
        "trace_id": scenario.name,
        "mobility_mode": "scenario",
        "drive": scenario.drive,
        "seed": seed,
    }
    steps = tuple(scenario_schedule(scenario, seed))
    signal = scenario.channel.signal_settings()
    return Subject(scenario.name, steps, scenario.duration_s(seed), source, scenario.drive, signal)


def subjects(matrix: RealismMatrix, seed: int, data_dir: Path | str = DATA_DIR) -> list[Subject]:
    """Every schedule of a matrix, built before anything is started."""
    return [
        _trace(entry, matrix, data_dir, limits)
        for entry in matrix.traces
        for limits in matrix.ranges or (None,)
    ] + [_scenario(name, seed) for name in matrix.scenarios]


def link_in_place(qdiscs: str, classes: str) -> dict:
    """What tc shows of a player's link, in the units ``readback_matches`` takes.

    The player's rate is an htb class, because the tbf of a fixed condition
    can't be changed while it runs. tc prints classes as text only.
    """
    shown = json.loads(qdiscs)
    link = parse_readback(shown)
    rate = re.search(r"^class htb 10:1 .*?\brate (\d+)([KMG]?)bit\b", classes, re.MULTILINE)
    if rate:
        link["rate_kbit"] = int(rate[1]) * 1000 ** " KMG".index(rate[2] or " ") / 1000
    for entry in shown:
        if entry.get("kind") == "bfifo":
            link["queue_bytes"] = entry["options"]["limit"]
    return link


def first_step(steps: Sequence[Step]) -> ConditionParams:
    """What ``condition.json`` calls the condition: the link during the warm-up."""
    step = steps[0]
    if step.loss_pct is None:
        raise ValueError("a schedule has to start with a plain loss_pct")
    return ConditionParams(
        loss_pct=step.loss_pct,
        loss_model="bernoulli",
        delay_ms=round(step.delay_ms),
        jitter_ms=0,
        rate_kbit=step.rate_kbit,
    )


def cell_spec(subject: Subject, profile: str, rep: int) -> CellSpec:
    settings = None
    if subject.drive:
        settings = {"driver_node": {"teleop_profile": subject.drive, "hold_drive": True}}
        settings |= {node: dict(subject.signal) for node in MONITORS}
    return CellSpec(
        condition_id=subject.name,
        profile=profile,
        rep=rep,
        params=first_step(subject.steps),
        params_override=settings,
    )


class TracePlayers:
    """The impairment backend of one cell: two players instead of one ``tc`` call.

    ``apply`` returns at the very moment the warm-up has to begin, so that the
    measuring window ``run_cell`` works out from there starts at step 0.
    """

    name = "trace-player"

    def __init__(
        self,
        compose: Compose,
        clock: RealClock,
        *,
        folder: Path,
        steps: int,
        warmup_s: float,
        drive: bool,
    ) -> None:
        self._compose = compose
        self._clock = clock
        self._folder = folder
        self._steps = steps
        self._warmup_ns = int(warmup_s * 1e9)
        self._release_path = Path()
        self._drive = drive
        self._t_zero_ns = 0

    @property
    def t_zero_ns(self) -> int:
        """When step 0 was due."""
        return self._t_zero_ns

    def probe(self) -> ProbeResult:
        return NetemBackend(self._compose.exec_in).probe()

    def apply(self, cond: ConditionParams) -> Readback:
        begins_ns = self._clock.now_ns() + int(SETTLE_S * 1e9)
        self._t_zero_ns = begins_ns + self._warmup_ns
        if self._drive:
            self._release_drive()
        partial = self._folder / f"{START_FILE}.partial"
        partial.write_text(json.dumps({"t_zero_ns": self._t_zero_ns}) + "\n", encoding="utf-8")
        partial.rename(self._folder / START_FILE)

        interfaces = NetemBackend(self._compose.exec_in)
        shown = {side: self._wait_for(side, interfaces, cond, begins_ns) for side in SIDES}
        left_ns = begins_ns - self._clock.now_ns()
        if left_ns < 0:
            raise ImpairError("the players were not ready in time for the warm-up")
        self._clock.sleep(left_ns / 1e9)
        return Readback(rover=shown["rover"], base=shown["base"], ok=True)

    def _wait_for(
        self, side: str, interfaces: NetemBackend, cond: ConditionParams, until_ns: int
    ) -> dict:
        shown = ["show", "dev", interfaces.interface(side)]
        while True:
            qdiscs = self._compose.exec_in(side, ["tc", "-j", "qdisc", *shown])
            classes = self._compose.exec_in(side, ["tc", "class", *shown])
            if qdiscs.returncode == 0 and classes.returncode == 0:
                link = link_in_place(qdiscs.stdout, classes.stdout)
                if readback_matches(cond, link):
                    return link
            if self._clock.now_ns() >= until_ns:
                logs = self._compose.compose_output("logs", "--tail", "5", f"impair-{side}")
                reason = one_line(logs.stdout + logs.stderr) or "it said nothing"
                raise ImpairError(f"the player of {side} did not set step 0: {reason}")
            self._clock.sleep(POLL_S)

    def _release_drive(self) -> None:
        # The sweep names the run folder, and only the containers were told how.
        asked = self._compose.exec_in("base", ["printenv", "RL_RUN_DIR"])
        run_dir = asked.stdout.strip()
        if asked.returncode != 0 or not run_dir.startswith("/runs/"):
            raise ImpairError(f"the base has no usable run folder: {run_dir or 'none'}")
        out = f"{run_dir}/{RELEASE_FILE}"
        self._release_path = self._compose.repo_root / out.removeprefix("/")
        script = 'source /opt/rl/env.sh && exec python3 -c "$0" "$@"'
        command = ["bash", "-c", script, RELEASE_DRIVE, str(self._t_zero_ns), out]
        result = self._compose.compose_output("exec", "-d", "-T", "base", *command)
        if result.returncode != 0:
            raise ImpairError(f"could not prepare the drive: {one_line(result.stderr)}")

    def clear(self) -> None:
        """Stop the players, which take their queues away, and check their logs."""
        self._compose.run_compose("stop", *PLAYERS)
        for side in SIDES:
            self._check_log(side)
        if self._drive:
            self._check_release()

    def _check_log(self, side: str) -> None:
        path = self._folder / f"player_log_{side}.jsonl"
        try:
            lines = [json.loads(line) for line in path.read_text(encoding="utf-8").splitlines()]
        except (OSError, ValueError) as exc:
            raise ImpairError(f"no usable log from the player of {side}: {exc}") from exc
        summary = lines[-1] if lines else {}
        if not summary.get("summary"):
            raise ImpairError(f"the player of {side} did not finish its log")
        done, failed = summary["steps_applied"], summary["failed"]
        if failed or done != self._steps:
            raise ImpairError(
                f"the player of {side} applied {done} of {self._steps} steps, {failed} failed"
            )
        if lines[0]["due_ns"] != self._t_zero_ns:
            raise ImpairError(f"the player of {side} started at another time than asked")

    def _check_release(self) -> None:
        try:
            release = json.loads(self._release_path.read_text(encoding="utf-8"))
        except (OSError, ValueError) as exc:
            raise ImpairError(f"the drive was not started: {exc}") from exc
        late_ns = release["done_ns"] - self._t_zero_ns
        if not release["ok"] or not 0 <= late_ns <= MAX_RELEASE_ERROR_NS:
            raise ImpairError(
                f"the drive did not start with the schedule: ok {release['ok']}, "
                f"{late_ns / 1e6:.0f} ms late"
            )


def keep_schedule(folder: Path, out_dir: Path, subject: Subject) -> None:
    """Move what the players used and wrote into the results of their cell."""
    moves = {SCHEDULE_FILE: out_dir / SCHEDULE_FILE}
    moves |= {f"player_log_{side}.jsonl": out_dir / side / PLAYER_LOG for side in SIDES}
    for name, target in moves.items():
        if (folder / name).is_file():
            target.parent.mkdir(parents=True, exist_ok=True)
            shutil.move(folder / name, target)
    source = {**subject.source, "duration_s": subject.duration_s, "steps": len(subject.steps)}
    (out_dir / SOURCE_FILE).write_text(json.dumps(source, indent=2) + "\n", encoding="utf-8")
    (folder / START_FILE).unlink(missing_ok=True)
    folder.rmdir()


def why_not_done(ctx: CellContext, spec: CellSpec, subject: Subject) -> str | None:
    """Why a cell must run, or None when its results are complete."""
    reason = sweep.why_not_done(ctx, spec)
    if reason is not None:
        return reason
    out_dir = ctx.out_root / spec.relpath()
    logs = [out_dir / side / PLAYER_LOG for side in SIDES]
    if not all(path.is_file() for path in [*logs, out_dir / SOURCE_FILE]):
        return "the player's files are missing"
    try:
        same = tuple(read_schedule(out_dir / SCHEDULE_FILE)) == subject.steps
    except (OSError, ValueError):
        return "its schedule is missing or damaged"
    return None if same else "it was measured with another schedule"


def why_not_together(out_dir: Path, t_zero_ns: int) -> str | None:
    """Why a cell's measuring window doesn't belong to its schedule, or None."""
    condition = ConditionJson.model_validate_json((out_dir / "condition.json").read_bytes())
    late_ns = condition.t_warm_ns - t_zero_ns
    if abs(late_ns) <= MAX_START_ERROR_NS:
        return None
    return f"measuring began {late_ns / 1e6:.0f} ms after step 0"


def run_cell(base: CellContext, spec: CellSpec, subject: Subject) -> tuple[bool, str]:
    """Measure a cell; it counts as finished only once its schedule is in it, too."""
    folder = base.compose.repo_root / "schedules" / base.run_id / "--".join(spec.relpath().parts)
    folder.mkdir(parents=True)
    write_schedule(subject.steps, folder / SCHEDULE_FILE)
    base.compose.env[SCHEDULE_ENV] = str(folder)
    players = TracePlayers(
        base.compose,
        base.clock,
        folder=folder,
        steps=len(subject.steps),
        warmup_s=base.warmup_s,
        drive=subject.drive is not None,
    )
    ctx = dataclasses.replace(base, backend=players, backend_factory=None)
    ctx.duration_s = subject.duration_s
    out_dir = ctx.out_root / spec.relpath()
    finished = False
    try:
        ok, reason = sweep.run_cell(ctx, spec)
        # run_cell has taken the stack down, and the results are not mounted anywhere.
        if out_dir.is_dir():
            try:
                keep_schedule(folder, out_dir, subject)
            except OSError as exc:
                return False, reason or f"could not keep the schedule: {exc}"
        if ok:
            reason = why_not_together(out_dir, players.t_zero_ns) or ""
            ok = not reason
        finished = ok
    finally:
        if not finished:
            (out_dir / sweep.DONE_MARKER).unlink(missing_ok=True)
    return ok, reason


def _refuse_readable(out_root: Path, repo_root: Path) -> None:
    out = out_root.resolve()
    for name in ("runs", "configs"):
        shared = (repo_root / name).resolve()
        if out == shared or shared in out.parents:
            raise ValueError(f"--out {out_root} is in {name}/, which the rover and base can read")


def main(
    *,
    action: str,
    matrix: str,
    out: str,
    reps: int | None = 1,
    resume: bool = False,
    compose_files: Sequence[Path | str] = (),
    run: Run = run_command,
    repo_root: Path | str | None = None,
    env: dict[str, str] | None = None,
    clock: RealClock | None = None,
    collector_factory: Callable[[], HostStatsCollector] | None = None,
    git_sha: str | None = None,
    image_id: str | None = None,
    data_dir: Path | str = DATA_DIR,
) -> int:
    if action != "sweep":
        raise ValueError(f"a realism matrix can only be swept, not {action!r}")
    reps = int(reps or 1)
    if reps < 1:
        raise ValueError("reps must be at least 1")
    plan = load_matrix(matrix)
    compose = Compose(
        run=run, repo_root=repo_root, env=env, compose_files=[OVERLAY, *compose_files]
    )
    out_root = Path(out)
    _refuse_readable(out_root, compose.repo_root)
    clock = clock or RealClock()
    run_id = f"{Path(matrix).stem}-{clock.run_id()}"
    seed = int(compose.env.get("RL_SEED", "42"))
    compose.env["RL_RERUN_MODE"] = plan.rerun_mode
    # Compose refuses every command without it, also the one that names the image.
    compose.env[SCHEDULE_ENV] = str(compose.repo_root / "schedules" / run_id)
    todo = [
        (cell_spec(subject, profile, rep), subject)
        for subject in subjects(plan, seed, data_dir)
        # As in expand_cells: the profiles of one repetition run after each other.
        for rep in range(1, reps + 1)
        for profile in plan.profiles
    ]
    write_plan(
        out_root,
        [
            Planned(
                spec.condition_id,
                spec.profile,
                spec.rep,
                subject.source["mobility_mode"],
                *(subject.source.get("schedule", {}).get(key) for key in ("min_kbit", "max_kbit")),
            )
            for spec, subject in todo
        ],
    )
    ctx = CellContext(
        compose=compose,
        backend=NetemBackend(compose.exec_in),
        runs_root=compose.repo_root / "runs",
        out_root=out_root,
        run_id=run_id,
        duration_s=plan.duration_s,
        warmup_s=plan.warmup_s,
        seed=seed,
        git_sha=git_sha if git_sha is not None else sweep.default_git_sha(compose.repo_root),
        image_id=image_id
        if image_id is not None
        else sweep.default_image_id(run, compose.env, compose),
        clock=clock,
        collector_factory=collector_factory
        or (lambda: HostStatsCollector(compose=compose, clock=clock)),
        quiet=QuietWait.from_env(compose.env),
    )

    done = 0
    for spec, subject in todo:
        label = spec.label()
        if resume:
            timed = dataclasses.replace(ctx, duration_s=subject.duration_s)
            why = why_not_done(timed, spec, subject)
            if why is None:
                print(f"SKIP (done): {label}")
                done += 1
                continue
            if (out_root / spec.relpath()).exists():
                print(f"REDO: {label}: {why}")
        if ctx.quiet is not None:
            sweep.wait_for_quiet(compose, clock, ctx.quiet, label)
        try:
            ok, reason = run_cell(ctx, spec, subject)
        except KeyboardInterrupt:
            print("INTERRUPTED: stopping the current stack", file=sys.stderr)
            try:
                compose.run_compose("down", "-v", "--remove-orphans")
            except ComposeError:
                pass
            raise
        if ok:
            done += 1
            print(f"DONE: {label}")
        else:
            print(f"ERROR: cell {label} failed: {reason}", file=sys.stderr)
    print(f"SWEEP COMPLETE: {done}/{len(todo)} cells")
    return 0 if done == len(todo) else 1
