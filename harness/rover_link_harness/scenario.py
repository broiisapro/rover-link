"""Plays a scenario file: out of range, blackout, back by itself, operator resumes.

``rover-link scenario configs/scenarios/autonomy_handoff.yaml --out DIR`` starts the
stack that the file names, starts the drive when Nav2 is ready, waits until the rover
is farther from the base than ``blackout.value``, and loses every packet in both
directions. The rover has ``deadline_s`` from then on to stand within ``tolerance_m``
of its last breadcrumb. Only then is the link restored. Once it has been healthy for
``resume_after_healthy_s`` the operator takes over again. An operator who is refused
tries again, for up to 90 s: after a long blackout TCP waits many seconds before it
sends anything, and the resume travels over TCP. ``resume_tries`` and
``resumed_after_s`` (from the restored link on) show what that cost.

In LINK_DEGRADED and AUTONOMY_HOLD nobody may drive, although the operator's commands
can go on. The rover writes down its own state from before the drive on (``state.csv``
in its run folder), and that record has to show it standing still for as long as either
mode lasts. ``off_m`` is the farthest that it was from the breadcrumb while it held.
Commands of the operator also have to arrive during the hold, once the link is back:
without any, standing still would prove nothing.

The last line says ``SCENARIO PASSED: ...`` (exit code 0) or, with the reason,
``SCENARIO FAILED: ...`` (exit code 1). ``DIR/scenario.json`` has the numbers, the
commit and the images, and ``contended`` when the machine was too busy for a result
worth publishing. The load is sampled all the time, as in a sweep, and
``DIR/host_stats.json`` has the samples. Both files of an earlier run are removed
first. A file that is not a valid scenario is an error, and nothing is started.

What the rover did comes from its own logs, and all times are the containers' time.
The simulated position comes from ``/rl/rover/state``, read inside the rover's
container, because the blackout would hide it from the base.

The check itself, :func:`play`, reaches the stack only through :class:`ScenarioIO`,
so host tests can play every way to fail.
"""

from __future__ import annotations

import json
import math
import os
import sys
import time
from collections.abc import Callable
from dataclasses import asdict, dataclass, field
from pathlib import Path
from typing import Literal, Protocol

import yaml
from pydantic import BaseModel, ConfigDict, Field, ValidationError

from rover_link_harness.bypass import TC_BLACKOUT, TC_CLEAR, timed_tc
from rover_link_harness.compose import Compose, ComposeError, Run, find_repo_root, run_command
from rover_link_harness.impair.base import ImpairError
from rover_link_harness.impair.netem import NetemBackend, build_netem_args
from rover_link_harness.metrics import CONTENDED_LOAD_AVG, is_contended
from rover_link_harness.schemas import ConditionParams
from rover_link_harness.sweep import (
    HostStatsCollector,
    RealClock,
    default_git_sha,
    default_image_id,
    read_load,
)

RESULT_FILE = "scenario.json"
STATS_FILE = "host_stats.json"
PARAMS_FILE = "params_override.yaml"
STATE_FILE = "state.csv"
# RoverState, in the order of its message file.
STATE_FIELDS = ("seq", "t_sent_ns", "x", "y", "yaw", "v", "w", "battery_pct", "estop_state")
BLACKOUT = ConditionParams(loss_pct=100.0, loss_model="bernoulli", delay_ms=0, jitter_ms=0)
ARMED = "0"

NAV_WAIT_S = 90.0
ARMED_WAIT_S = 60.0
DRIVE_OUT_WAIT_S = 240.0
# The rover reports an arrival after the deadline too; its own time stamp decides.
LATE_S = 10.0
RESUME_WAIT_S = 90.0
TELEOP_WAIT_S = 5.0
OPERATOR = "scenario"
POLL_S = 0.2
# Added to resume_after_healthy_s: the rover starts counting a little later.
HEALTHY_MARGIN_S = 2.0
# A breadcrumb this fresh at the blackout may still be taken back by the rover.
SETTLED_NS = 1_000_000_000
# A mode takes a moment to reach the simulator, and one step to act.
MODE_ACTS_NS = 200_000_000
RECORD_WAIT_S = 10.0
# Half a second of commands. The healthy link before the resume carries far more.
MIN_COMMANDS_HELD = 10


class ScenarioError(Exception):
    """The stack did not do what the scenario needs."""


class _Model(BaseModel):
    model_config = ConfigDict(extra="forbid")


class Drive(_Model):
    teleop_profile: str = Field(min_length=1)


class Blackout(_Model):
    when: Literal["distance_from_base_m_gt"]
    value: float = Field(gt=0)


class Scenario(_Model):
    kind: Literal["scenario"]
    name: str = Field(min_length=1)
    profile: Literal["baseline", "tuned", "tuned-dual"]
    compose: list[str] = []
    drive: Drive
    blackout: Blackout
    deadline_s: float = Field(gt=0)
    tolerance_m: float = Field(gt=0)
    resume_after_healthy_s: float = Field(ge=0)


def load_scenario(path: Path | str) -> Scenario:
    try:
        return Scenario.model_validate(yaml.safe_load(Path(path).read_text(encoding="utf-8")))
    except (ValidationError, yaml.YAMLError) as exc:
        raise ValueError(f"{path}: not a scenario: {' '.join(str(exc).split())}") from exc


@dataclass
class Result:
    name: str
    deadline_s: float
    tolerance_m: float
    passed: bool = False
    took_s: float | None = None
    off_m: float | None = None
    way_back_m: float | None = None
    t_blackout_ns: int | None = None
    resume_tries: int = 0
    resumed_after_s: float | None = None
    load_start: float | None = None
    load_end: float | None = None
    load_max: float | None = None
    contended: bool = True
    git_sha: str = "unknown"
    image_ids: dict[str, str] = field(default_factory=dict)
    modes: list[dict] = field(default_factory=list)
    line: str = ""


class ScenarioIO(Protocol):
    """Everything :func:`play` needs from a running stack."""

    def versions(self) -> tuple[str, dict[str, str]]:
        """The commit, and the id of every image by its name."""
        ...

    def start(self) -> None:
        """Start the stack; the rover stands still until :meth:`drive`."""
        ...

    def record(self) -> None:
        """Have the rover write down its state from now on."""
        ...

    def states(self) -> list[dict[str, float]]:
        """Every state that the rover has written down, oldest first."""
        ...

    def commands(self) -> list[dict]:
        """Every command of the operator that has reached the rover, oldest first."""
        ...

    def nav_active(self) -> bool: ...

    def drive(self) -> bool:
        """Start the drive; False when the driver did not answer."""
        ...

    def rover_state(self) -> dict[str, str]:
        """The rover's state by field, empty when it said nothing in time."""
        ...

    def mode_events(self) -> list[dict]: ...

    def breadcrumbs(self) -> list[dict]: ...

    def cut(self) -> int:
        """Lose every packet in both directions; return when that began."""
        ...

    def restore(self) -> None: ...

    def resume(self) -> tuple[int, str]:
        """Let the operator take over; return the exit code and what was said."""
        ...

    def load(self) -> float | None:
        """The machine's 1-minute load average, None when unknown."""
        ...

    def collector(self) -> HostStatsCollector:
        """Samples the load while the scenario is played."""
        ...

    def monotonic(self) -> float: ...

    def sleep(self, seconds: float) -> None: ...

    def stop(self) -> None: ...


def _wait(io: ScenarioIO, condition: Callable[[], object], seconds: float):
    """The first true answer within ``seconds``, or None."""
    deadline = io.monotonic() + seconds
    while True:
        answer = condition()
        if answer:
            return answer
        if io.monotonic() >= deadline:
            return None
        io.sleep(POLL_S)


def _position(io: ScenarioIO) -> tuple[float, float]:
    state = _wait(io, lambda: "x" in (now := io.rover_state()) and "y" in now and now, 10.0)
    if not state:
        raise ScenarioError("the rover does not say where it is")
    return float(state["x"]), float(state["y"])


def _wait_until_armed(io: ScenarioIO, why: str) -> None:
    if not _wait(io, lambda: io.rover_state().get("estop_state") == ARMED, ARMED_WAIT_S):
        raise ScenarioError(why)


def _mode_after(io: ScenarioIO, t_ns: int, *modes: str) -> dict | None:
    """The first change to one of ``modes`` after ``t_ns``."""
    changes = (event for event in io.mode_events() if event["t_ns"] > t_ns)
    return next((event for event in changes if event["mode"] in modes), None)


def _drive_out(io: ScenarioIO, limit_m: float) -> None:
    farthest = 0.0
    deadline = io.monotonic() + DRIVE_OUT_WAIT_S
    while io.monotonic() < deadline:
        farthest = max(farthest, math.hypot(*_position(io)))
        if farthest > limit_m:
            return
    raise ScenarioError(f"the rover only got {farthest:.1f} m out, the blackout is at {limit_m} m")


def _last_breadcrumb(io: ScenarioIO, t_blackout_ns: int, target: tuple[float, float]) -> bool:
    """Whether the rover returned to the last breadcrumb it had, not to an older one."""
    crumbs = io.breadcrumbs()
    settled = [i for i, c in enumerate(crumbs) if c["t_ns"] < t_blackout_ns - SETTLED_NS]
    return target in [(c["x"], c["y"]) for c in crumbs[settled[-1] if settled else 0 :]]


def _newest_ns(io: ScenarioIO) -> int:
    return max((state["t_sent_ns"] for state in io.states()[-1:]), default=0)


def _states_in(io: ScenarioIO, begin: dict, to_ns: int) -> list[dict[str, float]]:
    """What the rover recorded from a change of mode up to ``to_ns``."""
    if not _wait(io, lambda: _newest_ns(io) >= to_ns, RECORD_WAIT_S):
        raise ScenarioError(f"the record of the rover's state ends in {begin['mode']}")
    states = io.states()
    from_ns = begin["t_ns"] + MODE_ACTS_NS
    span = [state for state in states if from_ns <= state["t_sent_ns"] <= to_ns]
    # At least one a second: a gap would hide what this looks for.
    if len(span) < max(1.0, (to_ns - from_ns) / 1e9):
        raise ScenarioError(f"only {len(span)} states recorded in {begin['mode']}")
    return span


def _check_it_stood(span: list[dict[str, float]], mode: str) -> None:
    poses = {(state["x"], state["y"], state["yaw"]) for state in span}
    if len(poses) > 1 or {(state["v"], state["w"]) for state in span} != {(0.0, 0.0)}:
        start = span[0]["x"], span[0]["y"]
        moved_m = max(math.dist(start, pose[:2]) for pose in poses)
        fastest = max(abs(state["v"]) for state in span)
        raise ScenarioError(
            f"the rover did not stand still in {mode}: "
            f"it got {moved_m:.2f} m away, at up to {fastest:.1f} m/s"
        )


def play(io: ScenarioIO, scenario: Scenario, result: Result) -> None:
    """Play the scenario on a started stack, filling ``result``; raise when it fails."""
    if not _wait(io, io.nav_active, NAV_WAIT_S):
        raise ScenarioError(f"Nav2 did not start within {NAV_WAIT_S:.0f} s")
    _wait_until_armed(io, "the rover never got ready to drive")
    io.record()
    if not _wait(io, io.states, RECORD_WAIT_S):
        raise ScenarioError("the rover's state is not recorded")
    # Not earlier: the rover would be too far out for the deadline after a slow start.
    if not _wait(io, io.drive, ARMED_WAIT_S):
        raise ScenarioError("the drive did not start")
    _drive_out(io, scenario.blackout.value)

    result.t_blackout_ns = cut_ns = io.cut()
    limit_s = scenario.deadline_s
    returning = _wait(
        io, lambda: _mode_after(io, cut_ns, "AUTONOMY_RETURN", "AUTONOMY_HOLD"), limit_s
    )
    if not returning:
        raise ScenarioError(f"the rover did not start driving back within {limit_s:g} s")
    if returning["mode"] == "AUTONOMY_HOLD":
        raise ScenarioError(f"the rover stopped instead of driving back: {returning['reason']}")
    target = float(returning["target_x"]), float(returning["target_y"])
    result.way_back_m = round(math.dist(_position(io), target), 2)
    if not _last_breadcrumb(io, cut_ns, target):
        raise ScenarioError(f"the rover drives to {target}, not the last breadcrumb")
    if result.way_back_m <= 2 * scenario.tolerance_m:
        raise ScenarioError(f"hardly any way back ({result.way_back_m} m), this proves nothing")

    held = _wait(io, lambda: _mode_after(io, returning["t_ns"], "AUTONOMY_HOLD"), limit_s + LATE_S)
    if not held:
        raise ScenarioError(f"not back within {limit_s:g} s")
    if held["reason"] != "arrived":
        raise ScenarioError(f"the rover gave up on the way back: {held['reason']}")
    took_s = (held["t_ns"] - cut_ns) / 1e9
    off_m = math.dist(_position(io), target)
    result.took_s, result.off_m = round(took_s, 1), round(off_m, 2)
    if off_m > scenario.tolerance_m:
        raise ScenarioError(f"the rover stopped {off_m:.2f} m from the breadcrumb")
    if took_s > limit_s:
        raise ScenarioError(f"the way back took {took_s:.1f} s, at most {limit_s:g} s are allowed")

    degraded = [event for event in io.mode_events() if event["t_ns"] < returning["t_ns"]][-1]
    _check_it_stood(_states_in(io, degraded, returning["t_ns"]), degraded["mode"])

    def check_it_holds() -> None:
        # In this order: a resume can work after its command gave up on it, and from
        # then on the rover may drive.
        newest_ns = _newest_ns(io)
        given = _mode_after(io, held["t_ns"], "TELEOP")
        span = _states_in(io, held, given["t_ns"] if given else newest_ns)
        result.off_m = round(max(math.dist((s["x"], s["y"]), target) for s in span), 2)
        _check_it_stood(span, held["mode"])

    io.restore()
    restored_s = io.monotonic()
    _wait_until_armed(io, "the link did not come back")
    io.sleep(scenario.resume_after_healthy_s + HEALTHY_MARGIN_S)
    early = _mode_after(io, held["t_ns"], "TELEOP")
    if early:
        raise ScenarioError(f"back in TELEOP without the operator: {early['reason']}")
    give_up_s = io.monotonic() + RESUME_WAIT_S
    while True:
        check_it_holds()
        result.resume_tries += 1
        code, said = io.resume()
        if code == 0:
            break
        if io.monotonic() >= give_up_s:
            raise ScenarioError(
                f"the operator could not take over within {RESUME_WAIT_S:.0f} s: {said}"
            )
    result.resumed_after_s = round(io.monotonic() - restored_s, 1)
    resumed = _wait(io, lambda: _mode_after(io, held["t_ns"], "TELEOP"), TELEOP_WAIT_S)
    if not resumed:
        raise ScenarioError(f"no TELEOP within {TELEOP_WAIT_S:.0f} s of the operator's resume")
    if resumed["reason"] != f"resumed by {OPERATOR}":
        raise ScenarioError(f"TELEOP for another reason: {resumed['reason']}")
    check_it_holds()
    arrived = sum(
        held["t_ns"] < command["t_recv_ns"] < resumed["t_ns"] and not command["stale"]
        for command in io.commands()
    )
    if arrived < MIN_COMMANDS_HELD:
        raise ScenarioError(
            f"only {arrived} commands of the operator arrived in {held['mode']}, "
            "so standing still there proves nothing"
        )


def run_scenario(io: ScenarioIO, scenario: Scenario, folder: Path) -> Result:
    result = Result(scenario.name, scenario.deadline_s, scenario.tolerance_m)
    result.git_sha, result.image_ids = io.versions()
    collector = io.collector()
    result.load_start = io.load()
    began_ns = time.time_ns()
    try:
        try:
            io.start()
            collector.start()
            play(io, scenario, result)
            result.passed = True
        except (ScenarioError, ComposeError, ImpairError) as exc:
            result.line = f"SCENARIO FAILED: {' '.join(str(exc).split())}"
        result.modes = io.mode_events()
        result.load_end = io.load()
        stats = collector.finish(began_ns, time.time_ns())
        (folder / STATS_FILE).write_text(json.dumps(stats, indent=2) + "\n", encoding="utf-8")
        ends = (result.load_start, result.load_end)
        known = [load for load in (*ends, *collector.load_samples) if load is not None]
        result.load_max = max(known, default=None)
        result.contended = (
            any(load is None or load > CONTENDED_LOAD_AVG for load in ends)
            or not collector.load_samples
            or is_contended(folder)
        )
    finally:
        collector.stop()
        io.stop()
    if result.passed:
        result.line = (
            f"SCENARIO PASSED: reached breadcrumb within {scenario.tolerance_m} m "
            f"in {result.took_s:.1f} s (T <= {scenario.deadline_s:g}); link restored"
        )
    return result


class ComposeScenarioIO:
    """The real stack."""

    def __init__(
        self,
        scenario: Scenario,
        *,
        repo_root: Path | str,
        env: dict[str, str] | None = None,
        run: Run = run_command,
        run_id: str | None = None,
    ) -> None:
        self.scenario = scenario
        self.run_id = run_id or f"scenario-{time.strftime('%Y%m%d-%H%M%S')}"
        env = dict(os.environ if env is None else env)
        # Left over in a shell, it would replace the nodes that the overlay starts.
        env.pop("RL_EXTRA_LAUNCH", None)
        env["RL_PARAMS_OVERRIDE"] = f"/runs/{self.run_id}/{PARAMS_FILE}"
        env.setdefault("RL_RERUN_MODE", "off")
        self.compose = Compose(
            repo_root=repo_root, env=env, run=run, compose_files=scenario.compose
        )
        self.run_dir = self.compose.repo_root / "runs" / self.run_id
        self.backend = NetemBackend(self.compose.exec_in)

    def versions(self) -> tuple[str, dict[str, str]]:
        env, run = self.compose.env, self.compose.run
        names = self.compose.compose_output("config", "--images").stdout.split()
        ids = {name: default_image_id(run, env | {"RL_IMAGE": name}) for name in sorted(set(names))}
        return default_git_sha(self.compose.repo_root), ids

    def start(self) -> None:
        self.run_dir.mkdir(parents=True, exist_ok=True)
        drive = self.scenario.drive.model_dump() | {"hold_drive": True}
        params = {"driver_node": {"ros__parameters": drive}}
        (self.run_dir / PARAMS_FILE).write_text(yaml.safe_dump(params), encoding="utf-8")
        # up() exports the profile and the run folder to compose for that call only.
        self.compose.up(profile=self.scenario.profile, run_dir=f"/runs/{self.run_id}")
        for side in ("base", "rover"):
            self.backend.interface(side)

    def nav_active(self) -> bool:
        state = self.compose.exec_in("rover", ["ros2", "lifecycle", "get", "/bt_navigator"])
        return "active [3]" in state.stdout.splitlines()  # after warnings from Zenoh

    def drive(self) -> bool:
        # Asking again does no harm: a drive that is not held just goes on.
        command = ["ros2", "param", "set", "/driver_node", "hold_drive", "false"]
        return "successful" in self.compose.exec_in("base", command).stdout

    def rover_state(self) -> dict[str, str]:
        command = ["timeout", "10", "ros2", "topic", "echo", "--once", "/rl/rover/state"]
        lines = self.compose.exec_in("rover", command).stdout.splitlines()
        pairs = (line.partition(":") for line in lines if ":" in line)
        return {key.strip(): value.strip() for key, _, value in pairs}

    def record(self) -> None:
        # Asking for the state takes a second or more each time, too coarse for this.
        echo = "PYTHONUNBUFFERED=1 ros2 topic echo --csv /rl/rover/state"
        command = f'{echo} > "$RL_RUN_DIR/rover/{STATE_FILE}"'
        started = self.compose.compose_output("exec", "-d", "rover", "sh", "-c", command)
        if started.returncode != 0:
            raise ScenarioError(f"the rover's state is not recorded: {started.stderr}")

    def states(self) -> list[dict[str, float]]:
        rows = [line.split(",") for line in self._lines(STATE_FILE)]
        return [
            dict(zip(STATE_FIELDS, map(float, row), strict=True))
            for row in rows
            if len(row) == len(STATE_FIELDS)
        ]

    def _lines(self, name: str) -> list[str]:
        path = self.run_dir / "rover" / name
        text = path.read_text(encoding="utf-8") if path.is_file() else ""
        # The last line may still be on its way to the file.
        return [line for line in text.splitlines(keepends=True) if line.endswith("\n")]

    def _log(self, name: str) -> list[dict]:
        return [json.loads(line) for line in self._lines(name)]

    def commands(self) -> list[dict]:
        return self._log("teleop_rx.jsonl")

    def mode_events(self) -> list[dict]:
        return self._log("mode_events.jsonl")

    def breadcrumbs(self) -> list[dict]:
        return self._log("breadcrumbs.jsonl")

    def cut(self) -> int:
        # The base first: its silence is what the rover notices.
        args = build_netem_args(BLACKOUT)
        try:
            began_ns = timed_tc(self.compose, self.backend, "base", TC_BLACKOUT, *args)
            timed_tc(self.compose, self.backend, "rover", TC_BLACKOUT, *args)
            self.backend.verify(BLACKOUT)
        except ImpairError as exc:
            raise ScenarioError(f"the link could not be cut: {exc}") from exc
        return began_ns

    def restore(self) -> None:
        for side in ("base", "rover"):
            timed_tc(self.compose, self.backend, side, TC_CLEAR)

    def resume(self) -> tuple[int, str]:
        command = ["ros2", "run", "rover_teleop", "resume_node", "--ros-args"]
        result = self.compose.exec_in("base", [*command, "-p", f"operator_name:={OPERATOR}"])
        # `ros2 run` adds a line of its own when the node ends with an error.
        lines = f"{result.stdout}\n{result.stderr}".splitlines()
        said = [line.strip() for line in lines if line.strip() and "[ros2run]" not in line]
        return result.returncode, said[-1] if said else "it said nothing"

    def load(self) -> float | None:
        return read_load(self.compose)

    def collector(self) -> HostStatsCollector:
        return HostStatsCollector(compose=self.compose, clock=RealClock())

    def monotonic(self) -> float:
        return time.monotonic()

    def sleep(self, seconds: float) -> None:
        time.sleep(seconds)

    def stop(self) -> None:
        try:
            self.compose.down()
        except ComposeError as exc:
            print(f"WARNING: stack teardown failed: {exc}", file=sys.stderr)


def main(
    *,
    file: str,
    out: str,
    io: ScenarioIO | None = None,
    repo_root: Path | str | None = None,
    env: dict[str, str] | None = None,
) -> int:
    scenario = load_scenario(file)
    folder = Path(out)
    folder.mkdir(parents=True, exist_ok=True)
    # Before the run: one that dies writes nothing, and the old result would stay.
    for name in (RESULT_FILE, STATS_FILE):
        (folder / name).unlink(missing_ok=True)
    if io is None:
        root = repo_root or find_repo_root()
        if root is None:
            raise ComposeError("no docker/compose.yaml found in this directory or its parents")
        io = ComposeScenarioIO(scenario, repo_root=root, env=env)
    result = run_scenario(io, scenario, folder)
    text = json.dumps(asdict(result), indent=2)
    (folder / RESULT_FILE).write_text(text + "\n", encoding="utf-8")
    print(result.line, file=sys.stdout if result.passed else sys.stderr)
    return 0 if result.passed else 1
