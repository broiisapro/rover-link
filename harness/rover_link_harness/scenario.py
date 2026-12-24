"""Plays a scenario file: out of range, blackout, back by itself, operator resumes.

``rover-link scenario configs/scenarios/autonomy_handoff.yaml --out DIR`` starts the
stack that the file names, waits until the rover is farther from the base than
``blackout.value``, and loses every packet in both directions. The rover has
``deadline_s`` from then on to stand within ``tolerance_m`` of its last breadcrumb.
Only then is the link restored. Once it has been healthy for
``resume_after_healthy_s`` the operator takes over again. An operator who is refused
tries again, for up to 90 s: after a long blackout TCP waits many seconds before it
sends anything, and the resume travels over TCP. ``resume_tries`` and
``resumed_after_s`` (from the restored link on) show what that cost.

The last line says ``SCENARIO PASSED: ...`` (exit code 0) or, with the reason,
``SCENARIO FAILED: ...`` (exit code 1). ``DIR/scenario.json`` has the numbers, and
``contended`` when the machine was too busy for a result worth publishing. A file
that is not a valid scenario is an error, and nothing is started.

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
from rover_link_harness.metrics import CONTENDED_LOAD_AVG
from rover_link_harness.schemas import ConditionParams
from rover_link_harness.sweep import read_load

RESULT_FILE = "scenario.json"
PARAMS_FILE = "params_override.yaml"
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
    contended: bool = True
    modes: list[dict] = field(default_factory=list)
    line: str = ""


class ScenarioIO(Protocol):
    """Everything :func:`play` needs from a running stack."""

    def start(self) -> None: ...

    def nav_active(self) -> bool: ...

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


def play(io: ScenarioIO, scenario: Scenario, result: Result) -> None:
    """Play the scenario on a started stack, filling ``result``; raise when it fails."""
    if not _wait(io, io.nav_active, NAV_WAIT_S):
        raise ScenarioError(f"Nav2 did not start within {NAV_WAIT_S:.0f} s")
    _wait_until_armed(io, "the rover never got ready to drive")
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

    io.restore()
    restored_s = io.monotonic()
    _wait_until_armed(io, "the link did not come back")
    io.sleep(scenario.resume_after_healthy_s + HEALTHY_MARGIN_S)
    early = _mode_after(io, held["t_ns"], "TELEOP")
    if early:
        raise ScenarioError(f"back in TELEOP without the operator: {early['reason']}")
    give_up_s = io.monotonic() + RESUME_WAIT_S
    while True:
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


def run_scenario(io: ScenarioIO, scenario: Scenario) -> Result:
    result = Result(scenario.name, scenario.deadline_s, scenario.tolerance_m)
    result.load_start = io.load()
    try:
        try:
            io.start()
            play(io, scenario, result)
            result.passed = True
        except (ScenarioError, ComposeError, ImpairError) as exc:
            result.line = f"SCENARIO FAILED: {' '.join(str(exc).split())}"
        result.modes = io.mode_events()
        result.load_end = io.load()
        loads = (result.load_start, result.load_end)
        result.contended = any(load is None or load > CONTENDED_LOAD_AVG for load in loads)
    finally:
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

    def start(self) -> None:
        self.run_dir.mkdir(parents=True, exist_ok=True)
        params = {"driver_node": {"ros__parameters": self.scenario.drive.model_dump()}}
        (self.run_dir / PARAMS_FILE).write_text(yaml.safe_dump(params), encoding="utf-8")
        # up() exports the profile and the run folder to compose for that call only.
        self.compose.up(profile=self.scenario.profile, run_dir=f"/runs/{self.run_id}")
        for side in ("base", "rover"):
            self.backend.interface(side)

    def nav_active(self) -> bool:
        state = self.compose.exec_in("rover", ["ros2", "lifecycle", "get", "/bt_navigator"])
        return "active [3]" in state.stdout.splitlines()  # after warnings from Zenoh

    def rover_state(self) -> dict[str, str]:
        command = ["timeout", "10", "ros2", "topic", "echo", "--once", "/rl/rover/state"]
        lines = self.compose.exec_in("rover", command).stdout.splitlines()
        pairs = (line.partition(":") for line in lines if ":" in line)
        return {key.strip(): value.strip() for key, _, value in pairs}

    def _log(self, name: str) -> list[dict]:
        path = self.run_dir / "rover" / name
        text = path.read_text(encoding="utf-8") if path.is_file() else ""
        # The last line may still be on its way to the file.
        return [json.loads(line) for line in text.splitlines(keepends=True) if line.endswith("\n")]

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
    if io is None:
        root = repo_root or find_repo_root()
        if root is None:
            raise ComposeError("no docker/compose.yaml found in this directory or its parents")
        io = ComposeScenarioIO(scenario, repo_root=root, env=env)
    result = run_scenario(io, scenario)
    folder = Path(out)
    folder.mkdir(parents=True, exist_ok=True)
    text = json.dumps(asdict(result), indent=2)
    (folder / RESULT_FILE).write_text(text + "\n", encoding="utf-8")
    print(result.line, file=sys.stdout if result.passed else sys.stderr)
    return 0 if result.passed else 1
