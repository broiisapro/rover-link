"""Scripted demo storyline (FR-1.21).

``rover-link demo --duration 60 --rrd results/demo.rrd`` plays the four phases
of ``configs/sweeps/demo.yaml`` on the tuned stack -- clean link, 20 % loss at
100 ms, a 500 kbit/s cap with 5 % loss, recovery -- and saves the dashboard
recording to ``--rrd``. Phase durations are scaled to ``--duration`` so a
short run tells the same story.

The storyline is a thin script over the modules that own the real behaviour:
the stack comes from :class:`~rover_link_harness.compose.Compose`, impairments
from :class:`~rover_link_harness.impair.netem.NetemBackend`, and the recording
from the dashboard node's ``RL_RERUN_FILE`` sink (the same path a sweep cell
writes). Every step goes through :class:`DemoIO`, so the phase timing and the
apply/clear order are unit-tested with a fake runner and no Docker.

``RL_RERUN_MODE`` in the environment wins over the file's ``rerun_mode`` when
it is ``save`` or ``both``; that is how ``make demo-live`` streams the same
storyline to the host viewer. The demo never runs without a recording, because
the recording is its deliverable.
"""

from __future__ import annotations

import os
import shutil
import sys
import time
from collections.abc import Mapping
from dataclasses import dataclass
from pathlib import Path
from typing import Literal, Protocol

import yaml
from pydantic import BaseModel, ConfigDict, field_validator

from rover_link_harness.compose import SIDES, Compose, ComposeError
from rover_link_harness.conditions import describe
from rover_link_harness.impair.netem import NetemBackend
from rover_link_harness.schemas import ConditionParams
from rover_link_harness.sweep import MatrixCondition, RealClock

DEMO_MATRIX = Path("configs") / "sweeps" / "demo.yaml"
RECORDING_MODES: tuple[str, ...] = ("save", "both")
RRD_BUDGET_BYTES = 25 * 1024 * 1024


class DemoError(Exception):
    """Raised when the storyline cannot be run as configured."""


class DemoPhase(MatrixCondition):
    """One scripted phase: a condition plus how long it lasts."""

    seconds: float

    @field_validator("seconds")
    @classmethod
    def _positive_seconds(cls, value: float) -> float:
        if value <= 0:
            raise ValueError("a phase must last a positive number of seconds")
        return value

    def params(self) -> ConditionParams:
        return self.to_params()


class DemoScenario(BaseModel):
    model_config = ConfigDict(extra="forbid")

    duration_s: int
    rerun_mode: Literal["save", "both"] = "save"
    profiles: list[Literal["tuned"]] = ["tuned"]
    phases: list[DemoPhase]

    def check(self) -> None:
        if not self.phases:
            raise ValueError("the demo needs at least one phase")
        ids = [phase.id for phase in self.phases]
        if len(set(ids)) != len(ids):
            raise ValueError(f"duplicate phase id: {ids}")
        total = sum(phase.seconds for phase in self.phases)
        if abs(total - self.duration_s) > 0.01:
            raise ValueError(
                f"phase durations add up to {total:g} s, but duration_s is {self.duration_s} s"
            )
        if self.duration_s <= len(self.phases):
            raise ValueError("duration_s must leave at least one second per phase")


def load_scenario(path: Path | str) -> DemoScenario:
    source = Path(path)
    with open(source, encoding="utf-8") as handle:
        data = yaml.safe_load(handle)
    if not isinstance(data, dict):
        raise ValueError(f"{source}: the demo matrix must be a mapping")
    scenario = DemoScenario.model_validate(data)
    scenario.check()
    return scenario


@dataclass(frozen=True)
class PhaseStep:
    """A phase and the seconds it lasts in this particular run."""

    phase: DemoPhase
    seconds: float

    def label(self) -> str:
        return f"{self.phase.id}: {self.seconds:g} s, {describe(self.phase.params())}"


def scale_durations(phases: list[DemoPhase], duration_s: int) -> list[PhaseStep]:
    """Split ``duration_s`` over the phases in proportion to their durations.

    The returned durations add up to exactly ``duration_s`` (the last phase
    takes the rounding remainder), so the printed timeline and the wall clock
    agree.
    """
    if duration_s <= 0:
        raise DemoError("--duration must be positive")
    if duration_s <= len(phases):
        raise DemoError(
            f"--duration {duration_s} s is too short for {len(phases)} phases; "
            "at least one second per phase is needed"
        )
    total = sum(phase.seconds for phase in phases)
    scaled = [duration_s * phase.seconds / total for phase in phases]
    rounded = [round(value, 1) for value in scaled[:-1]]
    rounded.append(round(duration_s - sum(rounded), 1))
    if any(value <= 0 for value in rounded):
        raise DemoError(f"--duration {duration_s} s leaves a phase with no time in it")
    return [
        PhaseStep(phase=phase, seconds=seconds)
        for phase, seconds in zip(phases, rounded, strict=True)
    ]


def resolve_mode(scenario_mode: str, env: Mapping[str, str]) -> str:
    """Recording mode for this run: the environment wins, but it must record."""
    mode = (env.get("RL_RERUN_MODE") or scenario_mode).strip().lower()
    if mode not in RECORDING_MODES:
        raise DemoError(
            "the demo always saves a .rrd recording, so RL_RERUN_MODE must be "
            f"save or both, not {mode!r}"
        )
    return mode


class DemoIO(Protocol):
    """Side effects of the storyline; faked in the host tests."""

    def start(self, rerun_mode: str) -> None: ...

    def apply(self, params: ConditionParams) -> None: ...

    def clear(self) -> None: ...

    def sleep(self, seconds: float) -> None: ...

    def stop(self) -> None: ...

    def collect(self, destination: Path) -> Path: ...


class ComposeDemoIO:
    """Real storyline I/O: one tuned compose stack with a saved recording."""

    def __init__(
        self,
        *,
        compose: Compose | None = None,
        repo_root: Path | str | None = None,
        env: dict[str, str] | None = None,
        backend: NetemBackend | None = None,
        run_id: str | None = None,
        clock: object | None = None,
    ) -> None:
        self.compose = compose or Compose(repo_root=repo_root, env=env)
        self.backend = backend or NetemBackend(self.compose.exec_in)
        self.run_id = run_id or f"demo-{time.strftime('%Y%m%d-%H%M%S')}"
        self.host_run_dir = self.compose.repo_root / "runs" / self.run_id
        self.container_run_dir = f"/runs/{self.run_id}"
        self.recording = self.host_run_dir / "base" / "dashboard.rrd"
        self._clock = clock

    def _sleep(self, seconds: float) -> None:
        if self._clock is not None:
            self._clock.sleep(seconds)
        else:
            time.sleep(seconds)

    def start(self, rerun_mode: str) -> None:
        self.compose.env["RL_RERUN_MODE"] = rerun_mode
        self.compose.env["RL_RERUN_FILE"] = f"{self.container_run_dir}/base/dashboard.rrd"
        self.host_run_dir.mkdir(parents=True, exist_ok=True)
        try:
            self.compose.up(profile="tuned", run_dir=self.container_run_dir)
            # Resolve each side's radio interface before the story starts, so a
            # phase change after the first one is only tc calls.
            for side in SIDES:
                self.backend.interface(side)
        except ComposeError as exc:
            raise DemoError(str(exc)) from exc

    def apply(self, params: ConditionParams) -> None:
        # `tc qdisc replace` keeps clauses the new command omits, so a rate cap
        # survives a later uncapped phase. Remove the qdisc first, then apply.
        self.backend.clear()
        self.backend.apply(params)

    def clear(self) -> None:
        self.backend.clear()

    def sleep(self, seconds: float) -> None:
        self._sleep(seconds)

    def stop(self) -> None:
        try:
            self.compose.down()
        except ComposeError as exc:
            print(f"WARNING: stack teardown failed: {exc}", file=sys.stderr)

    def collect(self, destination: Path) -> Path:
        if not self.recording.is_file():
            raise DemoError(
                f"no recording at {self.recording}; the dashboard did not write one "
                "(check RL_RERUN_MODE and the container logs)"
            )
        destination.parent.mkdir(parents=True, exist_ok=True)
        shutil.copyfile(self.recording, destination)
        return destination


@dataclass(frozen=True)
class DemoResult:
    path: Path
    size_bytes: int
    phases: tuple[PhaseStep, ...]
    wall_s: float


def run_storyline(
    io: DemoIO,
    steps: list[PhaseStep],
    destination: Path,
    *,
    rerun_mode: str,
) -> DemoResult:
    """Play the phases on a running stack, then save the recording."""
    started = time.monotonic()
    io.start(rerun_mode)
    try:
        for index, step in enumerate(steps, start=1):
            print(
                f"DEMO PHASE {index}/{len(steps)} at +{elapsed(started):.1f} s {step.label()}",
                flush=True,
            )
            io.apply(step.phase.params())
            io.sleep(step.seconds)
        io.clear()
    finally:
        io.stop()
    path = io.collect(destination)
    size = path.stat().st_size
    if size > RRD_BUDGET_BYTES:
        print(
            f"DEMO WARNING: recording is {mib(size)} MiB, above the "
            f"{mib(RRD_BUDGET_BYTES)} MiB budget",
            file=sys.stderr,
        )
    return DemoResult(
        path=path,
        size_bytes=size,
        phases=tuple(steps),
        wall_s=time.monotonic() - started,
    )


def elapsed(started: float) -> float:
    return time.monotonic() - started


def mib(size: int) -> str:
    return f"{size / (1024 * 1024):.2f}"


def main(
    *,
    duration: int = 60,
    rrd: str,
    scenario: Path | str | None = None,
    io: DemoIO | None = None,
    repo_root: Path | str | None = None,
    env: dict[str, str] | None = None,
    clock: object | None = None,
    **options: object,
) -> int:
    environment = dict(os.environ if env is None else env)
    if io is None:
        compose = Compose(repo_root=repo_root, env=environment)
        source = Path(scenario) if scenario is not None else compose.repo_root / DEMO_MATRIX
        io = ComposeDemoIO(compose=compose, clock=clock or RealClock())
    else:
        source = Path(scenario) if scenario is not None else DEMO_MATRIX

    demo = load_scenario(source)
    mode = resolve_mode(demo.rerun_mode, environment)
    steps = scale_durations(demo.phases, int(duration))
    destination = Path(rrd)
    print(
        f"DEMO: {source.name} -> {destination} ({duration} s, "
        f"{len(steps)} phases, rerun_mode={mode})",
        flush=True,
    )

    try:
        result = run_storyline(io, steps, destination, rerun_mode=mode)
    except KeyboardInterrupt:
        print("DEMO INTERRUPTED: the stack was stopped", file=sys.stderr)
        return 130

    print(f"DEMO COMPLETE: {result.path} ({mib(result.size_bytes)} MiB) in {result.wall_s:.1f} s")
    return 0
