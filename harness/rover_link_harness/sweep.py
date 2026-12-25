"""Sweep runner: resumable measurement cells with MCAP bags.

One cell is one (condition, profile, repetition). For each cell the runner
starts a fresh stack with ``RL_PROFILE`` and a per-cell ``RL_RUN_DIR``, waits
for readiness, starts ``ros2 bag record -s mcap`` detached in both containers
(each side records the topics it sends or uses, see ``bag_regex``), applies the
condition, measures, waits the grace period, stops the bags with SIGINT, clears
the impairment, writes ``condition.json`` and ``host_stats.json``, copies the
cell to the output layout and writes
``done.marker``. The analysis depends on this layout and timing.

Matrix YAML schema, documented at the top of every file in
``configs/sweeps/``::

    duration_s: int            # measurement window
    warmup_s: float = 5        # excluded window after apply
    rerun_mode: str = "off"    # connect | save | both | off
    conditions:
      - id: str
        loss_pct: float
        loss_model: bernoulli | gemodel
        ge: {p: float, r: float, h: float, k: float}
        delay_ms: int
        jitter_ms: int = 0
        rate_kbit: int | null  # null = no cap
        limit_pkts: int | null # null = 100 ms of bytes, see impair/netem.py
        networks:              # two radios: replaces the fields from loss_pct on
          radio900: {loss_pct: 1, delay_ms: 30, rate_kbit: 250}
          radio24: {loss_pct: 5, delay_ms: 5, rate_kbit: 10000}
        events:                # changes on the way, in order; t_s from t_warm on
          - {t_s: 20, network: radio24, action: blackout}
          - {t_s: 40, network: radio24, action: restore}  # back to networks
          - {t_s: 50, network: radio24, action: apply, params: {loss_pct: 20}}
    profiles: [baseline, tuned]
    variants:                  # optional: a profile with some settings changed
      - {name: key3, profile: tuned, params: {encoder_node: {key_int_max: 3}}}

A variant runs beside the profiles in every condition and is called
``<profile>:<name>`` in ``summary.csv``; its folder is ``<profile>--<name>``.
Its settings are written to ``params_override.yaml`` in the run folder, which
the nodes load after their own files. Before anything is measured they are read
back from the running nodes (``params_readback.json``): a misspelt setting would
otherwise measure the defaults and look like "no effect".

A condition with ``networks`` needs the profile ``tuned-dual`` and the other way
round; one file is either about one link or about two radios. ``params`` and the
summary columns then describe ``radio900``, which carries teleop. When each event
really happened is in ``network_events.jsonl``; one that comes more than a second
late fails the cell. So does a router that ends without being asked to
(``router_exited`` in ``zenoh_events.jsonl``).

Runs write under ``runs/<run_id>/cell<NNN>/``. The containers see all of ``runs/``,
so nothing there says what the link does: ``condition.json`` and
``network_events.jsonl`` are kept outside until the cell is stored. The copy lands
under ``<out>/<condition>/<profile>/rep<NN>/`` with a ``done.marker``.
A cell's folder is copied under a temporary name and renamed when it is whole,
so it never holds files from two runs. ``--resume`` skips a cell only when its
marker is intact and its ``condition.json`` names the same settings, image, commit
and seed; anything else starts again from nothing. A failing cell is recorded
without a marker, the sweep continues, and the final line is ``SWEEP COMPLETE:
<done>/<total> cells`` with a non-zero exit code if any cell failed.

``RL_WAIT_QUIET=<load>`` holds each cell back until the 1-minute load average is
below that value, checking every 30 s. After ``RL_WAIT_QUIET_MAX_S`` seconds
(1800) the cell runs anyway, and counts as contended by the usual rule. With this
set, ``--resume`` measures contended cells again.
"""

from __future__ import annotations

import json
import math
import re
import shutil
import subprocess
import sys
import tempfile
import threading
import time
from collections.abc import Callable, Mapping, Sequence
from dataclasses import dataclass
from itertools import takewhile
from pathlib import Path
from typing import Annotated, Literal

import yaml
from pydantic import BaseModel, ConfigDict, Field, field_validator, model_validator

from rover_link_harness.compose import SIDES, Compose, ComposeError, Run, run_command
from rover_link_harness.failover import EVENTS_FILE, INTERFACE_BYTES, sampler_command
from rover_link_harness.impair.base import ImpairBackend, ImpairError
from rover_link_harness.impair.dual import RADIOS, DualNetemBackend
from rover_link_harness.impair.netem import NetemBackend
from rover_link_harness.metrics import is_contended, profile_label, router_exit
from rover_link_harness.render_zenoh import TOPICS_PATH
from rover_link_harness.schemas import (
    ConditionJson,
    ConditionParams,
    GEParams,
    NetworkEvent,
    Radio,
)

BAG_COMMAND: tuple[str, ...] = (
    "ros2",
    "bag",
    "record",
    "-s",
    "mcap",
)
BAG_STOP_TIMEOUT_S = 10.0
DONE_MARKER = "done.marker"
DONE_TEXT = "done\n"
PARAMS_ENV = "RL_PARAMS_OVERRIDE"
PARAMS_FILE = "params_override.yaml"
PARAMS_READBACK_FILE = "params_readback.json"
PARAMS_ATTEMPTS = 5
QUIET_ENV = "RL_WAIT_QUIET"
QUIET_MAX_ENV = "RL_WAIT_QUIET_MAX_S"
QUIET_POLL_S = 30.0
QUIET_MAX_S = 1800.0
LOAD_RE = re.compile(r"load averages?:\s*([\d.]+)")


Profile = Literal["baseline", "tuned", "tuned-dual"]
DUAL_PROFILE = "tuned-dual"
CONTROL_RADIO: Radio = "radio900"
MAX_EVENT_DELAY_S = 1.0
BLACKOUT = ConditionParams(loss_pct=100, loss_model="bernoulli", delay_ms=0, jitter_ms=0)


class Impairment(BaseModel):
    """What one link does to the traffic, in each direction."""

    model_config = ConfigDict(extra="forbid")

    loss_pct: float = 0.0
    loss_model: Literal["bernoulli", "gemodel"] = "bernoulli"
    ge: GEParams | None = None
    delay_ms: int = 0
    jitter_ms: int = 0
    rate_kbit: int | None = None
    limit_pkts: int | None = None

    def to_params(self) -> ConditionParams:
        if self.loss_model == "gemodel" and self.ge is None:
            raise ValueError("gemodel needs ge parameters")
        return ConditionParams(
            loss_pct=self.loss_pct,
            loss_model=self.loss_model,
            ge=self.ge,
            delay_ms=self.delay_ms,
            jitter_ms=self.jitter_ms,
            rate_kbit=self.rate_kbit,
            limit_pkts=self.limit_pkts,
        )


class MatrixEvent(BaseModel):
    """A change to one radio, ``t_s`` seconds after measuring began."""

    model_config = ConfigDict(extra="forbid")

    t_s: float
    network: Radio
    action: Literal["blackout", "restore", "apply"]
    params: Impairment | None = None

    @model_validator(mode="after")
    def _makes_sense(self) -> MatrixEvent:
        self.to_event()
        return self

    def to_event(self) -> NetworkEvent:
        params = self.params.to_params() if self.params is not None else None
        return NetworkEvent(t_s=self.t_s, network=self.network, action=self.action, params=params)


class MatrixCondition(Impairment):
    """One link, or two radios (``networks``) that can change on the way (``events``)."""

    id: str
    networks: dict[Radio, Impairment] | None = None
    events: list[MatrixEvent] = []

    @model_validator(mode="after")
    def _one_way_to_say_it(self) -> MatrixCondition:
        if self.networks is None:
            if self.events:
                raise ValueError(f"condition {self.id!r}: events need networks")
            return self
        if set(self.networks) != set(RADIOS):
            raise ValueError(f"condition {self.id!r}: networks must list both radios")
        both = sorted(self.model_fields_set & set(Impairment.model_fields))
        if both:
            raise ValueError(f"condition {self.id!r}: {', '.join(both)} belongs inside networks")
        times = [event.t_s for event in self.events]
        if times != sorted(times):
            raise ValueError(f"condition {self.id!r}: events must be in the order of their time")
        return self

    def network_params(self) -> dict[Radio, ConditionParams] | None:
        if self.networks is None:
            return None
        return {radio: self.networks[radio].to_params() for radio in RADIOS}

    def main_params(self) -> ConditionParams:
        """What ``params`` and the summary columns say: with two radios, the
        impairment of the one that carries teleop."""
        networks = self.network_params()
        return self.to_params() if networks is None else networks[CONTROL_RADIO]


Setting = bool | int | float | str | list[bool] | list[int] | list[float] | list[str]
NodeSettings = Annotated[dict[str, Setting], Field(min_length=1)]


class Variant(BaseModel):
    """A profile with some node settings changed, measured under its own label."""

    model_config = ConfigDict(extra="forbid", strict=True)

    name: str = Field(pattern=r"^[a-z0-9][a-z0-9_]*$")
    profile: Profile
    params: dict[str, NodeSettings] = Field(min_length=1)


class Matrix(BaseModel):
    model_config = ConfigDict(extra="forbid")

    duration_s: int
    warmup_s: float = 5.0
    rerun_mode: Literal["connect", "save", "both", "off"] = "off"
    conditions: list[MatrixCondition]
    profiles: list[Profile] = []
    variants: list[Variant] = []

    @field_validator("rerun_mode", mode="before")
    @classmethod
    def _unquoted_off(cls, value: object) -> object:
        # YAML 1.1 reads an unquoted ``off`` as False.
        return "off" if value is False else value

    @model_validator(mode="after")
    def _something_to_run(self) -> Matrix:
        if not self.profiles and not self.variants:
            raise ValueError("the matrix needs profiles, variants or both")
        names = [(variant.profile, variant.name) for variant in self.variants]
        for profile, name in names:
            if names.count((profile, name)) > 1:
                raise ValueError(f"variant {profile}:{name} is listed twice")
        return self

    @model_validator(mode="after")
    def _radios_fit_the_profiles(self) -> Matrix:
        dual = {name == DUAL_PROFILE for name in self.profiles}
        dual |= {variant.profile == DUAL_PROFILE for variant in self.variants}
        for condition in self.conditions:
            if dual != {condition.networks is not None}:
                raise ValueError(
                    f"condition {condition.id!r}: networks and the profile {DUAL_PROFILE} "
                    "go together, and not with anything else in one file"
                )
            for event in condition.events:
                if event.t_s > self.duration_s:
                    raise ValueError(
                        f"condition {condition.id!r}: an event at {event.t_s:g} s is after "
                        f"the {self.duration_s} s that are measured"
                    )
        return self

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
    variant: str | None = None
    params_override: dict[str, dict[str, Setting]] | None = None
    networks: dict[Radio, ConditionParams] | None = None
    events: list[NetworkEvent] | None = None

    def longest_delay_ms(self) -> int:
        links = [self.params, *(self.networks or {}).values()]
        links += [event.params for event in self.events or [] if event.params is not None]
        return max(params.delay_ms for params in links)

    def profile_label(self) -> str:
        return profile_label(self.profile, self.variant)

    def relpath(self) -> Path:
        # No colon here: archives with one in a path cannot be unpacked everywhere.
        folder = self.profile if self.variant is None else f"{self.profile}--{self.variant}"
        return Path(self.condition_id) / folder / f"rep{self.rep:02d}"

    def label(self) -> str:
        return f"{self.condition_id} {self.profile_label()} rep{self.rep:02d}"


def load_matrix(path: Path) -> Matrix:
    with open(path, encoding="utf-8") as handle:
        data = yaml.safe_load(handle)
    if not isinstance(data, dict):
        raise ValueError(f"{path}: matrix must be a mapping")
    matrix = Matrix.model_validate(data)
    matrix.check_ids()
    return matrix


def expand_cells(matrix: Matrix, reps: int = 1) -> list[CellSpec]:
    """Every condition, then every repeat, then every profile and variant, in this order.

    The settings of one repeat run right after each other. If all repeats of one
    setting came first, a machine that slowly gets warmer or busier would look
    like a difference between settings.
    """
    subjects: list[tuple[Profile, str | None, dict | None]] = [
        (profile, None, None) for profile in matrix.profiles
    ]
    subjects += [(variant.profile, variant.name, variant.params) for variant in matrix.variants]
    specs: list[CellSpec] = []
    for condition in matrix.conditions:
        params = condition.main_params()
        networks = condition.network_params()
        events = [event.to_event() for event in condition.events] if networks else None
        for rep in range(1, reps + 1):
            for profile, variant, override in subjects:
                specs.append(
                    CellSpec(
                        condition_id=condition.id,
                        profile=profile,
                        rep=rep,
                        params=params,
                        variant=variant,
                        params_override=override,
                        networks=networks,
                        events=events,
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


def read_load(compose: Compose) -> float | None:
    """The host's 1-minute load average, or None when it cannot be read."""
    result = compose.run(["uptime"], compose.env)
    if result.returncode != 0:
        return None
    match = LOAD_RE.search(result.stdout)
    return float(match.group(1)) if match else None


@dataclass(frozen=True)
class QuietWait:
    """How quiet the machine must be before a cell starts."""

    max_load: float
    max_wait_s: float = QUIET_MAX_S

    @classmethod
    def from_env(cls, env: Mapping[str, str]) -> QuietWait | None:
        if not env.get(QUIET_ENV):
            return None
        max_load = _env_number(env, QUIET_ENV, env[QUIET_ENV])
        max_wait_s = _env_number(env, QUIET_MAX_ENV, env.get(QUIET_MAX_ENV) or str(QUIET_MAX_S))
        if max_load <= 0:
            raise ValueError(f"{QUIET_ENV} must be above 0, got {env[QUIET_ENV]!r}")
        return cls(max_load=max_load, max_wait_s=max_wait_s)


def _env_number(env: Mapping[str, str], name: str, text: str) -> float:
    try:
        value = float(text)
    except ValueError:
        value = math.nan
    if not math.isfinite(value) or value < 0:
        raise ValueError(f"{name} must be a number that is not negative, got {text!r}")
    return value


def wait_for_quiet(compose: Compose, clock: RealClock, quiet: QuietWait, label: str) -> None:
    """Hold a cell back until the load is low enough or the longest wait is over."""
    waited = 0.0
    while True:
        load = read_load(compose)
        shown = "load unknown" if load is None else f"load {load:.2f}"
        if load is not None and load < quiet.max_load:
            print(f"QUIET: {label}: {shown} after {waited:.0f} s", flush=True)
            return
        if waited >= quiet.max_wait_s:
            print(f"NOT QUIET: {label}: {shown} after {waited:.0f} s, running anyway", flush=True)
            return
        print(
            f"WAIT: {label}: {shown}, needs below {quiet.max_load:.2f} ({waited:.0f} s so far)",
            flush=True,
        )
        pause = min(QUIET_POLL_S, quiet.max_wait_s - waited)
        clock.sleep(pause)
        waited += pause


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
        load = read_load(self.compose)
        if load is not None:
            self.load_samples.append(load)
        self._read_docker_stats()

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
        return {
            # None, not 0.0: no reading must not look like an idle machine.
            "load_avg_max": max(self.load_samples, default=None),
            "load_avg_samples": list(self.load_samples),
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
    dual_backend_factory: Callable[[], DualNetemBackend] | None = None
    quiet: QuietWait | None = None


def write_params_file(path: Path, settings: Mapping[str, Mapping[str, Setting]]) -> None:
    """Write settings as the ROS 2 parameters file the launch files load."""
    tree = {node: {"ros__parameters": dict(values)} for node, values in settings.items()}
    path.write_text(yaml.safe_dump(tree, sort_keys=False), encoding="utf-8")


def _node_settings(compose: Compose, clock: RealClock, node: str) -> dict[str, object]:
    """Every setting a running node reports, with nested names joined by dots."""

    def flat(tree: Mapping[str, object], prefix: str = "") -> dict[str, object]:
        found: dict[str, object] = {}
        for key, value in tree.items():
            if isinstance(value, Mapping):
                found |= flat(value, f"{prefix}{key}.")
            else:
                found[f"{prefix}{key}"] = value
        return found

    reason = "no output"
    for attempt in range(PARAMS_ATTEMPTS):
        if attempt:
            clock.sleep(1.0)
        # Either side can answer for every node: nothing is impaired yet. No
        # daemon, because it would keep running beside the measured stack.
        for side in SIDES:
            result = compose.exec_in(side, ["ros2", "param", "dump", "--no-daemon", f"/{node}"])
            lines = result.stdout.splitlines()
            if result.returncode == 0 and f"/{node}:" in lines:
                # The session's own log lines come first on the same stream.
                block = takewhile(
                    lambda line: line[:1] == " ", lines[lines.index(f"/{node}:") + 1 :]
                )
                tree = yaml.safe_load("\n".join(block)) or {}
                return flat(tree.get("ros__parameters") or {})
            reason = " ".join((result.stderr or result.stdout).split()) or reason
    raise ComposeError(f"could not read the settings of {node}: {reason}")


def _same_setting(asked: object, found: object) -> bool:
    if isinstance(asked, bool) or isinstance(found, bool):
        return asked is found
    if isinstance(asked, int | float) and isinstance(found, int | float):
        return math.isclose(asked, found, rel_tol=1e-9)
    if isinstance(asked, list) and isinstance(found, list):
        return len(asked) == len(found) and all(map(_same_setting, asked, found))
    return asked == found


def check_params(
    compose: Compose, clock: RealClock, settings: Mapping[str, Mapping[str, Setting]]
) -> dict[str, dict[str, object]]:
    """Read settings back from the running nodes; raise unless every one arrived."""
    reported: dict[str, dict[str, object]] = {}
    for node, wanted in settings.items():
        found = _node_settings(compose, clock, node)
        for name, value in wanted.items():
            if name not in found:
                raise ComposeError(f"{node} has no setting {name}")
            if not _same_setting(value, found[name]):
                raise ComposeError(f"{node} {name} is {found[name]}, asked for {value}")
        reported[node] = {name: found[name] for name in wanted}
    return reported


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


def start_byte_counters(
    compose: Compose, backend: DualNetemBackend, cell_dir: str, seconds: float
) -> None:
    """Record how much each radio sends, once a second, until the cell is over."""
    for side in SIDES:
        interfaces = {
            radio: name for (at, radio), name in backend.interfaces().items() if at == side
        }
        out = f"{cell_dir}/{INTERFACE_BYTES.format(side=side)}"
        command = sampler_command(out, interfaces, seconds=seconds)
        result = compose.compose_output("exec", "-d", "-T", side, *command)
        if result.returncode != 0:
            reason = " ".join((result.stderr or result.stdout).split())
            raise ComposeError(f"could not start the byte counters on {side}: {reason}")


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


def new_run_dir(folder: Path) -> Path:
    """The next ``cell<NNN>`` in a folder. The containers see the name."""
    folder.mkdir(parents=True, exist_ok=True)
    path = folder / f"cell{len(list(folder.iterdir())) + 1:03d}"
    path.mkdir()
    return path


def store_cell(run_dir: Path, private_dir: Path, out_dir: Path, *, done: bool) -> None:
    """Copy both folders of a run to its place in the results, whole or not at all.

    The copy gets its name, and a finished cell its marker, only once every
    file is there. An interruption can therefore not leave a cell that looks
    finished.
    """
    partial = out_dir.with_name(f".{out_dir.name}.partial")
    if partial.exists():
        shutil.rmtree(partial)
    shutil.copytree(run_dir, partial)
    shutil.copytree(private_dir, partial, dirs_exist_ok=True)
    if done:
        (partial / DONE_MARKER).write_text(DONE_TEXT, encoding="utf-8")
    partial.rename(out_dir)


def why_not_done(ctx: CellContext, cell: CellSpec) -> str | None:
    """Why a cell must run, or None when its results are there and complete."""
    out_dir = ctx.out_root / cell.relpath()
    if not out_dir.exists():
        return "not run yet"
    marker = out_dir / DONE_MARKER
    if not marker.exists():
        return "it did not finish"
    if marker.read_bytes() != DONE_TEXT.encode():
        return f"damaged {DONE_MARKER}"
    try:
        found = ConditionJson.model_validate_json((out_dir / "condition.json").read_bytes())
    except (OSError, ValueError):
        return "condition.json is missing or damaged"
    same = (
        found.condition_id == cell.condition_id
        and found.profile == cell.profile
        and found.rep == cell.rep
        and found.params == cell.params
        and found.variant == cell.variant
        and found.params_override == cell.params_override
        and found.networks == cell.networks
        and found.events == cell.events
        and found.t_warm_ns - found.t_start_ns == int(ctx.warmup_s * 1e9)
        and found.t_end_ns - found.t_warm_ns == int(ctx.duration_s * 1e9)
    )
    if not same:
        return "it was measured with different settings"
    # One table has to come from one version of the project.
    if found.image_id != ctx.image_id:
        return "it was measured with another image"
    if found.git_sha != ctx.git_sha:
        return "it was measured with another commit"
    if found.seed != ctx.seed:
        return "it was measured with another seed"
    # Its numbers don't count. Without the wait, a second try would be no better.
    if ctx.quiet is not None and is_contended(out_dir):
        return "the machine was busy when it was measured"
    return None


def run_events(
    clock: RealClock, backend: DualNetemBackend, cell: CellSpec, t_warm_ns: int, log: Path
) -> None:
    """Change the radios at the times the condition gives, and record when it happened.

    The times in ``log`` are the ones to measure from: a change takes a moment to
    reach both sides.
    """
    for event in cell.events or []:
        due_ns = t_warm_ns + int(event.t_s * 1e9)
        clock.sleep(max(0.0, (due_ns - clock.now_ns()) / 1e9))
        t_begin_ns = clock.now_ns()
        late_s = (t_begin_ns - due_ns) / 1e9
        if late_s > MAX_EVENT_DELAY_S:
            raise ImpairError(
                f"{event.action} of {event.network} at {event.t_s:g} s came {late_s:.1f} s late"
            )
        params = {"blackout": BLACKOUT, "restore": cell.networks[event.network]}.get(
            event.action, event.params
        )
        backend.change(event.network, params)
        line = {
            "t_s": event.t_s,
            "network": event.network,
            "action": event.action,
            "t_begin_ns": t_begin_ns,
            "t_done_ns": clock.now_ns(),
        }
        with open(log, "a", encoding="utf-8") as handle:
            handle.write(json.dumps(line) + "\n")


def run_cell(ctx: CellContext, cell: CellSpec) -> tuple[bool, str]:
    """Run one cell. Returns (ok, reason). Never raises for a failing cell."""
    with tempfile.TemporaryDirectory(prefix="rover-link-cell-") as private_dir:
        return _run_cell(ctx, cell, Path(private_dir))


def _run_cell(ctx: CellContext, cell: CellSpec, private_dir: Path) -> tuple[bool, str]:
    out_dir = ctx.out_root / cell.relpath()
    try:
        run_dir_host = new_run_dir(ctx.runs_root / ctx.run_id)
    except OSError as exc:
        return False, f"could not make a run folder: {exc}"
    run_dir_container = f"/runs/{ctx.run_id}/{run_dir_host.name}"
    # Before the run, not after it: a process killed half-way stores nothing,
    # and the old results would then be analysed as if they belonged here.
    try:
        if out_dir.exists():
            shutil.rmtree(out_dir)
    except OSError as exc:
        return False, f"could not remove the old results: {exc}"

    # Every cell runs in fresh containers, and Docker can assign the radio
    # network to a different interface name than in the previous cell. A new
    # backend per cell re-resolves each side's radio interface instead of
    # reusing a cached name that may now point at the ground network.
    if cell.networks is not None:
        if ctx.dual_backend_factory is None:
            return False, "nothing can impair two radios here"
        backend = ctx.dual_backend_factory()
    else:
        backend = ctx.backend_factory() if ctx.backend_factory is not None else ctx.backend
    collector = ctx.collector_factory()
    bags_started = False
    applied = False
    collector_started = False
    t_start_ns = t_warm_ns = t_end_ns = ctx.clock.now_ns()
    readback = None
    failure: str | None = None
    # Set at the very end: an interruption is not an Exception, so a missing
    # failure alone would not mean that the cell was measured to the end.
    finished = False

    try:
        try:
            ctx.compose.run_compose("down", "-v", "--remove-orphans")
        except ComposeError:
            pass
        # Always set: a value left over in the shell would change plain cells too.
        ctx.compose.env[PARAMS_ENV] = ""
        if cell.params_override is not None:
            write_params_file(run_dir_host / PARAMS_FILE, cell.params_override)
            ctx.compose.env[PARAMS_ENV] = f"{run_dir_container}/{PARAMS_FILE}"
        ctx.compose.env["RL_RUN_DIR"] = run_dir_container
        ctx.compose.up(profile=cell.profile, run_dir=run_dir_container)
        if cell.params_override is not None:
            reported = check_params(ctx.compose, ctx.clock, cell.params_override)
            (run_dir_host / PARAMS_READBACK_FILE).write_text(
                json.dumps(reported, indent=2) + "\n", encoding="utf-8"
            )
        collector.start()
        collector_started = True
        start_bags(ctx.compose, run_dir_container)
        wait_for_bags(ctx.compose, ctx.clock)
        bags_started = True

        # Also when only some of the four interfaces took it, clear() must run.
        applied = cell.networks is not None
        readback = backend.apply(cell.params if cell.networks is None else cell.networks)
        applied = True
        t_start_ns = ctx.clock.now_ns()
        t_warm_ns = t_start_ns + int(ctx.warmup_s * 1e9)
        t_end_ns = t_warm_ns + int(ctx.duration_s * 1e9)
        if cell.networks is not None:
            seconds = ctx.warmup_s + ctx.duration_s
            start_byte_counters(ctx.compose, backend, run_dir_container, seconds)

        ctx.clock.sleep(ctx.warmup_s)
        if cell.events:
            run_events(ctx.clock, backend, cell, t_warm_ns, private_dir / EVENTS_FILE)
            ctx.clock.sleep(max(0.0, (t_end_ns - ctx.clock.now_ns()) / 1e9))
        else:
            ctx.clock.sleep(ctx.duration_s)
        grace_s = 2.0 + 2.0 * cell.longest_delay_ms() / 1000.0
        ctx.clock.sleep(grace_s)

        stop_bags(ctx.compose, ctx.clock)
        bags_started = False
        if cell.networks is not None:
            for side in SIDES:
                counters = run_dir_host / INTERFACE_BYTES.format(side=side)
                if not counters.is_file() or not counters.stat().st_size:
                    raise ComposeError(f"the byte counters on {side} recorded nothing")
        backend.clear()
        applied = False
        exited = router_exit(run_dir_host)
        if exited is not None:
            raise ComposeError(exited)
        finished = True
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
        # A full disk must not keep the stack from coming down below.
        try:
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
                    variant=cell.variant,
                    params_override=cell.params_override,
                    networks=cell.networks,
                    events=cell.events,
                )
                (private_dir / "condition.json").write_text(
                    condition.model_dump_json(indent=2) + "\n", encoding="utf-8"
                )
            store_cell(run_dir_host, private_dir, out_dir, done=finished)
        except OSError as exc:
            finished = False
            failure = failure or f"could not store the results: {exc}"

        try:
            ctx.compose.run_compose("down", "-v", "--remove-orphans")
        except ComposeError:
            pass

    return finished, failure or ""


def run_cells(ctx: CellContext, cells: Sequence[CellSpec], *, resume: bool = False) -> int:
    """Run cells, skipping done ones when resuming. Returns the done count."""
    done = 0
    for cell in cells:
        if resume:
            reason = why_not_done(ctx, cell)
            if reason is None:
                print(f"SKIP (done): {cell.label()}")
                done += 1
                continue
            if (ctx.out_root / cell.relpath()).exists():
                print(f"REDO: {cell.label()}: {reason}")
        if ctx.quiet is not None:
            wait_for_quiet(ctx.compose, ctx.clock, ctx.quiet, cell.label())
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
        # Of the rover alone: an overlay can add services with other images.
        result = compose.compose_output("config", "--images", "rover")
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
    compose_files: Sequence[Path | str] = (),
    **options: object,
) -> int:
    matrix_path = Path(str(options["matrix"]))
    matrix = load_matrix(matrix_path)
    out_root = Path(str(options["out"]))
    compose = Compose(run=run, repo_root=repo_root, env=env, compose_files=compose_files)
    compose.env["RL_RERUN_MODE"] = matrix.rerun_mode
    quiet = QuietWait.from_env(compose.env)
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
        cells = [
            cell
            for cell in cells
            if cell.rep == rep and cell.profile == profile and cell.variant is None
        ]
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
        dual_backend_factory=lambda: DualNetemBackend(compose.exec_in, compose.radio_interfaces),
        quiet=quiet,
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
