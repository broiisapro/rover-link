"""Bypass and failsafe check.

The check starts the tuned stack, waits until teleop is flowing, applies 100 %
loss on both radio egress paths for a short blackout, clears it and reads the
run's JSONL streams. It passes only when no ``TeleopCommand`` sent in the
blackout (after a 50 ms application allowance) reaches the rover, the
link-loss failsafe engages within 600 ms, and teleop resumes with the failsafe
re-armed within 3 s of clearing.

With ``RL_PARAMS_OVERRIDE`` the check runs with other node settings. They are read
back from the nodes first: a misspelt one would check the defaults, and pass.

Every step goes through the injectable :class:`BypassIO` protocol so the
orchestration and the pure :func:`evaluate` can be tested without Docker. The
result is written as ``bypass.json``, which gate G9 reads, and the CLI prints the exact PASSED line.
"""

from __future__ import annotations

import json
import sys
import time
from dataclasses import dataclass
from pathlib import Path
from typing import Protocol

import yaml

from rover_link_harness.compose import Compose, ComposeError
from rover_link_harness.impair.base import ImpairError
from rover_link_harness.impair.netem import NetemBackend, build_netem_args
from rover_link_harness.schemas import ConditionParams
from rover_link_harness.sweep import (
    PARAMS_ENV,
    RealClock,
    check_params,
    default_git_sha,
    default_image_id,
    load_matrix,
    read_load,
)

BYPASS_MATRIX = Path("configs") / "sweeps" / "bypass.yaml"
EXCLUSION_NS = 50_000_000
# "$1" is the interface; the rest are netem's arguments.
TC_BLACKOUT = 'dev=$1; shift; tc qdisc replace dev "$dev" root netem "$@"'
TC_CLEAR = 'tc qdisc del dev "$1" root'
FAILSAFE_LIMIT_MS = 600.0
REARM_LIMIT_MS = 3000.0
POST_CLEAR_S = 3.5
TELEOP_WAIT_S = 30.0
TELEOP_MIN_RECORDS = 30
TELEOP_MIN_DELIVERY = 0.8
HEARTBEAT_MIN_HZ = 4.0


class BypassError(Exception):
    """Raised when the check cannot be run or the stack misbehaves."""


@dataclass(frozen=True)
class BypassResult:
    blackout_delivered: int
    failsafe_ms: float | None
    rearm_ms: float | None
    t_blackout_start_ns: int
    t_blackout_end_ns: int
    teleop_resume_ms: float | None
    passed: bool

    def to_json(self) -> dict:
        """The keys of ``bypass.json`` about the blackout (the resume time is a pass condition)."""
        return {
            "blackout_delivered": self.blackout_delivered,
            "failsafe_ms": self.failsafe_ms,
            "rearm_ms": self.rearm_ms,
            "t_blackout_start_ns": self.t_blackout_start_ns,
            "t_blackout_end_ns": self.t_blackout_end_ns,
            "passed": self.passed,
        }


class BypassIO(Protocol):
    """Side effects needed by :func:`run_check`; faked in host tests."""

    def start(self) -> None: ...

    def wait_for_teleop(self) -> None: ...

    def apply_blackout(self) -> int:
        """Silence both sides; return when the base went silent."""
        ...

    def sleep(self, seconds: float) -> None: ...

    def clear(self) -> int: ...

    def now_ns(self) -> int: ...

    def read_streams(self) -> tuple[list[dict], list[dict], list[dict]]: ...

    def load(self) -> float | None:
        """The machine's load average, or None when it can't be read."""
        ...

    def versions(self) -> tuple[str, str]:
        """The commit and the image."""
        ...

    def stop(self) -> None: ...


def load_bypass_condition(repo_root: Path | str) -> tuple[float, ConditionParams]:
    """Read the blackout duration and parameters from the bypass matrix."""
    matrix = load_matrix(Path(repo_root) / BYPASS_MATRIX)
    if not matrix.conditions:
        raise BypassError("bypass matrix has no condition")
    return float(matrix.duration_s), matrix.conditions[0].to_params()


def _first_event(events: list[dict], name: str, after_ns: int) -> int | None:
    times = sorted(
        int(event["t_ns"])
        for event in events
        if event.get("event") == name and int(event["t_ns"]) >= after_ns
    )
    return times[0] if times else None


def evaluate(
    teleop_tx: list[dict],
    teleop_rx: list[dict],
    estop_events: list[dict],
    *,
    t_blackout_start_ns: int,
    t_blackout_end_ns: int,
    t_clear_ns: int,
    exclusion_ns: int = EXCLUSION_NS,
    post_clear_ns: int | None = None,
) -> BypassResult:
    """Apply the pass rules to one blackout's event streams.

    ``blackout_delivered`` counts unique commands sent in
    ``[start + exclusion, end]`` whose seq appears at the rover, regardless of
    when it arrived, so a command buffered and delivered after the clear still
    counts as a bypass. Teleop resumes on the first command sent after the
    clear that reaches the rover; the resume must happen within 3 s.
    """
    sent_in_blackout = {
        int(record["seq"])
        for record in teleop_tx
        if t_blackout_start_ns + exclusion_ns <= int(record["t_sent_ns"]) <= t_blackout_end_ns
    }
    received = {int(record["seq"]) for record in teleop_rx}
    blackout_delivered = len(sent_in_blackout & received)

    engaged_ns = _first_event(estop_events, "failsafe_engaged", t_blackout_start_ns)
    failsafe_ms = (engaged_ns - t_blackout_start_ns) / 1e6 if engaged_ns is not None else None

    rearmed_ns = _first_event(estop_events, "failsafe_rearmed", t_clear_ns)
    rearm_ms = (rearmed_ns - t_clear_ns) / 1e6 if rearmed_ns is not None else None

    resume_times = sorted(
        int(record["t_recv_ns"]) for record in teleop_rx if int(record["t_sent_ns"]) >= t_clear_ns
    )
    teleop_resume_ms = (resume_times[0] - t_clear_ns) / 1e6 if resume_times else None

    within_post_clear = (
        teleop_resume_ms is not None
        and teleop_resume_ms <= REARM_LIMIT_MS
        and (post_clear_ns is None or resume_times[0] <= t_clear_ns + post_clear_ns)
    )
    passed = (
        blackout_delivered == 0
        and failsafe_ms is not None
        and failsafe_ms <= FAILSAFE_LIMIT_MS
        and rearm_ms is not None
        and rearm_ms <= REARM_LIMIT_MS
        and within_post_clear
    )
    return BypassResult(
        blackout_delivered=blackout_delivered,
        failsafe_ms=round(failsafe_ms, 1) if failsafe_ms is not None else None,
        rearm_ms=round(rearm_ms, 1) if rearm_ms is not None else None,
        t_blackout_start_ns=int(t_blackout_start_ns),
        t_blackout_end_ns=int(t_blackout_end_ns),
        teleop_resume_ms=round(teleop_resume_ms, 1) if teleop_resume_ms is not None else None,
        passed=passed,
    )


def timed_tc(compose: Compose, backend: NetemBackend, side: str, command: str, *args: str) -> int:
    """Run ``tc`` in a container and return that container's time right after it.

    The events carry the containers' time. The host learns that the command has
    run only when ``docker exec`` returns, which on a slow machine took longer
    than the watchdog's 500 ms.
    """
    interface = backend.interface(side)
    script = f"{command} && date +%s%N"
    result = compose.exec_in(side, ["sh", "-c", script, "sh", interface, *args])
    if result.returncode != 0 or not result.stdout.strip().isdigit():
        raise ImpairError(f"{side}: tc failed: {one_line(result.stderr or result.stdout)}")
    return int(result.stdout)


def one_line(text: str | None) -> str:
    return " ".join(str(text or "").split())


def _read_jsonl(path: Path) -> list[dict]:
    if not path.is_file():
        return []
    return [
        json.loads(line) for line in path.read_text(encoding="utf-8").splitlines() if line.strip()
    ]


class ComposeBypassIO:
    """Real check I/O: canonical compose stack plus the netem backend."""

    def __init__(
        self,
        *,
        repo_root: Path | str,
        env: dict[str, str] | None = None,
        params: ConditionParams | None = None,
        run_id: str | None = None,
        clock: object | None = None,
    ) -> None:
        self.compose = Compose(repo_root=repo_root, env=env)
        self.backend = NetemBackend(self.compose.exec_in)
        self.params = params or ConditionParams(
            loss_pct=100.0, loss_model="bernoulli", delay_ms=0, jitter_ms=0
        )
        self.run_id = run_id or f"bypass-{time.strftime('%Y%m%d-%H%M%S')}"
        self.run_dir = self.compose.repo_root / "runs" / self.run_id
        self._clock = clock

    def _now(self) -> int:
        return int(self._clock.time_ns() if self._clock is not None else time.time_ns())

    def _sleep(self, seconds: float) -> None:
        if self._clock is not None:
            self._clock.sleep(seconds)
        else:
            time.sleep(seconds)

    def start(self) -> None:
        self.run_dir.mkdir(parents=True, exist_ok=True)
        try:
            self.compose.up(profile="tuned", run_dir=f"/runs/{self.run_id}")
            # Resolve the radio interfaces before the readiness loop so the
            # apply path after the final freshness check is only tc calls.
            for side in ("rover", "base"):
                self.backend.interface(side)
            path = self.compose.env.get(PARAMS_ENV)
            if path:
                check_params(self.compose, RealClock(), self._changed_settings(path))
        except ComposeError as exc:
            raise BypassError(str(exc)) from exc

    def _changed_settings(self, path: str) -> dict[str, dict]:
        """The settings file by node, read where the nodes read it."""
        shown = self.compose.exec_in("base", ["cat", path])
        if shown.returncode != 0:
            raise BypassError(f"could not read the settings: {one_line(shown.stderr)}")
        nodes = yaml.safe_load(shown.stdout)
        try:
            settings = {node: dict(tree["ros__parameters"]) for node, tree in nodes.items()}
        except (AttributeError, KeyError, TypeError, ValueError):
            settings = {}
        if not settings or any("*" in node for node in settings):
            raise BypassError(f"{path} is not a file with settings for named nodes")
        return settings

    def _streams(self) -> tuple[list[dict], list[dict], list[dict]]:
        return (
            _read_jsonl(self.run_dir / "base" / "teleop_tx.jsonl"),
            _read_jsonl(self.run_dir / "rover" / "teleop_rx.jsonl"),
            _read_jsonl(self.run_dir / "rover" / "estop_events.jsonl"),
        )

    def _heartbeats(self) -> list[dict]:
        return _read_jsonl(self.run_dir / "rover" / "heartbeat_rx.jsonl")

    def _failsafe_active(self, events: list[dict]) -> bool:
        last = None
        for event in sorted(events, key=lambda item: int(item["t_ns"])):
            if event.get("event") in ("failsafe_engaged", "failsafe_rearmed"):
                last = event["event"]
        return last == "failsafe_engaged"

    def _ready_reason(self) -> str | None:
        tx, rx, events = self._streams()
        if len(tx) < TELEOP_MIN_RECORDS or len(rx) < TELEOP_MIN_RECORDS:
            return "not enough teleop records yet"
        recent = tx[-TELEOP_MIN_RECORDS:]
        sent = {int(record["seq"]) for record in recent}
        got = {int(record["seq"]) for record in rx}
        delivered = len(sent & got) / len(sent)
        age_s = (time.time_ns() - int(recent[-1]["t_sent_ns"])) / 1e9
        heartbeats = self._heartbeats()
        if delivered < TELEOP_MIN_DELIVERY:
            return f"delivery is {delivered:.2f}"
        if age_s > 2.0:
            return f"last command is {age_s:.1f} s old"
        if not heartbeats:
            return "no heartbeats"
        now_ns = time.time_ns()
        if (now_ns - int(heartbeats[-1]["t_recv_ns"])) / 1e9 > 0.25:
            return "the heartbeat is stale"
        recent_heartbeats = [
            record for record in heartbeats if now_ns - int(record["t_recv_ns"]) <= 1_000_000_000
        ]
        if len(recent_heartbeats) < 4:
            return "heartbeats are not arriving at 10 Hz"
        if self._failsafe_active(events):
            return "failsafe is engaged before the blackout"
        return None

    def wait_for_teleop(self) -> None:
        deadline = time.monotonic() + TELEOP_WAIT_S
        last_reason = "no streams yet"
        while time.monotonic() < deadline:
            reason = self._ready_reason()
            if reason is None:
                # A short stable window keeps a transient CPU-starvation
                # failsafe from landing on top of the blackout.
                events_before = len(self._streams()[2])
                self._sleep(1.0)
                if len(self._streams()[2]) != events_before:
                    last_reason = "failsafe state changed during the stability window"
                elif self._ready_reason() is None:
                    return
                else:
                    last_reason = self._ready_reason() or "stack became unready"
            else:
                last_reason = reason
            self._sleep(0.2)
        raise BypassError(f"teleop never became ready: {last_reason}")

    def apply_blackout(self) -> int:
        # Apply immediately after a heartbeat arrives: if the base->rover path
        # was already silent for longer than the 500 ms watchdog when the
        # blackout starts, the failsafe event would predate the blackout and
        # the check could not attribute it to the impairment.
        deadline = time.monotonic() + 15.0
        while time.monotonic() < deadline:
            heartbeats = self._heartbeats()
            events = self._streams()[2]
            if heartbeats and not self._failsafe_active(events):
                age_ns = self._now() - int(heartbeats[-1]["t_recv_ns"])
                if age_ns <= 100_000_000:
                    break
            self._sleep(0.01)
        else:
            raise BypassError(
                "no fresh heartbeat with the failsafe armed before the blackout; "
                "the link is unhealthy, so the blackout result would be meaningless"
            )
        # The base first: its silence is what the rover's watchdog counts from.
        start_ns = self._timed("base", TC_BLACKOUT, *build_netem_args(self.params))
        self._timed("rover", TC_BLACKOUT, *build_netem_args(self.params))
        self.backend.verify(self.params)
        return start_ns

    def _timed(self, side: str, command: str, *args: str) -> int:
        try:
            return timed_tc(self.compose, self.backend, side, command, *args)
        except ImpairError as exc:
            raise BypassError(str(exc)) from exc

    def sleep(self, seconds: float) -> None:
        self._sleep(seconds)

    def clear(self) -> int:
        clear_ns = self._timed("base", TC_CLEAR)
        self._timed("rover", TC_CLEAR)
        return clear_ns

    def now_ns(self) -> int:
        return self._timed("base", "true")

    def read_streams(self) -> tuple[list[dict], list[dict], list[dict]]:
        return self._streams()

    def load(self) -> float | None:
        return read_load(self.compose)

    def versions(self) -> tuple[str, str]:
        image_id = default_image_id(self.compose.run, self.compose.env, self.compose)
        return default_git_sha(self.compose.repo_root), image_id

    def stop(self) -> None:
        try:
            self.compose.down()
        except ComposeError as exc:
            print(f"WARNING: stack teardown failed: {exc}", file=sys.stderr)


def run_check(io: BypassIO, out: Path, duration_s: float = 5.0) -> BypassResult:
    """Run the blackout once, write ``bypass.json`` and return the result.

    The file also says which commit and image were checked and how busy the machine
    was, so that a result can't pass for one of another sweep.
    """
    loads = [io.load()]
    io.start()
    try:
        io.wait_for_teleop()
        t_start_ns = io.apply_blackout()
        io.sleep(duration_s)
        t_end_ns = io.now_ns()
        t_clear_ns = io.clear()
        io.sleep(POST_CLEAR_S)
        teleop_tx, teleop_rx, estop_events = io.read_streams()
        result = evaluate(
            teleop_tx,
            teleop_rx,
            estop_events,
            t_blackout_start_ns=t_start_ns,
            t_blackout_end_ns=t_end_ns,
            t_clear_ns=t_clear_ns,
            post_clear_ns=int(POST_CLEAR_S * 1e9),
        )
        loads.append(io.load())
        git_sha, image_id = io.versions()
        written = result.to_json() | {
            "git_sha": git_sha,
            "image_id": image_id,
            "load_avg_max": None if None in loads else max(loads),
        }
        out.parent.mkdir(parents=True, exist_ok=True)
        out.write_text(json.dumps(written, indent=2) + "\n", encoding="utf-8")
        return result
    finally:
        io.stop()


def passed_line(result: BypassResult) -> str:
    failsafe = "never" if result.failsafe_ms is None else f"{result.failsafe_ms:.0f}"
    rearm = "never" if result.rearm_ms is None else f"{result.rearm_ms:.0f}"
    return (
        f"BYPASS CHECK PASSED: {result.blackout_delivered} teleop msgs delivered in blackout; "
        f"failsafe engaged in {failsafe} ms; re-armed in {rearm} ms"
    )


def failed_line(result: BypassResult) -> str:
    failsafe = "never" if result.failsafe_ms is None else f"{result.failsafe_ms:.0f} ms"
    rearm = "never" if result.rearm_ms is None else f"{result.rearm_ms:.0f} ms"
    resume = "never" if result.teleop_resume_ms is None else f"{result.teleop_resume_ms:.0f} ms"
    return (
        f"BYPASS CHECK FAILED: {result.blackout_delivered} teleop msgs delivered in blackout; "
        f"failsafe engaged at {failsafe}; re-armed at {rearm}; teleop resumed at {resume}"
    )


def main(
    *,
    out: str,
    io: BypassIO | None = None,
    repo_root: Path | str | None = None,
    env: dict[str, str] | None = None,
    **options: object,
) -> int:
    root = Path(repo_root) if repo_root is not None else Compose(repo_root=None, env=env).repo_root
    duration_s, params = load_bypass_condition(root)
    if io is None:
        io = ComposeBypassIO(repo_root=root, env=env, params=params)

    result = run_check(io, Path(out), duration_s=duration_s)
    if result.passed:
        print(passed_line(result))
        return 0
    print(failed_line(result), file=sys.stderr)
    return 1
