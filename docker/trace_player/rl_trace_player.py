#!/usr/bin/env python3
"""Replay a link schedule on one side's egress with ``tc``.

    rl-trace-player SCHEDULE --start-file FILE --log FILE (--peer NAME | --interface IF)

Runs in a container that shares the network namespace of the side it impairs,
so it uses the standard library only.

SCHEDULE has one JSON object per line: ``t_ms`` (first 0, strictly
increasing), ``delay_ms``, ``rate_kbit`` and either ``loss_pct`` (0 to 100) or
``ge_params`` with the fractions p (good to bad), r (bad to good), h
(delivered while bad) and k (delivered while good).

The player waits for the start file ``{"t_zero_ns": <wall-clock ns>}``, puts a
link with step 0's parameters in place for the warm-up, then applies each step
at t_zero + t_ms. It holds the last step until SIGTERM or SIGINT, writes a
summary and removes its qdiscs.

netem does delay and loss. Its own rate is not used, because its ``limit`` also
counts packets that only wait out their delay. Below it, an ``htb`` class does
the rate and its queue counts the bytes that wait, as many as in the harness's
fixed conditions. Those use ``tbf``, which can't be changed while it runs: each
change fills its bucket again. Ten changes a second let 57 % too much through at
200 kbit/s and 9 % at 1000 kbit/s (packets of 150 bytes); with ``htb`` it was
less than 1 %.

Changing the link keeps the packets that wait in it: at ten changes a second none
were lost and none changed places. A shorter delay is the exception, because netem
sends by due time: packets that come after it overtake those before.

Exit codes: 0 when stopped without a failure, 1 when anything failed while
running, even a single tc call, and 2 for bad input. Being late is no failure:
only ``player_ok`` in the summary says whether the run can be used.

The log has one line per step. ``applied`` is what tc reported afterwards, in
the schedule's units. It is null with ``ok`` false when a call failed, and null
with ``ok`` true and no ``error`` when the next step was already due, so
nothing was read back. The last line is the summary. Steps that were more than
50 ms overdue when the player was stopped count as late there (``overdue``).

Every netem change puts its Gilbert-Elliott state back to good, which ends a
burst. A step with ``ge_params`` whose delay and loss are those of the step before
therefore leaves netem alone. Any other change still cuts bursts short: sent every
100 ms, 6.6 % loss became 1.1 % (p 1 %, r 10 %, 50 packets a second). So steps with
different ``ge_params`` or delay have to be much longer than the bursts, or the link
loses less than the parameters say; the readback can't show that.
"""

from __future__ import annotations

import argparse
import json
import math
import re
import signal
import subprocess
import sys
import time
from collections.abc import Callable, Sequence
from pathlib import Path
from subprocess import CompletedProcess
from typing import Any, TextIO

NS_PER_MS = 1_000_000

START_POLL_S = 0.05
MAX_SLEEP_S = 0.02
COMMAND_TIMEOUT_S = 5.0
# A readback is skipped when the next step is due within this time. It is two tc
# calls of a few milliseconds each, so it doesn't make a step late by itself.
READBACK_MARGIN_NS = 10 * NS_PER_MS

LATE_LIMIT_NS = 50 * NS_PER_MS
MAX_LATE_PERCENT = 2

DELAY_TOLERANCE_MS = 0.5
LOSS_TOLERANCE_PCT = 0.1
GE_TOLERANCE = 0.001

# Same queue as the harness's netem backend: about 100 ms of full-size packets,
# counted in bytes with their Ethernet header.
PACKET_BYTES = 1500
FRAME_BYTES = 1514
BUFFER_FRACTION = 0.1
MIN_QUEUE_PKTS = 10
# The smallest burst that lets a full packet pass keeps the rate steady.
BURST_BYTES = 1600
# Room for every packet under way; netem's default of 1000 is one more limit.
DELAY_LINE_PKTS = 10_000

NETEM = ("root", "handle", "1:", "netem")
SHAPER = ("parent", "1:1", "handle", "10:", "htb", "default", "1")
SHAPER_CLASS = ("parent", "10:", "classid", "10:1", "htb")
QUEUE = ("parent", "10:1", "handle", "20:", "bfifo")

GE_KEYS = ("p", "r", "h", "k")

# Far above any link worth replaying. tc shows faster rates rounded.
MAX_DELAY_MS = 60_000
MAX_RATE_KBIT = 1_000_000

Run = Callable[[Sequence[str]], CompletedProcess]


class PlayerError(Exception):
    """The player cannot continue; the message is one line for stderr."""


class ScheduleError(PlayerError):
    """The schedule file is not valid."""


class SystemClock:
    """Wall clock, because every other measurement in a run uses it."""

    def now_ns(self) -> int:
        return time.time_ns()

    def sleep(self, seconds: float) -> None:
        time.sleep(seconds)


def run_command(argv: Sequence[str]) -> CompletedProcess:
    """Run one command; a missing or hanging one becomes a failed result.

    The command gets its own session so that Ctrl-C, which reaches the whole
    foreground process group, stops the player without cutting tc short.
    """
    try:
        return subprocess.run(
            list(argv),
            capture_output=True,
            text=True,
            errors="replace",
            timeout=COMMAND_TIMEOUT_S,
            start_new_session=True,
        )
    except subprocess.TimeoutExpired:
        return CompletedProcess(argv, 124, "", f"{argv[0]}: no answer in {COMMAND_TIMEOUT_S:g} s")
    except OSError as exc:
        return CompletedProcess(argv, 127, "", f"{argv[0]}: {exc}")


# --- schedule --------------------------------------------------------------


def _is_int(value: Any) -> bool:
    return isinstance(value, int) and not isinstance(value, bool)


def _require_number(name: str, value: Any, low: float, high: float) -> None:
    number = isinstance(value, float) or _is_int(value)
    if not number or not low <= value <= high:  # NaN fails the comparison
        raise ScheduleError(f"{name} must be a number from {low} to {high}, got {value!r}")


def _check_step(step: Any, previous_t_ms: int | None) -> dict:
    if not isinstance(step, dict):
        raise ScheduleError("not a JSON object")
    if ("loss_pct" in step) == ("ge_params" in step):
        raise ScheduleError("needs exactly one of loss_pct and ge_params")
    loss = "loss_pct" if "loss_pct" in step else "ge_params"
    expected = {"t_ms", "delay_ms", "rate_kbit", loss}
    if missing := sorted(expected - step.keys()):
        raise ScheduleError(f"missing {', '.join(missing)}")
    if unknown := sorted(step.keys() - expected):
        raise ScheduleError(f"unknown field {', '.join(unknown)}")

    t_ms = step["t_ms"]
    if not _is_int(t_ms):
        raise ScheduleError(f"t_ms must be an integer, got {t_ms!r}")
    if previous_t_ms is None and t_ms != 0:
        raise ScheduleError(f"the first t_ms must be 0, got {t_ms}")
    if previous_t_ms is not None and t_ms <= previous_t_ms:
        raise ScheduleError(f"t_ms must increase, got {t_ms} after {previous_t_ms}")

    _require_number("delay_ms", step["delay_ms"], 0, MAX_DELAY_MS)
    if not _is_int(step["rate_kbit"]):
        raise ScheduleError(f"rate_kbit must be an integer, got {step['rate_kbit']!r}")
    _require_number("rate_kbit", step["rate_kbit"], 1, MAX_RATE_KBIT)
    if loss == "loss_pct":
        _require_number("loss_pct", step["loss_pct"], 0, 100)
    else:
        ge = step["ge_params"]
        if not isinstance(ge, dict) or ge.keys() != set(GE_KEYS):
            raise ScheduleError("ge_params must be an object with p, r, h and k")
        for key in GE_KEYS:
            _require_number(f"ge_params.{key}", ge[key], 0, 1)
    return step


def load_schedule(path: Path) -> list[dict]:
    """Read and check the whole schedule; blank lines are ignored."""
    try:
        lines = Path(path).read_text(encoding="utf-8").splitlines()
    except (OSError, UnicodeDecodeError) as exc:
        raise ScheduleError(f"cannot read schedule {path}: {exc}") from exc
    steps: list[dict] = []
    for number, line in enumerate(lines, start=1):
        if not line.strip():
            continue
        try:
            steps.append(_check_step(json.loads(line), steps[-1]["t_ms"] if steps else None))
        except ValueError as exc:
            raise ScheduleError(f"{path} line {number}: not JSON: {exc}") from exc
        except ScheduleError as exc:
            raise ScheduleError(f"{path} line {number}: {exc}") from exc
    if not steps:
        raise ScheduleError(f"{path}: the schedule has no steps")
    return steps


# --- tc arguments and readback ---------------------------------------------


def queue_bytes(rate_kbit: int) -> int:
    """Size of the queue in front of the rate, equal to the harness's."""
    packets = math.ceil(float(rate_kbit) * 1000 * BUFFER_FRACTION / (8 * PACKET_BYTES))
    return max(MIN_QUEUE_PKTS, packets) * FRAME_BYTES


def requested_link(step: dict) -> dict:
    """The link parameters of a step, including the derived queue."""
    link = {key: value for key, value in step.items() if key != "t_ms"}
    return {**link, "queue_bytes": queue_bytes(step["rate_kbit"])}


def _decimal(value: float) -> str:
    """Plain decimal text without the noise of binary fractions."""
    return f"{value:.8f}".rstrip("0").rstrip(".")


def netem_args(link: dict) -> list[str]:
    """Every netem clause, every time: a limit that is left out is reset to 1000."""
    if "ge_params" in link:
        ge = link["ge_params"]
        shares = (ge["p"], ge["r"], 1 - ge["h"], 1 - ge["k"])
        loss = ["gemodel", *(f"{_decimal(share * 100)}%" for share in shares)]
    else:
        loss = [f"{_decimal(link['loss_pct'])}%"]
    return [
        *("delay", f"{_decimal(link['delay_ms'])}ms"),
        *("loss", *loss),
        *("limit", str(DELAY_LINE_PKTS)),
    ]


def class_args(link: dict) -> list[str]:
    burst = str(BURST_BYTES)
    return ["rate", f"{link['rate_kbit']}kbit", "burst", burst, "cburst", burst]


def queue_args(link: dict) -> list[str]:
    return ["limit", str(link["queue_bytes"])]


def _tidy(value: float) -> float:
    return round(value, 9)


def parse_readback(qdiscs: str, classes: str) -> dict:
    """Convert ``tc -j qdisc show`` and ``tc class show`` into the schedule's units.

    tc reports seconds and fractions, and leaves out the loss when it is zero.
    It prints classes as text only, with -j as well.
    """
    options = {entry.get("kind"): entry.get("options", {}) for entry in json.loads(qdiscs)}
    if "netem" not in options:
        raise ValueError("no netem qdisc")
    rate = re.search(r"^class htb 10:1 .*?\brate (\d+)([KMG]?)bit\b", classes, re.MULTILINE)
    if rate is None:
        raise ValueError("no htb class")
    rate_bits = int(rate[1]) * 1000 ** " KMG".index(rate[2] or " ")
    queue = options.get("bfifo", {}).get("limit")
    options = options["netem"]
    link: dict[str, Any] = {
        "delay_ms": _tidy(options.get("delay", {}).get("delay", 0) * 1000),
        "rate_kbit": rate_bits // 1000 if rate_bits % 1000 == 0 else rate_bits / 1000,
    }
    if "loss-gemodel" in options:
        ge = options["loss-gemodel"]
        link["ge_params"] = {
            "p": ge["p"],
            "r": ge["r"],
            "h": _tidy(1 - ge["1-h"]),
            "k": _tidy(1 - ge["1-k"]),
        }
    else:
        link["loss_pct"] = _tidy(options.get("loss-random", {}).get("loss", 0) * 100)
    link["queue_bytes"] = queue
    return link


def _differs(wanted: float, got: float, tolerance: float) -> bool:
    return abs(got - wanted) > tolerance + 1e-9


def mismatches(requested: dict, applied: dict) -> list[str]:
    """Names of the fields whose readback is not what was asked for."""
    wrong = []
    if _differs(requested["delay_ms"], applied["delay_ms"], DELAY_TOLERANCE_MS):
        wrong.append("delay_ms")
    if applied["rate_kbit"] != requested["rate_kbit"]:
        wrong.append("rate_kbit")
    if "ge_params" in requested:
        want, got = requested["ge_params"], applied.get("ge_params")
        if got is None or any(_differs(want[key], got[key], GE_TOLERANCE) for key in GE_KEYS):
            wrong.append("ge_params")
    elif "loss_pct" not in applied or _differs(
        requested["loss_pct"], applied["loss_pct"], LOSS_TOLERANCE_PCT
    ):
        wrong.append("loss_pct")
    if applied["queue_bytes"] != requested["queue_bytes"]:
        wrong.append("queue_bytes")
    return wrong


def _reason(result: CompletedProcess) -> str:
    text = " ".join((result.stderr or result.stdout or "").split())
    return text or f"exit code {result.returncode}"


def percentile(values: Sequence[float], percent: float) -> float:
    """Percentile with linear interpolation between the closest ranks."""
    ordered = sorted(values)
    position = (len(ordered) - 1) * percent / 100
    below = math.floor(position)
    above = min(below + 1, len(ordered) - 1)
    return ordered[below] + (ordered[above] - ordered[below]) * (position - below)


# --- player ----------------------------------------------------------------


class Player:
    """Applies the steps through an injected command runner and clock."""

    def __init__(
        self,
        steps: list[dict],
        *,
        start_file: Path,
        run: Run,
        clock: Any,
        peer: str | None = None,
        interface: str | None = None,
    ) -> None:
        self._steps = steps
        self._start_file = Path(start_file)
        self._run = run
        self._clock = clock
        self._peer = peer
        self._interface = interface
        self._stopped = False
        self._add_tried = False
        self._qdisc_added = False
        self._late_ns: list[int] = []
        self._failed = 0
        self._overdue = 0
        self._in_place: dict | None = None

    def stop(self) -> None:
        """Ask the player to stop; safe to call from a signal handler."""
        self._stopped = True

    def run(self, log: TextIO) -> int:
        """Play the schedule until stopped and return the exit code."""
        self._log = log
        code = 0
        try:
            try:
                self._play()
            except PlayerError as exc:
                print(f"rl-trace-player: {exc}", file=sys.stderr)
                code = 1
            self._write(self._summary())
        finally:
            if self._add_tried:
                result = self._tc("qdisc", "del", "root")
                if result.returncode != 0 and self._qdisc_added:
                    print(f"rl-trace-player: qdisc not removed: {_reason(result)}", file=sys.stderr)
                    code = 1
        return 1 if self._failed else code

    def _play(self) -> None:
        t_zero_ns = self._wait_for_start()
        if t_zero_ns is None:
            return
        if self._interface is None:
            self._interface = self._find_interface()
        setup_error = self._start_warm_up()
        dues = [t_zero_ns + step["t_ms"] * NS_PER_MS for step in self._steps]
        for index, due_ns in enumerate(dues):
            if not self._sleep_until(due_ns):
                now_ns = self._clock.now_ns()
                self._overdue = sum(now_ns - due > LATE_LIMIT_NS for due in dues[index:])
                return
            next_due_ns = dues[index + 1] if index + 1 < len(dues) else None
            self._apply(index, due_ns, next_due_ns, setup_error if index == 0 else None)
        while not self._stopped:
            self._clock.sleep(MAX_SLEEP_S)

    def _wait_for_start(self) -> int | None:
        """Poll for the start time; None when stopped first."""
        while not self._stopped:
            try:
                start = json.loads(self._start_file.read_text(encoding="utf-8"))
            except (FileNotFoundError, ValueError):  # not there yet, or half written
                self._clock.sleep(START_POLL_S)
                continue
            except OSError as exc:
                raise PlayerError(f"cannot read the start file: {exc}") from exc
            t_zero_ns = start.get("t_zero_ns") if isinstance(start, dict) else None
            if not _is_int(t_zero_ns):
                raise PlayerError(f"{self._start_file}: t_zero_ns must be an integer")
            return t_zero_ns
        return None

    def _find_interface(self) -> str:
        """The interface that routes to the peer, never an assumed name."""
        hosts = self._run(["getent", "hosts", self._peer])
        if hosts.returncode != 0 or not hosts.stdout.split():
            raise PlayerError(f"could not resolve {self._peer}: {_reason(hosts)}")
        address = hosts.stdout.split()[0]
        route = self._run(["ip", "-o", "route", "get", address])
        _, found, rest = f" {route.stdout} ".partition(" dev ")
        if route.returncode != 0 or not found or not rest.split():
            raise PlayerError(f"could not find the interface for {address}: {_reason(route)}")
        return rest.split()[0]

    def _tc(self, kind: str, verb: str, *args: str) -> CompletedProcess:
        return self._run(["tc", kind, verb, "dev", self._interface, *args])

    def _tc_all(self, commands: Sequence[tuple[str, ...]]) -> str | None:
        """Run the commands until one fails, and say which one and why."""
        for command in commands:
            result = self._tc(*command)
            if result.returncode != 0:
                return f"tc {command[0]} {command[1]}: {_reason(result)}"
        return None

    def _start_warm_up(self) -> str | None:
        """Build the link of step 0 from nothing and return what went wrong, if anything.

        The delete usually fails because there is nothing to delete. If it
        fails for another reason the add fails as well and reports it. An add
        that timed out may still have worked, so the qdisc is removed at the end
        however this one ended.
        """
        self._tc("qdisc", "del", "root")
        self._add_tried = True
        requested = requested_link(self._steps[0])
        error = self._tc_all([("qdisc", "add", *NETEM, *netem_args(requested))])
        self._qdisc_added = error is None
        error = error or self._tc_all(
            [
                ("qdisc", "add", *SHAPER),
                ("class", "add", *SHAPER_CLASS, *class_args(requested)),
                ("qdisc", "add", *QUEUE, *queue_args(requested)),
            ]
        )
        self._in_place = None if error else requested
        return f"warm-up: {error}" if error else None

    def _changes(self, link: dict) -> list[tuple[str, ...]]:
        """The commands that turn the link in place into this one."""
        old = self._in_place
        commands: list[tuple[str, ...]] = []
        # Sending bursty loss again would end the burst it is in.
        if old is None or "ge_params" not in link or netem_args(link) != netem_args(old):
            commands.append(("qdisc", "change", *NETEM, *netem_args(link)))
        if old is None or class_args(link) != class_args(old):
            commands.append(("class", "change", *SHAPER_CLASS, *class_args(link)))
        if old is None or queue_args(link) != queue_args(old):
            commands.append(("qdisc", "change", *QUEUE, *queue_args(link)))
        return commands

    def _sleep_until(self, due_ns: int) -> bool:
        """Sleep in short chunks, reading the clock each time; False when stopped."""
        while not self._stopped:
            remaining_ns = due_ns - self._clock.now_ns()
            if remaining_ns <= 0:
                return True
            self._clock.sleep(min(remaining_ns / 1e9, MAX_SLEEP_S))
        return False

    def _apply(
        self, index: int, due_ns: int, next_due_ns: int | None, setup_error: str | None
    ) -> None:
        requested = requested_link(self._steps[index])
        change_error = self._tc_all(self._changes(requested))
        applied_ns = self._clock.now_ns()

        applied = None
        errors = [setup_error] if setup_error else []
        if change_error:
            self._in_place = None  # some of it, or a call that timed out, may have worked
            errors.append(change_error)
        else:
            self._in_place = requested
            self._late_ns.append(applied_ns - due_ns)
            if next_due_ns is None or applied_ns + READBACK_MARGIN_NS < next_due_ns:
                applied, error = self._read_back(requested)
                if error:
                    self._in_place = None
                    errors.append(error)
        if errors:
            self._failed += 1
        self._write(
            {
                "step": index,
                "t_ms": self._steps[index]["t_ms"],
                "due_ns": due_ns,
                "applied_ns": applied_ns,
                "late_ms": (applied_ns - due_ns) / NS_PER_MS,
                "requested": requested,
                "applied": applied,
                "ok": not errors,
                "error": "; ".join(errors) or None,
            }
        )

    def _read_back(self, requested: dict) -> tuple[dict | None, str | None]:
        shown = []
        for what in (["-j", "qdisc"], ["class"]):
            result = self._run(["tc", *what, "show", "dev", self._interface])
            if result.returncode != 0:
                return None, f"readback: {_reason(result)}"
            shown.append(result.stdout)
        try:
            applied = parse_readback(*shown)
        except (ValueError, KeyError, TypeError, AttributeError) as exc:
            return None, f"readback: unexpected tc output: {exc!r}"
        wrong = mismatches(requested, applied)
        return applied, f"readback does not match: {', '.join(wrong)}" if wrong else None

    def _summary(self) -> dict:
        """Steps that never came due are in steps_total and nowhere else."""
        applied = len(self._late_ns)
        late = sum(ns > LATE_LIMIT_NS for ns in self._late_ns) + self._overdue
        p95 = percentile(self._late_ns, 95) / NS_PER_MS if applied else None
        on_time = late * 100 <= MAX_LATE_PERCENT * (applied + self._overdue)
        return {
            "summary": True,
            "steps_total": len(self._steps),
            "steps_applied": applied,
            "late_over_50ms": late,
            "overdue": self._overdue,
            "late_p95_ms": p95,
            "failed": self._failed,
            "player_ok": applied > 0 and self._failed == 0 and on_time,
        }

    def _write(self, record: dict) -> None:
        self._log.write(json.dumps(record) + "\n")
        self._log.flush()


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        prog="rl-trace-player",
        description="Replay a link schedule on this network namespace with tc netem.",
    )
    parser.add_argument("schedule", metavar="SCHEDULE", type=Path, help="schedule.jsonl to replay")
    parser.add_argument(
        "--start-file",
        required=True,
        type=Path,
        metavar="FILE",
        help='JSON file to wait for: {"t_zero_ns": wall-clock ns of step 0}',
    )
    parser.add_argument(
        "--log", required=True, type=Path, metavar="FILE", help="log to write, one JSON line a step"
    )
    target = parser.add_mutually_exclusive_group(required=True)
    target.add_argument(
        "--peer",
        metavar="NAME",
        help="impair the interface that routes to NAME; with two radios use that radio's "
        "name, such as base-radio900, because plain base can be either",
    )
    target.add_argument("--interface", metavar="IF", help="impair this interface")
    return parser


def main(argv: Sequence[str] | None = None, *, run: Run = run_command, clock: Any = None) -> int:
    player: Player | None = None
    stop_asked = False

    def stop(_number: int, _frame: Any) -> None:
        nonlocal stop_asked
        stop_asked = True
        if player is not None:
            player.stop()

    # Before anything slow: as process 1 in a container, a program without a
    # handler ignores SIGTERM and is killed when Docker loses patience.
    for number in (signal.SIGTERM, signal.SIGINT):
        signal.signal(number, stop)
    args = build_parser().parse_args(argv)
    try:
        steps = load_schedule(args.schedule)
        player = Player(
            steps,
            start_file=args.start_file,
            run=run,
            clock=clock or SystemClock(),
            peer=args.peer,
            interface=args.interface,
        )
        if stop_asked:
            player.stop()
        with args.log.open("w", encoding="utf-8") as log:
            return player.run(log)
    except ScheduleError as exc:
        print(f"rl-trace-player: {exc}", file=sys.stderr)
        return 2
    except OSError as exc:
        print(f"rl-trace-player: {exc}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    sys.exit(main())
