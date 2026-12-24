"""netem impairment backend: build, apply and verify ``tc netem`` conditions.

The module is split so the interesting logic is pure and unit-testable:

- ``build_netem_args(params)`` renders a :class:`ConditionParams` into the
  arguments that follow ``netem`` in a ``tc qdisc`` command.
- ``build_queue_args(params)`` renders the rate limit and the queue in front of
  it, a ``tbf`` below netem.
- ``parse_readback(tc_json)`` normalises the JSON from ``tc -j qdisc show``
  into the same units the condition is expressed in.
- ``readback_matches(params, readback)`` is the single implementation of
  "does this readback match the requested condition"; the
  analysis imports it for ``readback_ok``.
- ``NetemBackend`` runs the commands in both containers through an injected
  ``ContainerExec`` callable, resolves each side's radio interface with
  ``ip -o route get <peer-ip>`` and raises :class:`ImpairError` on any
  readback mismatch.

Why the rate is not netem's own: netem's ``limit`` counts packets, and among them
those that only wait out their delay. A limit of 10 with 300 ms of delay passes
33 packets a second, so a link with 90 % of its capacity free lost most of them.
``tbf`` counts only bytes that wait for the link. An explicit ``limit_pkts``
still means netem's own rate and limit.

Units follow what ``tc -j`` was recorded printing (see the test fixtures):

- delay and jitter are reported in **seconds** by ``tc``;
- rate is reported in **bytes per second**;
- loss is reported as a **fraction**.

Every rate in this module is in kbit/s and the builder emits only ``kbit``
(``kbps`` in tc means kilobytes per second and is never emitted). Rates are
applied per direction, so a condition of "delay 100, loss 5" means 100 ms and
5% independently on each side's egress.
"""

from __future__ import annotations

import json
import math
from collections.abc import Callable, Sequence
from subprocess import CompletedProcess

from rover_link_harness.impair.base import ImpairError
from rover_link_harness.schemas import ConditionParams, ProbeResult, Readback

ContainerExec = Callable[[str, Sequence[str]], CompletedProcess]

SIDES: tuple[str, ...] = ("rover", "base")
PEER: dict[str, str] = {"rover": "base", "base": "rover"}

MSS_BYTES = 1500
FRAME_BYTES = 1514  # with its Ethernet header, as the kernel counts it
BUFFER_FRACTION = 0.1
MIN_LIMIT_PKTS = 10
# The smallest burst that lets a full packet pass keeps the rate steady.
BURST_BYTES = 1600
# Room for every packet under way; netem's default of 1000 is one more limit.
DELAY_LINE_PKTS = 10_000
QUEUE_TOLERANCE_BYTES = 16

DELAY_TOLERANCE_MS = 0.5
LOSS_TOLERANCE = 0.001
RATE_TOLERANCE_KBIT = 1e-6
GE_TOLERANCE = 0.001

_NO_QDISC_MARKERS = (
    "no such file or directory",
    "cannot delete qdisc with handle of zero",
    "invalid handle",
)


def default_limit(rate_kbit: int | float | None) -> int | None:
    """Length of the queue in full-size packets: about 100 ms, at least 10.

    Returns ``None`` when there is no rate, because then nothing queues.
    """
    if not rate_kbit:
        return None
    packets = math.ceil(float(rate_kbit) * 1000 * BUFFER_FRACTION / (8 * MSS_BYTES))
    return max(MIN_LIMIT_PKTS, packets)


def queue_bytes(rate_kbit: int | float) -> int:
    """Size of the queue in front of a rate limit."""
    return (default_limit(rate_kbit) or MIN_LIMIT_PKTS) * FRAME_BYTES


def has_byte_queue(params: ConditionParams) -> bool:
    return bool(params.rate_kbit) and params.limit_pkts is None


def build_queue_args(params: ConditionParams) -> list[str] | None:
    """Render the ``tbf`` below netem, or None when the condition needs none."""
    if not has_byte_queue(params):
        return None
    rate = int(params.rate_kbit)
    limit = queue_bytes(rate)
    return ["tbf", "rate", f"{rate}kbit", "burst", str(BURST_BYTES), "limit", str(limit)]


def qdisc_commands(
    interface: str, params: ConditionParams, *, verb: str = "add", handle: str = "1:"
) -> list[list[str]]:
    """The ``tc`` commands that put a condition on an interface, in order."""
    root = ["tc", "qdisc", verb, "dev", interface, "root", "handle", handle]
    commands = [[*root, "netem", *build_netem_args(params)]]
    queue = build_queue_args(params)
    if queue is not None:
        below = ["parent", f"{handle}1", "handle", "10:"]
        commands.append(["tc", "qdisc", "add", "dev", interface, *below, *queue])
    return commands


def _number(value: float) -> str:
    return f"{value:g}"


def _percent(fraction: float) -> str:
    """A probability as tc wants it: a bare number would be read as a percentage."""
    return f"{_number(fraction * 100)}%"


def build_netem_args(params: ConditionParams) -> list[str]:
    """Render the arguments after ``netem`` for ``tc qdisc``.

    The order is fixed: ``delay <d>ms [<j>ms distribution normal]
    loss <p>% | loss gemodel <p>% <r>% <1-h>% <1-k>% [rate <r>kbit] [limit <n>]``.
    The rate is only here when the condition asks for a limit in packets.
    """
    args = ["delay", f"{params.delay_ms}ms"]
    if params.jitter_ms:
        args += [f"{params.jitter_ms}ms", "distribution", "normal"]
    if params.loss_model == "gemodel":
        ge = params.ge
        if ge is None:
            raise ImpairError("gemodel loss requires ge parameters (p, r, h, k)")
        args += [
            "loss",
            "gemodel",
            _percent(ge.p),
            _percent(ge.r),
            _percent(1 - ge.h),
            _percent(1 - ge.k),
        ]
    else:
        args += ["loss", f"{_number(params.loss_pct)}%"]
    if has_byte_queue(params):
        return [*args, "limit", str(DELAY_LINE_PKTS)]
    if params.rate_kbit:
        args += ["rate", f"{int(params.rate_kbit)}kbit"]
    if params.limit_pkts is not None:
        args += ["limit", str(int(params.limit_pkts))]
    return args


def parse_interface(ip_route_output: str) -> str | None:
    """Extract the interface from ``ip -o route get <ip>`` output."""
    fields = ip_route_output.split()
    try:
        index = fields.index("dev")
    except ValueError:
        return None
    if index + 1 >= len(fields):
        return None
    return fields[index + 1]


def parse_readback(tc_json: list | dict) -> dict:
    """Normalise ``tc -j qdisc show`` output into condition units.

    Accepts the raw JSON list or an already-normalised dict (returned as is).
    A missing or non-netem root qdisc yields ``present: False``.
    """
    if isinstance(tc_json, dict):
        return tc_json
    entry = None
    for candidate in tc_json:
        if isinstance(candidate, dict) and candidate.get("kind") == "netem":
            entry = candidate
            break
    parsed: dict = {
        "present": entry is not None,
        "kind": entry.get("kind") if entry else None,
        "delay_ms": 0.0,
        "jitter_ms": 0.0,
        "loss_model": "bernoulli",
        "loss_pct": 0.0,
        "ge": None,
        "rate_kbit": None,
        "limit_pkts": None,
        "queue_bytes": None,
    }
    if entry is None:
        return parsed

    options = entry.get("options") or {}
    delay = options.get("delay") or {}
    parsed["delay_ms"] = float(delay.get("delay", 0.0)) * 1000.0
    parsed["jitter_ms"] = float(delay.get("jitter", 0.0)) * 1000.0

    loss_random = options.get("loss-random")
    loss_gemodel = options.get("loss-gemodel")
    if loss_gemodel is not None:
        parsed["loss_model"] = "gemodel"
        parsed["ge"] = {
            "p": float(loss_gemodel.get("p", 0.0)),
            "r": float(loss_gemodel.get("r", 0.0)),
            "h": 1.0 - float(loss_gemodel.get("1-h", 1.0)),
            "k": 1.0 - float(loss_gemodel.get("1-k", 1.0)),
        }
    elif loss_random is not None:
        parsed["loss_pct"] = float(loss_random.get("loss", 0.0)) * 100.0

    rate = options.get("rate")
    if rate is not None and float(rate.get("rate", 0.0)) > 0:
        parsed["rate_kbit"] = float(rate["rate"]) * 8.0 / 1000.0

    limit = options.get("limit")
    if limit is not None:
        parsed["limit_pkts"] = int(limit)

    for queue in tc_json:
        if isinstance(queue, dict) and queue.get("kind") == "tbf":
            shown = queue["options"]
            # tc shows the limit as the time the queue takes to drain, in us.
            waiting = float(shown["lat"]) / 1e6 * float(shown["rate"])
            parsed["rate_kbit"] = float(shown["rate"]) * 8.0 / 1000.0
            parsed["queue_bytes"] = round(waiting + float(shown["burst"]))
    return parsed


def readback_matches(params: ConditionParams, readback: list | dict) -> bool:
    """True when a parsed ``tc -j`` readback matches the requested condition.

    Tolerances: delay and jitter within ±0.5 ms, Bernoulli loss
    within ±0.001, rates exact after unit conversion, GE parameters within
    ±0.001. For gemodel conditions the average ``loss_pct`` is not compared;
    the model parameters are. When no rate is requested, a rate clause in the
    readback is a mismatch. With a rate, the queue has to be the one in bytes, or
    netem's own when the request has a ``limit_pkts``: cells that were measured
    with netem's default limit do not match, because it dropped packets that the
    condition does not ask for.
    """
    data = parse_readback(readback)
    if not data.get("present"):
        return False
    if abs(float(data.get("delay_ms", 0.0)) - params.delay_ms) > DELAY_TOLERANCE_MS:
        return False
    if abs(float(data.get("jitter_ms", 0.0)) - params.jitter_ms) > DELAY_TOLERANCE_MS:
        return False

    if params.loss_model == "gemodel":
        if data.get("loss_model") != "gemodel" or not data.get("ge"):
            return False
        ge = data["ge"]
        if params.ge is None:
            return False
        for key in ("p", "r", "h", "k"):
            if abs(float(ge[key]) - float(getattr(params.ge, key))) > GE_TOLERANCE:
                return False
    else:
        if data.get("loss_model") != "bernoulli":
            return False
        if abs(float(data.get("loss_pct", 0.0)) - params.loss_pct) > LOSS_TOLERANCE:
            return False

    readback_rate = data.get("rate_kbit")
    if params.rate_kbit:
        if readback_rate is None:
            return False
        if abs(float(readback_rate) - float(params.rate_kbit)) > RATE_TOLERANCE_KBIT:
            return False
    elif readback_rate:
        return False

    shown_queue = data.get("queue_bytes")
    if has_byte_queue(params):
        if shown_queue is None:
            return False
        return abs(shown_queue - queue_bytes(params.rate_kbit)) <= QUEUE_TOLERANCE_BYTES
    if shown_queue is not None:
        return False
    return params.limit_pkts is None or data.get("limit_pkts") == int(params.limit_pkts)


def _one_line(text: str) -> str:
    return " ".join(text.split())


class NetemBackend:
    """``ImpairBackend`` that applies ``tc netem`` inside both containers.

    ``exec_in(side, argv)`` must run ``argv`` in the named side's container
    and return a :class:`subprocess.CompletedProcess`. The backend never
    assumes an interface name: each side's radio interface is resolved from
    ``getent hosts <peer>`` followed by ``ip -o route get <peer-ip>``.

    ``apply`` deletes the root qdisc before adding the new one. ``tc qdisc
    replace`` on an existing netem qdisc keeps every clause the new command
    omits, so replacing a capped condition with an uncapped one left the old
    ``rate`` (and its derived ``limit``) in place. A delete followed by an
    ``add`` gives the new condition exactly the requested clauses, and the
    readback below proves it.
    """

    name = "netem"

    def __init__(self, exec_in: ContainerExec, sides: Sequence[str] = SIDES) -> None:
        self._exec_in = exec_in
        self._sides = tuple(sides)
        self._interfaces: dict[str, str] = {}

    def _run(self, side: str, argv: Sequence[str]) -> CompletedProcess:
        result = self._exec_in(side, list(argv))
        if result.returncode != 0:
            reason = _one_line(result.stderr or result.stdout)
            raise ImpairError(f"{side}: {' '.join(argv)} failed: {reason}")
        return result

    def interface(self, side: str) -> str:
        """Resolve and cache the radio interface of one side."""
        cached = self._interfaces.get(side)
        if cached:
            return cached
        peer = PEER.get(side, side)
        hosts = self._run(side, ["getent", "hosts", peer])
        fields = hosts.stdout.split()
        if not fields:
            raise ImpairError(f"{side}: could not resolve {peer}")
        peer_ip = fields[0]
        route = self._run(side, ["ip", "-o", "route", "get", peer_ip])
        interface = parse_interface(route.stdout)
        if interface is None:
            raise ImpairError(f"{side}: could not find the interface for {peer_ip}")
        self._interfaces[side] = interface
        return interface

    def probe(self) -> ProbeResult:
        """Try a minimal netem qdisc on each side and remove it again."""
        for side in self._sides:
            try:
                interface = self.interface(side)
                self._run(
                    side,
                    ["tc", "qdisc", "add", "dev", interface, "root", "netem", "delay", "1ms"],
                )
            except ImpairError as exc:
                return ProbeResult(available=False, detail=str(exc))
            self._exec_in(side, ["tc", "qdisc", "del", "dev", interface, "root"])
        return ProbeResult(available=True, detail="qdisc netem accepted on both sides")

    def _delete_root_qdisc(self, side: str, interface: str) -> None:
        """Remove the root qdisc when one exists; a bare interface is fine."""
        result = self._exec_in(side, ["tc", "qdisc", "del", "dev", interface, "root"])
        if result.returncode == 0:
            return
        reason = (result.stderr or result.stdout).lower()
        if any(marker in reason for marker in _NO_QDISC_MARKERS):
            return
        raise ImpairError(
            f"{side}: tc qdisc del failed: {_one_line(result.stderr or result.stdout)}"
        )

    def apply(self, cond: ConditionParams) -> Readback:
        """Apply the condition to both radio egress paths and verify readback."""
        interfaces = {side: self.interface(side) for side in self._sides}
        for side in self._sides:
            # replace/change keep clauses the new specification omits, so the
            # qdisc is rebuilt from scratch for every condition.
            self._delete_root_qdisc(side, interfaces[side])
            for command in qdisc_commands(interfaces[side], cond):
                self._run(side, command)
        return self.verify(cond)

    def verify(self, cond: ConditionParams) -> Readback:
        """Read both sides back; raise unless they match the condition."""
        interfaces = {side: self.interface(side) for side in self._sides}
        readback: dict[str, list] = {}
        for side in self._sides:
            result = self._run(side, ["tc", "-j", "qdisc", "show", "dev", interfaces[side]])
            try:
                raw = json.loads(result.stdout)
            except json.JSONDecodeError as exc:
                raise ImpairError(f"{side}: tc -j output is not JSON: {exc}") from exc
            if not readback_matches(cond, raw):
                raise ImpairError(
                    f"{side}: netem readback does not match the condition: "
                    f"{json.dumps(parse_readback(raw), sort_keys=True)}"
                )
            readback[side] = raw
        return Readback(rover=readback["rover"], base=readback["base"], ok=True)

    def clear(self) -> None:
        """Remove the root qdisc on both sides; a missing qdisc is fine."""
        for side in self._sides:
            self._delete_root_qdisc(side, self.interface(side))
