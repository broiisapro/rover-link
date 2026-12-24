"""Apply and clear impairment conditions on the running stack.

``apply`` builds a :class:`ConditionParams` from the CLI options, applies it
through the netem backend on **both** radio egress paths (per-direction
semantics: "delay 100, loss 5" means both independently on each side) and
prints the applied parameters. ``clear`` removes the root qdisc on both
sides. The backend defaults to :class:`NetemBackend` over the canonical
compose invocation and can be injected by tests.

On a stack with two radios ``clear`` cleans both of them. ``apply`` refuses to
run there, because one condition cannot say which radio it is for; sweep files
can, with ``networks``.
"""

from __future__ import annotations

from collections.abc import Sequence
from pathlib import Path

from rover_link_harness.compose import SIDES, Compose, Run, run_command
from rover_link_harness.impair.base import ImpairBackend
from rover_link_harness.impair.dual import DualNetemBackend, has_two_radios
from rover_link_harness.impair.netem import NetemBackend, has_byte_queue, queue_bytes
from rover_link_harness.schemas import ConditionParams, GEParams

GE_OPTION_KEYS = ("ge_p", "ge_r", "ge_h", "ge_k")


def params_from_options(options: dict) -> ConditionParams:
    """Build and validate condition parameters from subcommand options."""
    loss = float(options.get("loss", 0.0))
    delay = int(options.get("delay", 0))
    jitter = int(options.get("jitter", 0))
    rate = int(options.get("rate", 0))
    model = str(options.get("loss_model", "bernoulli"))
    limit = options.get("limit")

    if model not in ("bernoulli", "gemodel"):
        raise ValueError(f"unknown loss model: {model!r}")
    if not 0.0 <= loss <= 100.0:
        raise ValueError(f"loss must be within 0..100 percent, got {loss}")
    if delay < 0 or jitter < 0:
        raise ValueError("delay and jitter must not be negative")
    if rate < 0:
        raise ValueError("rate must not be negative")
    if limit is not None and int(limit) <= 0:
        raise ValueError("limit must be a positive packet count")

    ge = None
    if model == "gemodel":
        values = [options.get(key) for key in GE_OPTION_KEYS]
        if any(value is None for value in values):
            raise ValueError("gemodel loss requires --ge-p, --ge-r, --ge-h and --ge-k")
        ge = GEParams(
            p=float(values[0]),
            r=float(values[1]),
            h=float(values[2]),
            k=float(values[3]),
        )
    return ConditionParams(
        loss_pct=loss,
        loss_model=model,
        ge=ge,
        delay_ms=delay,
        jitter_ms=jitter,
        rate_kbit=rate or None,
        limit_pkts=int(limit) if limit is not None else None,
    )


def describe(params: ConditionParams) -> str:
    """Human-readable one-line rendering of a condition."""
    parts = [f"delay={params.delay_ms}ms"]
    if params.jitter_ms:
        parts.append(f"jitter={params.jitter_ms}ms")
    if params.loss_model == "gemodel":
        ge = params.ge
        parts.append(f"loss=gemodel(p={ge.p},r={ge.r},h={ge.h},k={ge.k})")
    else:
        parts.append(f"loss={params.loss_pct:g}%")
    if params.rate_kbit:
        parts.append(f"rate={int(params.rate_kbit)}kbit")
    if has_byte_queue(params):
        parts.append(f"queue={queue_bytes(params.rate_kbit)}B")
    elif params.limit_pkts is not None:
        parts.append(f"limit={int(params.limit_pkts)}")
    return " ".join(parts)


def _interfaces(backend: ImpairBackend, sides: Sequence[str] = SIDES) -> str:
    resolver = getattr(backend, "interface", None)
    if resolver is None:
        return ""
    return " ".join(f"{side}={resolver(side)}" for side in sides)


def main(
    *,
    action: str,
    run: Run = run_command,
    repo_root: Path | str | None = None,
    backend: ImpairBackend | None = None,
    env: dict[str, str] | None = None,
    **options: object,
) -> int:
    if backend is None:
        compose = Compose(run=run, repo_root=repo_root, env=env)
        backend = NetemBackend(compose.exec_in)
        if has_two_radios(compose.exec_in):
            if action == "apply":
                raise ValueError("this stack has two radios: use a sweep file with 'networks'")
            if action == "clear":
                DualNetemBackend(compose.exec_in, compose.radio_interfaces).clear()
                print("CLEARED: root qdisc removed on radio900 and radio24, on both sides")
                return 0

    if action == "apply":
        params = params_from_options(dict(options))
        backend.apply(params)
        interfaces = _interfaces(backend)
        suffix = f" ({interfaces})" if interfaces else ""
        print(f"APPLIED: {describe(params)}{suffix}")
        return 0
    if action == "clear":
        backend.clear()
        print("CLEARED: root qdisc removed on both radio interfaces")
        return 0
    raise ValueError(f"unknown conditions action: {action!r}")
