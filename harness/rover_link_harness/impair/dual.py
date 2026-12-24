"""netem on a stack with two radios: every radio has an impairment of its own.

``apply`` sets both radios on both sides, so four interfaces, and checks each of
them. ``change`` alters one radio while a cell is being measured.

A change replaces the queue under a new handle. Deleting the old queue first, as
:class:`~rover_link_harness.impair.netem.NetemBackend` does between cells, leaves
the link unimpaired for a moment, and a blackout would let traffic through. And
``tc qdisc replace`` under the same handle keeps every clause the new command
leaves out. Both were seen with the real ``tc``.
"""

from __future__ import annotations

import json
from collections.abc import Callable, Mapping, Sequence
from subprocess import CompletedProcess

from rover_link_harness.impair.base import ImpairError
from rover_link_harness.impair.netem import (
    SIDES,
    ContainerExec,
    delete_root_qdisc,
    parse_readback,
    qdisc_commands,
    readback_matches,
)
from rover_link_harness.schemas import ConditionParams, Readback

RADIOS: tuple[str, ...] = ("radio900", "radio24")
HANDLES = ("1:", "2:")

Link = tuple[str, str]  # side, radio


def has_two_radios(exec_in: ContainerExec) -> bool:
    """Whether the running stack has two radios: then a side has an address on each."""
    addresses = set()
    for radio in RADIOS:
        result = exec_in("rover", ["getent", "hosts", f"base-{radio}"])
        addresses.add(result.stdout.split()[0] if result.returncode == 0 else None)
    return None not in addresses and len(addresses) == len(RADIOS)


class DualNetemBackend:
    """Impairs the interfaces of both radios, on both sides.

    ``interfaces(side)`` returns the interface of each radio on that side.
    """

    name = "netem"

    def __init__(
        self,
        exec_in: ContainerExec,
        interfaces: Callable[[str], Mapping[str, str]],
        sides: Sequence[str] = SIDES,
    ) -> None:
        self._exec_in = exec_in
        self._find = interfaces
        self._sides = tuple(sides)
        self._found: dict[Link, str] = {}
        self._handles: dict[Link, str] = {}

    def _run(self, link: Link, argv: Sequence[str]) -> CompletedProcess:
        result = self._exec_in(link[0], list(argv))
        if result.returncode != 0:
            reason = " ".join((result.stderr or result.stdout).split())
            raise ImpairError(f"{' '.join(link)}: {' '.join(argv)} failed: {reason}")
        return result

    def interfaces(self) -> dict[Link, str]:
        """The interface of every radio on every side, looked up once."""
        if not self._found:
            found: dict[Link, str] = {}
            for side in self._sides:
                names = self._find(side)
                missing = [radio for radio in RADIOS if not names.get(radio)]
                if missing:
                    raise ImpairError(f"{side}: no interface for {', '.join(missing)}")
                if len({names[radio] for radio in RADIOS}) != len(RADIOS):
                    raise ImpairError(f"{side}: both radios have the interface {names[RADIOS[0]]}")
                found |= {(side, radio): names[radio] for radio in RADIOS}
            self._found = found
        return self._found

    def _check(self, link: Link, params: ConditionParams) -> list:
        interface = self.interfaces()[link]
        result = self._run(link, ["tc", "-j", "qdisc", "show", "dev", interface])
        try:
            raw = json.loads(result.stdout)
        except json.JSONDecodeError as exc:
            raise ImpairError(f"{' '.join(link)}: tc -j output is not JSON: {exc}") from exc
        if not readback_matches(params, raw):
            raise ImpairError(
                f"{' '.join(link)}: netem readback does not match the condition: "
                f"{json.dumps(parse_readback(raw), sort_keys=True)}"
            )
        return raw

    def _replace(self, link: Link, params: ConditionParams) -> None:
        old = self._handles.get(link)
        handle = HANDLES[1] if old == HANDLES[0] else HANDLES[0]
        # Another handle makes a new qdisc: under the old one, clauses that the new
        # condition leaves out, and the queue below it, would stay.
        for command in qdisc_commands(
            self.interfaces()[link], params, verb="replace", handle=handle
        ):
            self._run(link, command)
        self._handles[link] = handle

    def apply(self, networks: Mapping[str, ConditionParams]) -> Readback:
        """Set the impairment of both radios on both sides, and read all four back."""
        if set(networks) != set(RADIOS):
            raise ImpairError(f"both radios need an impairment, got {sorted(networks)}")
        for link, interface in self.interfaces().items():
            # Whatever is there may have been left by another process, under any handle.
            delete_root_qdisc(self._exec_in, link[0], interface)
            self._handles.pop(link, None)
            self._replace(link, networks[link[1]])
        readback: dict[str, dict[str, list]] = {side: {} for side in self._sides}
        for side, radio in self.interfaces():
            readback[side][radio] = self._check((side, radio), networks[radio])
        return Readback(rover=readback["rover"], base=readback["base"], ok=True)

    def change(self, radio: str, params: ConditionParams) -> None:
        """Give one radio another impairment without a moment in between."""
        links = [link for link in self.interfaces() if link[1] == radio]
        # Both sides first, then the checks, so that they change close together.
        for link in links:
            self._replace(link, params)
        for link in links:
            self._check(link, params)

    def clear(self) -> None:
        """Remove every impairment; an interface without one is fine."""
        for (side, _), interface in self.interfaces().items():
            delete_root_qdisc(self._exec_in, side, interface)
        self._handles.clear()
