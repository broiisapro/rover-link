from typing import Protocol, runtime_checkable

from rover_link_harness.schemas import ConditionParams, ProbeResult, Readback


class ImpairError(Exception):
    """Raised when an impairment backend cannot apply or read back a condition."""


@runtime_checkable
class ImpairBackend(Protocol):
    name: str

    def probe(self) -> ProbeResult: ...

    def apply(self, cond: ConditionParams) -> Readback: ...

    def clear(self) -> None: ...
