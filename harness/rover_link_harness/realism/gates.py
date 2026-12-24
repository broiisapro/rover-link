"""Gates for sweeps over traces and scenarios.

``rover-link gate`` comes here when the gates file says ``kind: realism``. The
single checks are those of ``rover_link_harness.gates``, on the rows of
``summary_realism.csv``. What is new is a check over many traces: see the top of
``configs/gates/phase4.yaml``.
"""

from __future__ import annotations

import math
from collections.abc import Sequence
from pathlib import Path
from typing import Annotated, Any, Literal

import yaml
from pydantic import BaseModel, ConfigDict, Field, model_validator

from rover_link_harness.gates import evaluate_check
from rover_link_harness.realism.analysis import RealismRow, load
from rover_link_harness.realism.sweep import Planned, read_plan


class _Strict(BaseModel):
    model_config = ConfigDict(extra="forbid", frozen=True)


class ShareBelow(_Strict):
    column: str
    profile: str
    other_profile: str
    share: Annotated[float, Field(gt=0, le=1)]


class AtLeast(_Strict):
    column: str
    value: float


class Check(_Strict):
    scope: Literal["every_row"]
    profile: str | None = None
    column: str
    op: str
    value: Any


class Gate(_Strict):
    id: str
    title: str
    share_below: ShareBelow | None = None
    at_least: AtLeast | None = None
    checks: tuple[Check, ...] = ()
    complete: bool = False

    @model_validator(mode="after")
    def _known_columns(self) -> Gate:
        parts = [*self.checks, *filter(None, (self.share_below, self.at_least))]
        if self.share_below is None and not self.checks:
            raise ValueError(f"gate {self.id} checks nothing")
        for part in parts:
            if part.column not in RealismRow.model_fields:
                raise ValueError(f"gate {self.id}: no column {part.column!r}")
        return self


class Gates(_Strict):
    kind: Literal["realism"]
    range_kbit: tuple[int, int]
    gates: Annotated[tuple[Gate, ...], Field(min_length=1)]


def at_range(rows: Sequence[dict], range_kbit: tuple[int, int]) -> list[dict]:
    """Scenarios, and the traces that were rescaled to this range."""
    return [
        row
        for row in rows
        if row["mobility_mode"] == "scenario" or (row["min_kbit"], row["max_kbit"]) == range_kbit
    ]


def missing_runs(planned: Sequence[Planned], rows: Sequence[dict]) -> list[str]:
    """The planned runs without results."""
    there = {(row["condition_id"], row["profile"], row["rep"]) for row in rows}
    return [run.label() for run in planned if (run.condition_id, run.profile, run.rep) not in there]


def _share_below(rule: ShareBelow, rows: list[dict], planned: list[dict]) -> tuple[bool, str]:
    names = sorted({row["condition_id"] for row in [*rows, *planned]})
    if not names:
        return False, "no traces or scenarios at this range"
    check = rule.model_dump(exclude={"share"}) | {"op": "<"}
    worse = []
    for name in names:
        ok, detail = evaluate_check(check | {"condition": name}, rows, "median")
        if not ok:
            worse.append(detail)
    good = len(names) - len(worse)
    # In whole traces, so that 80 % of 15 is 12 and not a rounding question.
    needed = math.ceil(rule.share * len(names) - 1e-9)
    text = f"{rule.column} lower on {good} of {len(names)}, {needed} needed"
    return good >= needed, "; ".join([text, *worse])


def _evaluate(
    gate: Gate, rows: list[dict], range_kbit: tuple[int, int], planned: Sequence[Planned]
) -> tuple[bool, str]:
    details = []
    if gate.complete:
        missing = missing_runs(planned, rows)
        if missing:
            found = f"{len(missing)} of {len(planned)} planned runs are missing"
            return False, f"{found}: {', '.join(missing)}"
        details.append(f"all {len(planned)} planned runs are there")
    if gate.at_least is not None:
        totals = dict.fromkeys(sorted({run.profile for run in planned}), 0.0)
        for row in rows:
            totals[row["profile"]] = totals.get(row["profile"], 0) + row[gate.at_least.column]
        found = ", ".join(f"{profile}: {total:g}" for profile, total in totals.items())
        detail = f"{gate.at_least.column} ({found})"
        if not all(total >= gate.at_least.value for total in totals.values()):
            return False, f"{detail}, nothing to judge"
        details.append(detail)
    if gate.share_below is not None:
        ok, detail = _share_below(
            gate.share_below,
            at_range(rows, range_kbit),
            at_range([vars(run) for run in planned], range_kbit),
        )
        details.append(detail)
        if not ok:
            return False, "; ".join(details)
    for check in gate.checks:
        ok, detail = evaluate_check(check.model_dump(), rows, "median")
        details.append(detail)
        if not ok:
            return False, _failed(check, rows, detail)
    return True, "; ".join(details)


def _failed(check: Check, rows: list[dict], detail: str) -> str:
    """The harness names only the repetition; say which runs they were."""
    single = check.model_dump()
    runs = [
        f"{row['condition_id']} {row['profile']} rep{row['rep']:02d}"
        for row in rows
        if check.profile in (None, row["profile"])
        and not evaluate_check(single | {"profile": row["profile"]}, [row], "median")[0]
    ]
    return f"{detail} ({', '.join(runs)})" if runs else detail


def evaluate(config: Gates, rows: list[dict], planned: Sequence[Planned]) -> tuple[int, list[str]]:
    """Evaluate every gate and return the exit code and the output lines."""
    lines, passed = [], 0
    for gate in config.gates:
        ok, detail = _evaluate(gate, rows, config.range_kbit, planned)
        lines.append(f"{'PASS' if ok else 'FAIL'} {gate.id} {detail}")
        passed += ok
    lines.append(f"GATES: {passed}/{len(config.gates)} PASSED")
    return (0 if passed == len(config.gates) else 1), lines


def main(*, directory: str, gates: str) -> int:
    config = Gates.model_validate(yaml.safe_load(Path(gates).read_text(encoding="utf-8")))
    rows, _ = load(directory)
    code, lines = evaluate(config, rows, read_plan(directory))
    print("\n".join(lines))
    return code
