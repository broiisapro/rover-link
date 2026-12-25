"""Declarative gate evaluation for analyzed sweep results.

A gates file (``configs/gates/phase1.yaml``) lists gates; each gate is either a
list of checks against ``summary.csv`` or a ``bypass`` block read from
``bypass.json``. Sweeps with two radios also have ``summary_phase2.csv``; its
columns are used like those of ``summary.csv``. Checks select rows by condition and/or profile,
aggregate a column over reps (median) or apply the comparison to every selected
row, and optionally compare against another profile. NaN anywhere in the data a
check uses fails that check; gates print one line each and the run exits 0 only
when every gate passes. A file with an unknown key or an empty list is refused. The
line before the total says how many cells there are and how many were contended (the
machine was busy, or nobody knows). It changes no gate.

A check with ``rows: <n>`` fails when it selects another number of rows, for
sweeps in which a missing cell must not go unnoticed.

Rows of variants (``tuned:key3``) are experiments: a check sees them only when it
names one as its profile, so trying a setting can neither pass nor fail a gate.

One exception, for profile comparisons only: when a gate asks
whether a lower-is-better metric is smaller than another profile's, and that
other profile's value is NaN because its delivery for the same rows is below
the latency threshold, the other profile is reported as undeliverable and the
check passes. A NaN on the gated profile still fails, and a metric with no
explicit delivery mapping fails closed.
"""

from __future__ import annotations

import json
import math
from pathlib import Path
from statistics import median
from typing import Any, Literal

import pandas as pd
import yaml
from pydantic import BaseModel, ConfigDict, Field, ValidationError, model_validator

from rover_link_harness.failover import FAILOVER_FILE

SUMMARY_FILE = "summary.csv"
CELL = ["condition_id", "profile", "rep"]
BYPASS_FILE = "bypass.json"

# Below this delivery ratio a cell's latency is undefined and the analysis
# writes NaN (rover_link_harness.metrics).
UNDELIVERABLE_DELIVERY = 0.05

# Delivery column that decides whether a latency column can be compared at
# all. Metrics without an entry fail closed when their comparator is NaN.
DELIVERY_FOR_METRIC = {
    "teleop_p50_ms": "teleop_delivery",
    "teleop_p95_ms": "teleop_delivery",
    "science_p95_ms": "science_delivery",
}


Operator = Literal["between", "<", "<=", ">", ">=", "==", "!="]


class _Strict(BaseModel):
    # A misspelt key would otherwise switch off a part of the check without a word.
    model_config = ConfigDict(extra="forbid")


class Limit(_Strict):
    op: Operator
    value: Any


class Check(_Strict):
    column: str
    op: Operator
    value: Any = None
    other_profile: str | None = None
    condition: str | None = None
    profile: str | None = None
    scope: Literal["reps", "every_row"] = "reps"
    rows: int | None = None

    @model_validator(mode="after")
    def _one_thing_to_compare_with(self) -> Check:
        if (self.value is None) == (self.other_profile is None):
            raise ValueError("needs either value or other_profile")
        return self


class Gate(_Strict):
    id: str
    title: str | None = None
    checks: list[Check] | None = Field(default=None, min_length=1)
    bypass: dict[str, Limit] | None = Field(default=None, min_length=1)

    @model_validator(mode="after")
    def _one_kind(self) -> Gate:
        if (self.checks is None) == (self.bypass is None):
            raise ValueError("needs either checks or bypass")
        return self


class GatesFile(_Strict):
    agg: Literal["median"] = "median"
    gates: list[Gate] = Field(min_length=1)


def load_gates(path: Path) -> dict:
    """The content of a gates file; ValueError when a part of it would not be used."""
    config = yaml.safe_load(path.read_text())
    try:
        GatesFile.model_validate(config)
    except ValidationError as exc:
        problems = "; ".join(
            f"{'.'.join(map(str, error['loc']))}: {error['msg']}" for error in exc.errors()
        )
        raise ValueError(f"{path}: {problems}") from None
    return config


def _is_nan(value: Any) -> bool:
    if isinstance(value, bool):
        return False
    try:
        return math.isnan(float(value))
    except (TypeError, ValueError):
        return False


def _describe(value: Any) -> str:
    if isinstance(value, bool):
        return str(value)
    if isinstance(value, (int, float)):
        return f"{value:.6g}"
    return str(value)


def _describe_target(value: Any) -> str:
    if isinstance(value, list | tuple):
        return "[" + ", ".join(_describe(item) for item in value) + "]"
    return _describe(value)


def _compare(value: Any, op: str, target: Any) -> bool:
    if op == "between":
        low, high = target
        return low <= value <= high
    if op == "<":
        return value < target
    if op == "<=":
        return value <= target
    if op == ">":
        return value > target
    if op == ">=":
        return value >= target
    if op == "==":
        return value == target
    if op == "!=":
        return value != target
    raise ValueError(f"unknown operator: {op!r}")


def _select_rows(rows: list[dict], condition: str | None, profile: str | None) -> list[dict]:
    selected = []
    for row in rows:
        if profile is None and ":" in str(row.get("profile")):
            continue
        if condition is not None and str(row.get("condition_id")) != condition:
            continue
        if profile is not None and str(row.get("profile")) != profile:
            continue
        selected.append(row)
    return selected


def _aggregate(rows: list[dict], column: str, agg: str) -> float:
    if agg != "median":
        raise ValueError(f"unsupported aggregation: {agg!r}")
    values = [row[column] for row in rows]
    if any(_is_nan(value) for value in values):
        return float("nan")
    return float(median(values))


def _row_label(condition: str | None, profile: str | None) -> str:
    return f"condition={condition or '*'} profile={profile or '*'}"


def _undeliverable_comparison(
    check: dict, other_rows: list[dict], left: float, agg: str
) -> tuple[bool, str] | None:
    """Apply the undeliverable-comparator rule.

    Returns the result when the comparator's NaN is explained by a delivery
    ratio below :data:`UNDELIVERABLE_DELIVERY` in a lower-is-better
    comparison; returns ``None`` otherwise so the caller fails closed.
    """
    if check["op"] not in ("<", "<="):
        return None
    delivery_column = DELIVERY_FOR_METRIC.get(check["column"])
    if delivery_column is None:
        return None
    delivery = _aggregate(other_rows, delivery_column, agg)
    if _is_nan(delivery) or delivery >= UNDELIVERABLE_DELIVERY:
        return None
    other_profile = check["other_profile"]
    label = _row_label(check.get("condition"), check.get("profile"))
    detail = (
        f"{label} {check['column']} {agg} {_describe(left)} "
        f"{check['op']} {other_profile} (undeliverable: delivery {delivery:.3f})"
    )
    return True, detail


def evaluate_check(check: dict, rows: list[dict], agg: str) -> tuple[bool, str]:
    column = check["column"]
    condition = check.get("condition")
    profile = check.get("profile")
    op = check["op"]
    scope = check.get("scope", "reps")
    subject = _select_rows(rows, condition, profile)
    label = _row_label(condition, profile)

    if not subject:
        return False, f"{label}: no rows in {SUMMARY_FILE}"
    if column not in subject[0]:
        return False, f"{column} is in neither {SUMMARY_FILE} nor {FAILOVER_FILE}"
    rows_wanted = check.get("rows")
    if rows_wanted is not None and len(subject) != rows_wanted:
        return False, f"{label}: {len(subject)} rows, expected {rows_wanted}"

    other_profile = check.get("other_profile")
    if other_profile is not None:
        other = _select_rows(rows, condition, other_profile)
        if not other:
            return False, f"{_row_label(condition, other_profile)}: no rows in {SUMMARY_FILE}"
        left = _aggregate(subject, column, agg)
        right = _aggregate(other, column, agg)
        if _is_nan(left):
            return False, f"{label} {column}: NaN on the gated side"
        if _is_nan(right):
            undeliverable = _undeliverable_comparison(check, other, left, agg)
            if undeliverable is not None:
                return undeliverable
            return False, f"{label} {column}: NaN on profile={other_profile}"
        ok = _compare(left, op, right)
        detail = (
            f"{label} {column} {agg} {_describe(left)} {op} "
            f"{_describe(right)} (profile={other_profile})"
        )
        return ok, detail

    target = check.get("value")
    if scope == "every_row":
        for row in subject:
            value = row[column]
            if _is_nan(value) or not _compare(value, op, target):
                detail = (
                    f"{label} {column}: {_describe(value)} {op} "
                    f"{_describe_target(target)} fails on rep {row.get('rep')}"
                )
                return False, detail
        return True, (f"{label} {column}: all {len(subject)} rows {op} {_describe_target(target)}")
    if scope != "reps":
        raise ValueError(f"unsupported scope: {scope!r}")

    value = _aggregate(subject, column, agg)
    if _is_nan(value):
        return False, f"{label} {column}: NaN"
    ok = _compare(value, op, target)
    detail = f"{label} {column} {agg} {_describe(value)} {op} {_describe_target(target)}"
    return ok, detail


def evaluate_bypass(gate: dict, directory: Path) -> tuple[bool, str]:
    path = directory / BYPASS_FILE
    if not path.exists():
        return False, f"{path} not found"
    payload = json.loads(path.read_text())

    for field, spec in gate["bypass"].items():
        if field not in payload:
            return False, f"{field} missing from {BYPASS_FILE}"
        value = payload[field]
        if value is None:
            return False, f"{field} is null in {BYPASS_FILE}"
        if not _compare(value, spec["op"], spec["value"]):
            return False, (
                f"{field} {_describe(value)} {spec['op']} {_describe_target(spec['value'])}"
            )
    return True, (
        f"bypass.json: blackout_delivered={payload.get('blackout_delivered')}, "
        f"failsafe_ms={payload.get('failsafe_ms')}, rearm_ms={payload.get('rearm_ms')}"
    )


def read_rows(directory: Path) -> list[dict]:
    """The cells of ``summary.csv``, with their columns of ``summary_phase2.csv``.

    A cell that is missing there gets NaN, which fails every check.
    """
    table = pd.read_csv(directory / SUMMARY_FILE)
    extra = directory / FAILOVER_FILE
    if extra.exists():
        table = table.merge(pd.read_csv(extra), on=CELL, how="left", validate="one_to_one")
    return table.to_dict("records")


def evaluate(gates_path: Path, directory: Path) -> tuple[int, list[str]]:
    """Evaluate every gate and return the exit code and the output lines."""
    summary_path = directory / SUMMARY_FILE
    if not summary_path.exists():
        raise ValueError(f"{summary_path} not found")
    config = load_gates(gates_path)
    rows = read_rows(directory)
    agg = config.get("agg", "median")

    lines: list[str] = []
    passed = 0
    for gate in config["gates"]:
        if "bypass" in gate:
            ok, detail = evaluate_bypass(gate, directory)
        else:
            ok = True
            details = []
            for check in gate["checks"]:
                ok, detail = evaluate_check(check, rows, agg)
                details.append(detail)
                if not ok:
                    break
            detail = "; ".join(details)
        lines.append(f"{'PASS' if ok else 'FAIL'} {gate['id']} {detail}")
        passed += int(ok)

    busy = sum(str(row.get("contended")) != "False" for row in rows)
    lines.append(f"CELLS: {len(rows)} measured, {busy} of them contended")
    total = len(config["gates"])
    lines.append(f"GATES: {passed}/{total} PASSED")
    return (0 if passed == total else 1), lines


def main(**options: object) -> int:
    directory = Path(str(options["directory"]))
    gates_path = Path(str(options["gates"]))
    code, lines = evaluate(gates_path, directory)
    for line in lines:
        print(line)
    return code
