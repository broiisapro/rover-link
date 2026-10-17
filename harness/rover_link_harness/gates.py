"""Declarative gate evaluation for analyzed sweep results (FR-1.20).

A gates file (``configs/gates/phase1.yaml``) lists gates; each gate is either a
list of checks against ``summary.csv`` or a ``bypass`` block read from
``bypass.json`` (decision K28). Checks select rows by condition and/or profile,
aggregate a column over reps (median) or apply the comparison to every selected
row, and optionally compare against another profile. NaN anywhere in the data a
check uses fails that check; gates print one line each and the run exits 0 only
when every gate passes.
"""

from __future__ import annotations

import json
import math
from pathlib import Path
from statistics import median
from typing import Any

import pandas as pd
import yaml

SUMMARY_FILE = "summary.csv"
BYPASS_FILE = "bypass.json"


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

    other_profile = check.get("other_profile")
    if other_profile is not None:
        other = _select_rows(rows, condition, other_profile)
        if not other:
            return False, f"{_row_label(condition, other_profile)}: no rows in {SUMMARY_FILE}"
        left = _aggregate(subject, column, agg)
        right = _aggregate(other, column, agg)
        if _is_nan(left) or _is_nan(right):
            return False, f"{label} {column}: NaN"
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


def evaluate(gates_path: Path, directory: Path) -> tuple[int, list[str]]:
    """Evaluate every gate and return the exit code and the output lines."""
    summary_path = directory / SUMMARY_FILE
    if not summary_path.exists():
        raise ValueError(f"{summary_path} not found")
    config = yaml.safe_load(gates_path.read_text())
    rows = pd.read_csv(summary_path).to_dict("records")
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
