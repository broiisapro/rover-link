"""The error-correction sweep and its gates (configs/sweeps/fec.yaml)."""

from __future__ import annotations

from pathlib import Path

import pandas as pd
import pytest
from rover_link_harness import gates
from rover_link_harness.schemas import SUMMARY_COLUMNS
from rover_link_harness.sweep import expand_cells, load_matrix

CONFIGS = Path(__file__).resolve().parents[2] / "configs"
MATRIX = CONFIGS / "sweeps" / "fec.yaml"
GATES = CONFIGS / "gates" / "phase2_fec.yaml"


def rows(stall_on: float, stall_off: float) -> list[dict]:
    """One analysed sweep: made-up stalls at 10 % loss, everything else healthy."""
    result = []
    for cell in expand_cells(load_matrix(MATRIX), reps=3):
        at_gate = cell.condition_id == "l10_d100_r2000"
        stall = stall_on if cell.variant == "fec_on" else stall_off
        row = dict.fromkeys(SUMMARY_COLUMNS, 0) | {
            "condition_id": cell.condition_id,
            "profile": cell.profile_label(),
            "rep": cell.rep,
            # Elsewhere error correction looks perfect; only 10 % loss decides.
            "video_stall_pct": stall if at_gate else (0.0 if cell.variant == "fec_on" else 90.0),
            "readback_ok": True,
            "bag_ok": True,
            "contended": False,
        }
        result.append(row)
    return result


def evaluate(tmp_path: Path, data: list[dict]) -> tuple[int, list[str]]:
    pd.DataFrame(data, columns=list(SUMMARY_COLUMNS)).to_csv(tmp_path / "summary.csv", index=False)
    return gates.evaluate(GATES, tmp_path)


def test_the_judged_variants_differ_only_in_error_correction() -> None:
    matrix = load_matrix(MATRIX)
    assert matrix.profiles == []
    assert {variant.name: variant.params for variant in matrix.variants} == {
        # Both are written out, so the sweep means the same whatever the default is.
        "fec_off": {"encoder_node": {"fec_enabled": False}},
        "fec_on": {"encoder_node": {"fec_enabled": True}},
        "fec_small": {"encoder_node": {"fec_enabled": True, "low_res_kbps": 150}},
        "aware_off": {
            "encoder_node": {"fec_enabled": False},
            "governor_node": {"loss_aware": True},
        },
        "fec_aware": {
            "encoder_node": {"fec_enabled": True},
            "governor_node": {"loss_aware": True},
        },
    }
    assert {variant.profile for variant in matrix.variants} == {"tuned"}


def test_the_conditions_are_those_of_the_full_sweep() -> None:
    full = {
        condition.id: condition
        for condition in load_matrix(CONFIGS / "sweeps/full.yaml").conditions
    }
    conditions = load_matrix(MATRIX).conditions
    assert [condition.loss_pct for condition in conditions] == [5, 10, 20]
    assert all(condition == full[condition.id] for condition in conditions)
    assert len(expand_cells(load_matrix(MATRIX), reps=3)) == 45


def test_every_gate_names_a_cell_the_sweep_measures() -> None:
    cells = expand_cells(load_matrix(MATRIX))
    labels = {cell.profile_label() for cell in cells}
    conditions = {cell.condition_id for cell in cells}
    for gate in gates.yaml.safe_load(GATES.read_text())["gates"]:
        for check in gate["checks"]:
            assert check["profile"] in labels
            assert check.get("other_profile", "tuned:fec_off") in labels
            assert check.get("condition", "l10_d100_r2000") in conditions


@pytest.mark.parametrize("variant", ["fec_small", "aware_off", "fec_aware"])
def test_no_gate_judges_the_other_variants(tmp_path: Path, variant) -> None:
    """They change something else too, so their numbers can't stand for error correction."""
    data = rows(12.0, 30.0)
    for row in data:
        if row["profile"] == f"tuned:{variant}":
            row |= {"video_stall_pct": 100.0, "readback_ok": False, "contended": True}
    code, lines = evaluate(tmp_path, data)
    assert code == 0, lines


def test_gates_pass_when_error_correction_helps(tmp_path: Path) -> None:
    code, lines = evaluate(tmp_path, rows(stall_on=12.0, stall_off=30.0))
    assert code == 0, lines


@pytest.mark.parametrize("stall_on", [30.0, 31.0, float("nan")])
def test_the_gate_fails_when_error_correction_does_not_help(tmp_path: Path, stall_on) -> None:
    code, lines = evaluate(tmp_path, rows(stall_on=stall_on, stall_off=30.0))
    assert code == 1
    assert [line[:7] for line in lines if line.startswith("FAIL")] == ["FAIL E1"]


@pytest.mark.parametrize("variant", ["fec_on", "fec_off"])
@pytest.mark.parametrize(
    ("column", "bad", "gate"),
    [("readback_ok", False, "E2"), ("bag_ok", False, "E3"), ("contended", True, "E4")],
)
def test_an_invalid_cell_fails_its_gate(tmp_path: Path, column, bad, gate, variant) -> None:
    data = rows(12.0, 30.0)
    next(row for row in data if row["profile"] == f"tuned:{variant}")[column] = bad
    code, lines = evaluate(tmp_path, data)
    assert code == 1
    assert [line[:7] for line in lines if line.startswith("FAIL")] == [f"FAIL {gate}"]


def test_missing_cells_fail_a_gate(tmp_path: Path) -> None:
    """One lucky pair of cells decides nothing."""
    data = rows(12.0, 30.0)
    data.remove(next(row for row in data if row["profile"] == "tuned:fec_on"))
    code, lines = evaluate(tmp_path, data)
    assert code == 1
    assert any("8 rows, expected 9" in line for line in lines), lines
