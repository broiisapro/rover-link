import json
from pathlib import Path

import pandas as pd
import pytest
from rover_link_harness import gates
from rover_link_harness.schemas import SUMMARY_COLUMNS

PHASE1 = Path(__file__).resolve().parents[2] / "configs" / "gates" / "phase1.yaml"

DEFAULT_BYPASS = {
    "blackout_delivered": 0,
    "failsafe_ms": 520.0,
    "rearm_ms": 1500.0,
    "t_blackout_start_ns": 1_700_000_000_000_000_000,
    "t_blackout_end_ns": 1_700_000_005_000_000_000,
    "passed": True,
}

CONDITIONS = {
    "c00_clean_d50": {"loss_pct": 0.0, "delay_ms": 50, "rate_kbit": None},
    "c01_l5_d100": {"loss_pct": 5.0, "delay_ms": 100, "rate_kbit": None},
    "c02_l10_d100_r2000": {"loss_pct": 10.0, "delay_ms": 100, "rate_kbit": 2000},
    "c03_l20_d100_r2000": {"loss_pct": 20.0, "delay_ms": 100, "rate_kbit": 2000},
    "c04_l5_d100_r800": {"loss_pct": 5.0, "delay_ms": 100, "rate_kbit": 800},
    "c05_l40_d300_r1000": {"loss_pct": 40.0, "delay_ms": 300, "rate_kbit": 1000},
}


def base_rows() -> list[dict]:
    rows = []
    for condition_id, params in CONDITIONS.items():
        for profile in ("baseline", "tuned"):
            rows.append(
                {
                    "condition_id": condition_id,
                    "profile": profile,
                    "rep": 1,
                    "loss_pct": params["loss_pct"],
                    "loss_model": "bernoulli",
                    "delay_ms": params["delay_ms"],
                    "jitter_ms": 0,
                    "rate_kbit": params["rate_kbit"],
                    "rtt_p50_ms": 2.0 * params["delay_ms"],
                    "teleop_p50_ms": 60.0,
                    "teleop_p95_ms": 120.0,
                    "teleop_delivery": 1.0,
                    "telemetry_delivery": 0.95,
                    "science_delivery": 1.0 if params["loss_pct"] < 40 else 0.9,
                    "science_p95_ms": 150.0,
                    "science_crc_fail": 0,
                    "video_stall_pct": 2.0,
                    "video_stalls_per_min": 1.0,
                    "video_displayable_fps": 14.0,
                    "video_bitrate_mean_kbps": 2000.0,
                    "failsafe_trips": 0,
                    "zenoh_reconnects": 0,
                    "readback_ok": True,
                    "bag_ok": True,
                    "backend": "netem",
                    "contended": False,
                }
            )
    for row in rows:
        if row["condition_id"] == "c02_l10_d100_r2000":
            row["science_delivery"] = 0.97
        if row["condition_id"] == "c03_l20_d100_r2000":
            row["telemetry_delivery"] = 0.8 if row["profile"] == "tuned" else 0.6
            row["teleop_p95_ms"] = 250.0 if row["profile"] == "tuned" else 500.0
        if row["condition_id"] == "c04_l5_d100_r800":
            row["video_stall_pct"] = 6.0 if row["profile"] == "tuned" else 20.0
        if row["condition_id"] == "c00_clean_d50":
            row["teleop_p50_ms"] = 60.0 if row["profile"] == "tuned" else 65.0
    return rows


def write_tree(tmp_path: Path, rows: list[dict] | None = None, bypass: dict | None = None) -> Path:
    directory = tmp_path / "results"
    directory.mkdir(exist_ok=True)
    pd.DataFrame(rows if rows is not None else base_rows(), columns=list(SUMMARY_COLUMNS)).to_csv(
        directory / "summary.csv", index=False
    )
    if bypass is not None:
        (directory / "bypass.json").write_text(json.dumps(bypass))
    return directory


def get_row(rows: list[dict], condition: str, profile: str) -> dict:
    return next(
        row for row in rows if row["condition_id"] == condition and row["profile"] == profile
    )


def test_phase1_gates_all_pass(tmp_path: Path) -> None:
    directory = write_tree(tmp_path, bypass=DEFAULT_BYPASS)

    code, lines = gates.evaluate(PHASE1, directory)

    assert code == 0
    assert lines[-1] == "GATES: 9/9 PASSED"
    assert len(lines) == 11  # nine gates, the cells and the total
    for gate_id in ("G1", "G2", "G3", "G4", "G5", "G6", "G7", "G8", "G9"):
        assert any(line.startswith(f"PASS {gate_id} ") for line in lines)


FAILURES = [
    ("G1", "c00_clean_d50", "tuned", "teleop_p50_ms", 80.0),
    ("G1", "c00_clean_d50", "tuned", "teleop_p50_ms", 40.0),
    ("G1", "c00_clean_d50", "tuned", "teleop_p50_ms", float("nan")),
    ("G2", "c00_clean_d50", "tuned", "rtt_p50_ms", 130.0),
    ("G2", "c01_l5_d100", "tuned", "rtt_p50_ms", 150.0),
    ("G3", "c03_l20_d100_r2000", "tuned", "teleop_p95_ms", 450.0),
    ("G3", "c03_l20_d100_r2000", "baseline", "teleop_p95_ms", 250.0),
    ("G3", "c03_l20_d100_r2000", "tuned", "teleop_p95_ms", float("nan")),
    ("G4", "c03_l20_d100_r2000", "tuned", "telemetry_delivery", 0.5),
    ("G5", "c04_l5_d100_r800", "tuned", "video_stall_pct", 15.0),
    ("G5", "c04_l5_d100_r800", "baseline", "video_stall_pct", 6.0),
    ("G6", "c05_l40_d300_r1000", "tuned", "science_crc_fail", 1),
    ("G6", "c02_l10_d100_r2000", "tuned", "science_delivery", 0.9),
    ("G7", "c05_l40_d300_r1000", "baseline", "readback_ok", False),
    ("G7", "c02_l10_d100_r2000", "tuned", "readback_ok", float("nan")),
    ("G8", "c00_clean_d50", "tuned", "bag_ok", False),
]


@pytest.mark.parametrize(("gate_id", "condition", "profile", "column", "value"), FAILURES)
def test_each_gate_fails_when_violated(
    tmp_path: Path,
    gate_id: str,
    condition: str,
    profile: str,
    column: str,
    value: object,
) -> None:
    rows = base_rows()
    get_row(rows, condition, profile)[column] = value
    directory = write_tree(tmp_path, rows, bypass=DEFAULT_BYPASS)

    code, lines = gates.evaluate(PHASE1, directory)

    assert code == 1
    assert any(line.startswith(f"FAIL {gate_id} ") for line in lines)
    assert lines[-1] == "GATES: 8/9 PASSED"
    assert sum(line.startswith("PASS ") for line in lines) == 8


@pytest.mark.parametrize(
    "patch",
    [
        {"blackout_delivered": 1},
        {"failsafe_ms": 700.0},
        {"rearm_ms": 3500.0},
        {"failsafe_ms": None},
    ],
)
def test_g9_fails_on_bypass_value(tmp_path: Path, patch: dict) -> None:
    bypass = dict(DEFAULT_BYPASS)
    bypass.update(patch)
    directory = write_tree(tmp_path, bypass=bypass)

    code, lines = gates.evaluate(PHASE1, directory)

    assert code == 1
    assert any(line.startswith("FAIL G9 ") for line in lines)
    assert lines[-1] == "GATES: 8/9 PASSED"


def test_g9_fails_when_bypass_field_missing(tmp_path: Path) -> None:
    bypass = dict(DEFAULT_BYPASS)
    del bypass["rearm_ms"]
    directory = write_tree(tmp_path, bypass=bypass)

    code, lines = gates.evaluate(PHASE1, directory)

    assert code == 1
    assert any(line.startswith("FAIL G9 ") and "rearm_ms missing" in line for line in lines)


def test_g9_fails_when_bypass_file_missing(tmp_path: Path) -> None:
    directory = write_tree(tmp_path, bypass=None)

    code, lines = gates.evaluate(PHASE1, directory)

    assert code == 1
    assert any(line.startswith("FAIL G9 ") and "not found" in line for line in lines)


def test_median_aggregates_over_reps(tmp_path: Path) -> None:
    rows = base_rows()
    tuned_c03 = get_row(rows, "c03_l20_d100_r2000", "tuned")
    rows.remove(tuned_c03)
    for rep, p95 in ((1, 100.0), (2, 250.0), (3, 900.0)):
        clone = dict(tuned_c03)
        clone["rep"] = rep
        clone["teleop_p95_ms"] = p95
        rows.append(clone)
    directory = write_tree(tmp_path, rows, bypass=DEFAULT_BYPASS)

    code, lines = gates.evaluate(PHASE1, directory)

    assert code == 0
    assert any("teleop_p95_ms median 250 <= 400" in line for line in lines)


def test_median_with_one_nan_rep_fails(tmp_path: Path) -> None:
    rows = base_rows()
    tuned_c03 = get_row(rows, "c03_l20_d100_r2000", "tuned")
    rows.remove(tuned_c03)
    for rep, p95 in ((1, 200.0), (2, 250.0), (3, float("nan"))):
        clone = dict(tuned_c03)
        clone["rep"] = rep
        clone["teleop_p95_ms"] = p95
        rows.append(clone)
    directory = write_tree(tmp_path, rows, bypass=DEFAULT_BYPASS)

    code, lines = gates.evaluate(PHASE1, directory)

    assert code == 1
    assert any(line.startswith("FAIL G3 ") and "NaN" in line for line in lines)


def test_every_row_scope_fails_on_one_bad_row() -> None:
    rows = [
        {"condition_id": "c", "profile": "tuned", "rep": 1, "readback_ok": True},
        {"condition_id": "c", "profile": "tuned", "rep": 2, "readback_ok": False},
    ]
    check = {"scope": "every_row", "column": "readback_ok", "op": "==", "value": True}

    ok, detail = gates.evaluate_check(check, rows, "median")

    assert not ok
    assert "rep 2" in detail


def test_unknown_operator_raises() -> None:
    check = {"column": "readback_ok", "op": "~", "value": True}

    with pytest.raises(ValueError, match="unknown operator"):
        gates.evaluate_check(check, [{"readback_ok": True}], "median")


def test_missing_summary_raises(tmp_path: Path) -> None:
    with pytest.raises(ValueError, match="summary.csv not found"):
        gates.evaluate(PHASE1, tmp_path)


def test_main_prints_pass_and_summary_lines(tmp_path: Path, capsys: pytest.CaptureFixture) -> None:
    directory = write_tree(tmp_path, bypass=DEFAULT_BYPASS)

    code = gates.main(directory=str(directory), gates=str(PHASE1))

    out = capsys.readouterr().out.splitlines()
    assert code == 0
    assert out[0].startswith("PASS G1 ")
    assert out[-1] == "GATES: 9/9 PASSED"


def test_main_returns_one_and_prints_fail(tmp_path: Path, capsys: pytest.CaptureFixture) -> None:
    rows = base_rows()
    get_row(rows, "c04_l5_d100_r800", "tuned")["video_stall_pct"] = 15.0
    directory = write_tree(tmp_path, rows, bypass=DEFAULT_BYPASS)

    code = gates.main(directory=str(directory), gates=str(PHASE1))

    out = capsys.readouterr().out.splitlines()
    assert code == 1
    assert any(line.startswith("FAIL G5 ") for line in out)
    assert out[-1] == "GATES: 8/9 PASSED"


def test_undeliverable_baseline_counts_as_worse(tmp_path: Path) -> None:
    """A baseline too lossy to sample latency loses the comparison."""
    rows = base_rows()
    baseline = get_row(rows, "c03_l20_d100_r2000", "baseline")
    baseline["teleop_p95_ms"] = float("nan")
    baseline["teleop_delivery"] = 0.01
    directory = write_tree(tmp_path, rows, bypass=DEFAULT_BYPASS)

    code, lines = gates.evaluate(PHASE1, directory)

    assert code == 0
    assert lines[-1] == "GATES: 9/9 PASSED"
    g3 = next(line for line in lines if line.startswith("PASS G3 "))
    assert "undeliverable: delivery 0.010" in g3


def test_nan_on_gated_side_still_fails(tmp_path: Path) -> None:
    rows = base_rows()
    tuned = get_row(rows, "c03_l20_d100_r2000", "tuned")
    tuned["teleop_p95_ms"] = float("nan")
    tuned["teleop_delivery"] = 0.9
    baseline = get_row(rows, "c03_l20_d100_r2000", "baseline")
    baseline["teleop_p95_ms"] = float("nan")
    baseline["teleop_delivery"] = 0.01
    directory = write_tree(tmp_path, rows, bypass=DEFAULT_BYPASS)

    code, lines = gates.evaluate(PHASE1, directory)

    assert code == 1
    assert lines[-1] == "GATES: 8/9 PASSED"
    assert any(line.startswith("FAIL G3 ") for line in lines)


def test_nan_on_gated_side_reports_its_side() -> None:
    rows = [
        {
            "condition_id": "c",
            "profile": "tuned",
            "rep": 1,
            "teleop_p95_ms": float("nan"),
            "teleop_delivery": 0.9,
        },
        {
            "condition_id": "c",
            "profile": "baseline",
            "rep": 1,
            "teleop_p95_ms": float("nan"),
            "teleop_delivery": 0.01,
        },
    ]
    check = {
        "condition": "c",
        "profile": "tuned",
        "column": "teleop_p95_ms",
        "op": "<",
        "other_profile": "baseline",
    }

    ok, detail = gates.evaluate_check(check, rows, "median")

    assert not ok
    assert "NaN on the gated side" in detail


def test_nan_comparator_with_delivery_above_threshold_fails(tmp_path: Path) -> None:
    rows = base_rows()
    baseline = get_row(rows, "c03_l20_d100_r2000", "baseline")
    baseline["teleop_p95_ms"] = float("nan")
    baseline["teleop_delivery"] = 0.9
    directory = write_tree(tmp_path, rows, bypass=DEFAULT_BYPASS)

    code, lines = gates.evaluate(PHASE1, directory)

    assert code == 1
    assert lines[-1] == "GATES: 8/9 PASSED"
    g3 = next(line for line in lines if line.startswith("FAIL G3 "))
    assert "NaN on profile=baseline" in g3


def test_undeliverable_rule_fails_closed_without_a_delivery_mapping(tmp_path: Path) -> None:
    rows = base_rows()
    get_row(rows, "c04_l5_d100_r800", "baseline")["video_stall_pct"] = float("nan")
    directory = write_tree(tmp_path, rows, bypass=DEFAULT_BYPASS)

    code, lines = gates.evaluate(PHASE1, directory)

    assert code == 1
    assert lines[-1] == "GATES: 8/9 PASSED"
    g5 = next(line for line in lines if line.startswith("FAIL G5 "))
    assert "NaN on profile=baseline" in g5


def test_undeliverable_rule_needs_a_lower_is_better_comparison() -> None:
    rows = [
        {
            "condition_id": "c",
            "profile": "tuned",
            "rep": 1,
            "teleop_p95_ms": 100.0,
            "teleop_delivery": 1.0,
        },
        {
            "condition_id": "c",
            "profile": "baseline",
            "rep": 1,
            "teleop_p95_ms": float("nan"),
            "teleop_delivery": 0.0,
        },
    ]
    check = {
        "condition": "c",
        "profile": "tuned",
        "column": "teleop_p95_ms",
        "op": ">",
        "other_profile": "baseline",
    }

    ok, detail = gates.evaluate_check(check, rows, "median")

    assert not ok
    assert "NaN on profile=baseline" in detail


def variant_rows(**changes) -> list[dict]:
    """The tuned rows again, labelled as a variant and changed."""
    return [
        row | {"profile": "tuned:key3"} | changes
        for row in base_rows()
        if row["profile"] == "tuned"
    ]


def test_phase1_gates_ignore_variants(tmp_path: Path) -> None:
    bad = variant_rows(
        readback_ok=False, bag_ok=False, science_crc_fail=9, video_stall_pct=99.0, teleop_p95_ms=9e9
    )
    directory = write_tree(tmp_path, rows=base_rows() + bad, bypass=DEFAULT_BYPASS)
    code, lines = gates.evaluate(PHASE1, directory)
    assert code == 0, lines
    assert lines[-1] == "GATES: 9/9 PASSED"


def test_a_good_variant_cannot_pass_a_gate_for_its_profile() -> None:
    check = {"column": "readback_ok", "op": "==", "value": True, "scope": "every_row"}
    ok, detail = gates.evaluate_check(check, variant_rows(), "median")
    assert not ok
    assert "no rows" in detail


def test_a_gate_can_name_variants() -> None:
    check = {
        "condition": "c04_l5_d100_r800",
        "profile": "tuned:key3",
        "column": "video_stall_pct",
        "op": "<",
        "other_profile": "tuned",
    }
    assert gates.evaluate_check(check, base_rows() + variant_rows(video_stall_pct=3.0), "median")[0]
    worse = base_rows() + variant_rows(video_stall_pct=7.0)
    assert not gates.evaluate_check(check, worse, "median")[0]


CHECK = {"column": "readback_ok", "op": "==", "value": True, "scope": "every_row"}


@pytest.mark.parametrize(
    ("config", "says"),
    [
        ({"gates": []}, "gates: List should have at least 1 item"),
        ({"gates": [{"id": "X", "checks": []}]}, "checks: List should have at least 1 item"),
        ({"gates": [{"id": "X", "bypass": {}}]}, "bypass: Dictionary should have at least 1 item"),
        ({"gates": [{"id": "X"}]}, "needs either checks or bypass"),
        ({"gates": [{"id": "X", "checks": [CHECK | {"row": 3}]}]}, "checks.0.row: Extra inputs"),
        ({"gates": [{"id": "X", "checks": [CHECK | {"scop": "x"}]}]}, "scop: Extra inputs"),
        ({"gates": [{"id": "X", "checks": [CHECK | {"conditon": "c"}]}]}, "conditon: Extra inputs"),
        (
            {"gates": [{"id": "X", "checks": [{"column": "readback_ok", "op": "=="}]}]},
            "needs either value or other_profile",
        ),
    ],
)
def test_a_gates_file_with_a_mistake_is_refused(tmp_path: Path, config: dict, says: str) -> None:
    """Each of these passed, or checked something else than it said."""
    path = tmp_path / "gates.yaml"
    path.write_text(json.dumps(config))  # JSON is YAML

    with pytest.raises(ValueError) as error:
        gates.evaluate(path, write_tree(tmp_path))

    assert str(path) in str(error.value) and says in str(error.value)
    assert "\n" not in str(error.value)


def test_the_number_of_cells_stands_beside_the_total(tmp_path: Path) -> None:
    """Phase 1 passes without c05, so a reader has to see that cells are missing."""
    rows = [row for row in base_rows() if row["condition_id"] != "c05_l40_d300_r1000"]

    _, lines = gates.evaluate(PHASE1, write_tree(tmp_path, rows, DEFAULT_BYPASS))

    assert lines[-2:] == ["CELLS: 10 measured, 0 of them contended", "GATES: 9/9 PASSED"]


def test_contended_cells_stand_beside_the_total(tmp_path: Path) -> None:
    rows = base_rows()
    rows[0]["contended"], rows[3]["contended"] = True, None

    code, lines = gates.evaluate(PHASE1, write_tree(tmp_path, rows, DEFAULT_BYPASS))

    assert code == 0
    assert lines[-2:] == [
        "CELLS: 12 measured, 2 of them contended",
        "GATES: 9/9 PASSED",
    ]
