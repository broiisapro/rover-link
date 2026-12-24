"""The failover sweep and its gates (configs/sweeps/failover.yaml)."""

from __future__ import annotations

import importlib
from pathlib import Path

import pandas as pd
import pytest
from rover_link_harness import gates
from rover_link_harness.failover import FAILOVER_COLUMNS
from rover_link_harness.schemas import SUMMARY_COLUMNS
from rover_link_harness.sweep import expand_cells, load_matrix

ROOT = Path(__file__).resolve().parents[2]
MATRIX = ROOT / "configs" / "sweeps" / "failover.yaml"
GATES = ROOT / "configs" / "gates" / "phase2_failover.yaml"

GOOD = {
    "failover_ms": 1500.0,
    "recovery_ms": 1200.0,
    "teleop_p95_before_ms": 45.0,
    "teleop_p95_outage_ms": 50.0,
    "teleop_p95_ratio": 1.11,
    "teleop_delivery_outage": 0.99,
    "video_radio24_pct": 99.0,
}


def evaluate(folder: Path, changes=None, condition="outage_loss", reps=(2,), table=True):
    """Gate a made-up result in which some values of one condition are different."""
    summary, failover = [], []
    for cell in expand_cells(load_matrix(MATRIX), reps=3):
        key = {"condition_id": cell.condition_id, "profile": cell.profile, "rep": cell.rep}
        good = {"readback_ok": True, "bag_ok": True, "contended": False}
        row = dict.fromkeys(SUMMARY_COLUMNS, 0) | key | good
        extra = key | GOOD
        if cell.condition_id == condition and cell.rep in reps:
            for name, value in (changes or {}).items():
                (extra if name in FAILOVER_COLUMNS else row)[name] = value
        summary.append(row)
        failover.append(extra)
    pd.DataFrame(summary, columns=list(SUMMARY_COLUMNS)).to_csv(folder / "summary.csv", index=False)
    if table:
        frame = pd.DataFrame(failover, columns=list(FAILOVER_COLUMNS))
        # The two tables are joined by cell, not by line.
        frame.iloc[::-1].to_csv(folder / "summary_phase2.csv", index=False)
    code, lines = gates.evaluate(GATES, folder)
    return code, [line.split()[1] for line in lines if line.startswith("FAIL ")], lines


def test_the_video_radio_is_out_for_five_seconds():
    matrix = load_matrix(MATRIX)
    assert (matrix.duration_s, matrix.profiles) == (40, ["tuned-dual"])
    for condition in matrix.conditions:
        events = [(e.t_s, e.network, e.action) for e in condition.events]
        assert events == [(15, "radio24", "blackout"), (20, "radio24", "restore")]


def test_with_and_without_loss_and_otherwise_the_same_links():
    clean, loss = load_matrix(MATRIX).conditions
    assert [clean.id, loss.id] == ["outage_clean", "outage_loss"]
    links = {name: impairment.model_dump() for name, impairment in loss.networks.items()}
    assert {n: (i["rate_kbit"], i["delay_ms"], i["loss_pct"]) for n, i in links.items()} == {
        "radio900": (250, 30, 1),
        "radio24": (10000, 5, 5),
    }
    for name, impairment in clean.networks.items():
        assert impairment.model_dump() == links[name] | {"loss_pct": 0}


def test_a_good_sweep_passes(tmp_path):
    code, failed, lines = evaluate(tmp_path)
    assert (code, failed) == (0, []), lines


@pytest.mark.parametrize("condition", ["outage_clean", "outage_loss"])
@pytest.mark.parametrize(
    ("gate", "changes", "reps"),
    [
        # One slow switch in three is a failure, so the median does not decide.
        ("F1", {"failover_ms": 2001}, (2,)),
        ("F1", {"failover_ms": float("nan")}, (3,)),
        ("F2", {"recovery_ms": 3001}, (1,)),
        ("F2", {"recovery_ms": float("nan")}, (1,)),
        ("F3", {"teleop_p95_ratio": 1.21}, (1, 2)),
        ("F3", {"teleop_p95_ratio": float("nan")}, (1,)),
        # The delay is that of the commands that arrive: few of them can be fast.
        ("F3", {"teleop_delivery_outage": 0.94}, (1, 2)),
        ("F3", {"teleop_delivery_outage": float("nan")}, (1,)),
        ("F3", {"failsafe_trips": 1}, (3,)),
        ("F4", {"video_radio24_pct": 94.9}, (1, 2)),
        ("F5", {"readback_ok": False}, (2,)),
        ("F6", {"bag_ok": False}, (2,)),
        ("F7", {"contended": True}, (2,)),
    ],
)
def test_each_gate_fails_on_its_own(tmp_path, condition, gate, changes, reps):
    code, failed, _ = evaluate(tmp_path, changes, condition, reps)
    assert (code, failed) == (1, [gate])


def test_exactly_at_the_limits_passes(tmp_path):
    limits = {"failover_ms": 2000, "recovery_ms": 3000, "teleop_p95_ratio": 1.2}
    limits |= {"video_radio24_pct": 95, "teleop_delivery_outage": 0.95}
    code, _, lines = evaluate(tmp_path, limits, reps=(1, 2, 3))
    assert code == 0, lines


def test_without_the_table_the_gates_fail_and_say_why(tmp_path):
    _, failed, lines = evaluate(tmp_path, table=False)
    assert failed == ["F1", "F2", "F3", "F4"]
    assert "failover_ms is in neither summary.csv nor summary_phase2.csv" in lines[0]


def test_a_cell_missing_in_the_table_is_not_ignored(tmp_path):
    evaluate(tmp_path)
    table = pd.read_csv(tmp_path / "summary_phase2.csv")
    table.iloc[1:].to_csv(tmp_path / "summary_phase2.csv", index=False)
    code, lines = gates.evaluate(GATES, tmp_path)
    assert code == 1
    assert sum(line.startswith("FAIL") for line in lines) == 4


def test_a_sweep_that_is_not_complete_fails(tmp_path):
    evaluate(tmp_path)
    for name in ("summary.csv", "summary_phase2.csv"):
        table = pd.read_csv(tmp_path / name)
        table[table["rep"] < 3].to_csv(tmp_path / name, index=False)
    code, lines = gates.evaluate(GATES, tmp_path)
    assert code == 1
    assert "4 rows, expected 6" in "\n".join(lines)


def test_a_session_list_can_use_them(monkeypatch, tmp_path, capsys):
    monkeypatch.syspath_prepend(str(ROOT / "scripts"))
    monkeypatch.chdir(ROOT)
    checker = importlib.import_module("quiet_session_list")
    sweep = "configs/sweeps/failover.yaml"
    text = "blocks: [{name: failover, sweep: %s, reps: 3, gates: %s}]"
    (tmp_path / "ok.yaml").write_text(text % (sweep, GATES.relative_to(ROOT)))
    assert checker.main([str(tmp_path / "ok.yaml")]) == 0
    assert "note" not in capsys.readouterr().out
    # With one radio there is no such table, and the gates could never pass.
    quick = text % ("configs/sweeps/quick.yaml", GATES.relative_to(ROOT))
    (tmp_path / "bad.yaml").write_text(quick)
    assert checker.main([str(tmp_path / "bad.yaml")]) == 2
    assert "'failover_ms' is not a column of summary.csv" in capsys.readouterr().err
