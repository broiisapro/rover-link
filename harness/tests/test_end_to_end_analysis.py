import json
import subprocess
import sys
from pathlib import Path

import pandas as pd
import pytest
from rover_link_harness import analysis, gates, report
from rover_link_harness.schemas import SUMMARY_COLUMNS

FIXTURES = Path(__file__).resolve().parent / "fixtures"
GENERATOR = FIXTURES / "quick_sweep" / "make_quick_sweep.py"
REPO_ROOT = Path(__file__).resolve().parents[2]
PHASE1 = REPO_ROOT / "configs" / "gates" / "phase1.yaml"
PNG_MAGIC = b"\x89PNG\r\n\x1a\n"

BYPASS = {
    "blackout_delivered": 0,
    "failsafe_ms": 520.0,
    "rearm_ms": 1500.0,
    "t_blackout_start_ns": 1_700_000_100_000_000_000,
    "t_blackout_end_ns": 1_700_000_105_000_000_000,
    "passed": True,
}

EXPECTED_RESUME_LINE = (
    "Rover Link — teleop p95 250 ms at 20% loss (stock 500 ms); "
    "video stalls cut 70% under an 800 kbit/s cap; failsafe 520 ms"
)


def build_tree(directory: Path) -> None:
    subprocess.run(
        [sys.executable, str(GENERATOR), "--out", str(directory)],
        check=True,
        capture_output=True,
    )


@pytest.fixture(scope="module")
def analyzed_tree(tmp_path_factory: pytest.TempPathFactory) -> Path:
    tree = tmp_path_factory.mktemp("quick-sweep")
    build_tree(tree)
    (tree / "bypass.json").write_text(json.dumps(BYPASS))
    code = analysis.main(directory=str(tree))
    assert code == 0
    return tree


def test_generator_builds_deterministic_tree(tmp_path: Path) -> None:
    first = tmp_path / "first"
    second = tmp_path / "second"
    build_tree(first)
    build_tree(second)

    first_files = {
        path.relative_to(first): path.read_bytes() for path in first.rglob("*") if path.is_file()
    }
    second_files = {
        path.relative_to(second): path.read_bytes() for path in second.rglob("*") if path.is_file()
    }

    assert first_files.keys() == second_files.keys()
    assert len(first_files) == 12 * 20 + 1
    for relative_path, content in first_files.items():
        assert second_files[relative_path] == content, relative_path


def test_analyze_summarizes_twelve_cells(analyzed_tree: Path) -> None:
    summary_path = analyzed_tree / "summary.csv"
    header = summary_path.read_text().splitlines()[0]

    assert header == ",".join(SUMMARY_COLUMNS)
    frame = pd.read_csv(summary_path)
    assert len(frame) == 12
    assert frame["condition_id"].nunique() == 6
    assert frame["profile"].nunique() == 2
    assert frame.groupby(["condition_id", "profile"]).size().eq(1).all()
    assert frame["contended"].eq(False).all()
    assert frame["readback_ok"].eq(True).all()
    assert frame["bag_ok"].eq(True).all()


def test_analyze_produces_designed_values(analyzed_tree: Path) -> None:
    designed = json.loads((analyzed_tree / "designed.json").read_text())
    frame = pd.read_csv(analyzed_tree / "summary.csv")

    def cell(condition: str, profile: str) -> pd.Series:
        return frame[(frame["condition_id"] == condition) & (frame["profile"] == profile)].iloc[0]

    assert cell("c00_clean_d50", "tuned")["teleop_p50_ms"] == designed["c00_tuned_teleop_p50_ms"]
    assert cell("c00_clean_d50", "tuned")["rtt_p50_ms"] == designed["c00_tuned_rtt_p50_ms"]
    assert cell("c01_l5_d100", "tuned")["rtt_p50_ms"] == designed["c01_tuned_rtt_p50_ms"]
    assert (
        cell("c03_l20_d100_r2000", "tuned")["teleop_p95_ms"] == designed["c03_tuned_teleop_p95_ms"]
    )
    assert (
        cell("c03_l20_d100_r2000", "baseline")["teleop_p95_ms"]
        == designed["c03_baseline_teleop_p95_ms"]
    )
    assert (
        cell("c03_l20_d100_r2000", "tuned")["telemetry_delivery"]
        == designed["c03_tuned_telemetry_delivery"]
    )
    assert cell("c04_l5_d100_r800", "tuned")["video_stall_pct"] == pytest.approx(
        designed["c04_tuned_video_stall_pct"], rel=1e-6
    )
    assert cell("c04_l5_d100_r800", "baseline")["video_stall_pct"] == pytest.approx(
        designed["c04_baseline_video_stall_pct"], rel=1e-6
    )
    assert frame["science_crc_fail"].eq(0).all()


def test_analyze_writes_the_three_plots(analyzed_tree: Path) -> None:
    plots_dir = analyzed_tree / "plots"

    assert sorted(path.name for path in plots_dir.glob("*.png")) == [
        "telemetry_delivery_vs_loss.png",
        "teleop_p95_vs_loss.png",
        "video_stall_vs_rate.png",
    ]
    for path in plots_dir.glob("*.png"):
        assert path.read_bytes()[:8] == PNG_MAGIC
        assert path.stat().st_size > 1000


def test_gate_passes_on_the_designed_tree(analyzed_tree: Path) -> None:
    code, lines = gates.evaluate(PHASE1, analyzed_tree)

    assert code == 0, lines
    assert lines[-1] == "GATES: 9/9 PASSED"


def test_gate_fails_when_a_designed_value_is_flipped(analyzed_tree: Path) -> None:
    summary_path = analyzed_tree / "summary.csv"
    backup = summary_path.read_bytes()
    try:
        frame = pd.read_csv(summary_path)
        mask = (frame["condition_id"] == "c04_l5_d100_r800") & (frame["profile"] == "tuned")
        frame.loc[mask, "video_stall_pct"] = 45.0
        frame.to_csv(summary_path, index=False)

        code, lines = gates.evaluate(PHASE1, analyzed_tree)

        assert code == 1
        assert any(line.startswith("FAIL G5 ") for line in lines)
        assert lines[-1] == "GATES: 8/9 PASSED"
    finally:
        summary_path.write_bytes(backup)


def test_resume_line_from_analyzed_tree(analyzed_tree: Path) -> None:
    rows = report.read_summary(analyzed_tree)
    bypass = report.read_bypass(analyzed_tree)

    line = report.render_resume_line(rows, bypass)

    assert line == EXPECTED_RESUME_LINE


def test_report_markdown_on_analyzed_tree(analyzed_tree: Path) -> None:
    text = (analyzed_tree / "report.md").read_text()

    assert text.startswith("# Rover Link — sweep report")
    assert "| " + " | ".join(SUMMARY_COLUMNS) + " |" in text
    assert "Runs: 12; conditions: 6" in text


def test_bags_json_lists_all_cells(analyzed_tree: Path) -> None:
    bags = json.loads((analyzed_tree / "bags.json").read_text())

    assert len(bags["cells"]) == 12
    assert all(cell["bag_ok"] for cell in bags["cells"])
    assert all(cell["bags"]["bag_rover"]["topics"]["/rl/rover/state"] > 0 for cell in bags["cells"])


def test_meta_json_lists_the_tree(analyzed_tree: Path) -> None:
    meta = json.loads((analyzed_tree / "meta.json").read_text())

    assert meta["cell_count"] == 12
    assert meta["run_count"] == 12
    assert meta["condition_count"] == 6
    assert meta["reps"] == 1
    assert meta["backends"] == ["netem"]
    assert meta["git_shas"] == ["1" * 40]
    assert meta["max_load_avg"] == 1.5
