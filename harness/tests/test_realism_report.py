"""The comparison of a changing link with the static sweep."""

from __future__ import annotations

import sys
from pathlib import Path

import pytest
from rover_link_harness.analysis import write_summary
from rover_link_harness.cli import app
from rover_link_harness.realism import report
from rover_link_harness.realism.analysis import load
from rover_link_harness.realism.sweep import Planned, write_plan
from rover_link_harness.schemas import SummaryRow
from typer.testing import CliRunner

sys.path.insert(0, str(Path(__file__).parent / "fixtures" / "realism"))
from make_cells import steps_from, write_cell  # noqa: E402

FAST, SLOW = (10, 5, 4000), (10, 5, 500)
# 30 s: ten fast, ten slow, and ten of which three are an outage.
DRIVE = steps_from([FAST, SLOW, (3, 100, 200), (7, 5, 4000)])
STATIC_MS = {"baseline": {4000: 200.0, 500: 400.0}, "tuned": {4000: 100.0, 500: 200.0}}


def static_sweep(folder, **changes):
    rows = []
    for profile, by_rate in STATIC_MS.items():
        for rate, ms in by_rate.items():
            fields = {name: 0 for name in SummaryRow.model_fields}
            fields |= {
                "condition_id": f"l5_r{rate}",
                "profile": profile,
                "rep": 1,
                "loss_pct": 5.0,
                "loss_model": "bernoulli",
                "delay_ms": 100,
                "rate_kbit": rate,
                "teleop_p95_ms": ms,
                "video_stall_pct": 10.0,
                "readback_ok": True,
                "bag_ok": True,
                "contended": False,
                "backend": "netem",
            }
            rows.append(SummaryRow(**(fields | changes)))
    folder.mkdir(parents=True, exist_ok=True)
    write_summary(folder / "summary.csv", rows)
    return folder


def measured(profile, factor):
    """``factor`` times what the static sweep measured at the same rate."""
    return lambda step: None if step.is_outage else factor * STATIC_MS[profile][step.rate_kbit]


def results(folder, factor=2.0, **options):
    for profile in STATIC_MS:
        cell = {"latency_ms": measured(profile, factor), "profile": profile} | options
        write_cell(
            folder,
            options.get("name", "t"),
            DRIVE,
            **{k: v for k, v in cell.items() if k != "name"},
        )
    return folder


def rows_of(text, heading):
    """The body rows of the first table below a heading, as lists of cells."""
    lines = text.split(heading, 1)[1].splitlines()
    start = next(n for n, line in enumerate(lines) if line.startswith("| ---"))
    found = []
    for line in lines[start + 1 :]:
        if not line.startswith("|"):
            break
        found.append([cell.strip() for cell in line.strip("|").split("|")])
    return found


def test_report_has_compare_table(tmp_path):
    static = static_sweep(tmp_path / "static")
    folder = results(tmp_path / "realism")
    outcome = CliRunner().invoke(app, ["report", str(folder), "--compare", str(static)])
    assert outcome.exit_code == 0, outcome.output
    text = (folder / "report.md").read_text()
    table = rows_of(text, "## Static sweep vs trace-driven")
    # Twice what was predicted is an error of half of what was measured.
    assert [row[:4] for row in table] == [
        ["baseline", "all", "3", "50 (3)"],
        ["baseline", "without an outage", "2", "50 (2)"],
        ["tuned", "all", "3", "50 (3)"],
        ["tuned", "without an outage", "2", "50 (2)"],
    ]
    # Only the window with the outage stalled: 30 % of it, against 10 % predicted.
    assert [row[4:] for row in table] == [["67 (1)", "13.3 (3)"], ["– (0)", "10.0 (2)"]] * 2
    assert (folder / "plots" / "static_vs_trace.png").read_bytes().startswith(b"\x89PNG")
    assert "plots/static_vs_trace.png" in text
    assert "not rover radios" in " ".join(text.split())
    assert "Do not quote" not in text


def test_each_trace_has_its_own_row(tmp_path):
    folder = results(tmp_path / "r")
    results(folder, factor=1.0, name="hill", mobility="scenario", range_kbit=None)
    report.main(dir=str(folder), compare=str(static_sweep(tmp_path / "static")))
    table = rows_of((folder / "report.md").read_text(), "### Each trace and scenario")
    assert [(row[0], row[1], row[2]) for row in table] == [
        ("hill", "scenario", "baseline"),
        ("hill", "scenario", "tuned"),
        ("t", "car", "baseline"),
        ("t", "car", "tuned"),
    ]
    assert [row[6] for row in table] == ["20-23"] * 4
    assert [row[-2] for row in table] == ["0", "0", "50", "50"]


def test_each_profile_is_predicted_from_its_own_sweep(tmp_path):
    folder = results(tmp_path / "r", factor=1.0)
    _, windows = load(folder)
    pairs = report.pair_up(windows, static_sweep(tmp_path / "static"))
    assert [(p.profile, p.static_id, p.predicted.teleop_p95_ms) for p in pairs] == [
        ("baseline", "l5_r4000", 200),
        ("baseline", "l5_r500", 400),
        ("baseline", "l5_r4000", 200),
        ("tuned", "l5_r4000", 100),
        ("tuned", "l5_r500", 200),
        ("tuned", "l5_r4000", 100),
    ]


def test_repetitions_become_one_point(tmp_path):
    folder = tmp_path / "r"
    for rep, factor in ((1, 1.0), (2, 1.5), (3, 9.0)):
        results(folder, factor=factor, rep=rep)
    _, windows = load(folder)
    pairs = report.pair_up(windows, static_sweep(tmp_path / "static"))
    assert len(pairs) == 6
    assert pairs[0].observed.teleop_p95_ms == pytest.approx(300)


def test_a_window_without_commands_has_no_error(tmp_path):
    folder = tmp_path / "r"
    for profile in STATIC_MS:
        write_cell(folder, "dead", DRIVE, latency_ms=lambda step: None, profile=profile)
    report.main(dir=str(folder), compare=str(static_sweep(tmp_path / "static")))
    row = rows_of((folder / "report.md").read_text(), "## Static sweep vs trace-driven")[0]
    # No picture at all, against 10 % predicted. Standing still begins one frame
    # after the start, so the first window has 99.33 % and the others 100 %.
    assert row[2:] == ["3", "– (0)", "90 (3)", f"{(89.33 + 90 + 90) / 3:.1f} (3)"]


def test_a_video_nobody_logged_is_left_out_and_named(tmp_path):
    folder = tmp_path / "r"
    for profile in STATIC_MS:
        options = {"latency_ms": measured(profile, 1.0), "profile": profile}
        write_cell(folder, "t", DRIVE, **options, without=["base/video_rx.jsonl"])
    report.main(dir=str(folder), compare=str(static_sweep(tmp_path / "static")))
    text = (folder / "report.md").read_text()
    row = rows_of(text, "## Static sweep vs trace-driven")[0]
    assert row[4:] == ["– (0)", "– (0)"]
    assert "t baseline rep01, t tuned rep01" in text.split(report.HEADING)[0]


def test_missing_runs_are_named_at_the_top(tmp_path):
    folder = results(tmp_path / "r")
    write_plan(folder, [Planned("gone", "tuned", 1, "car", 200, 4000)])
    report.main(dir=str(folder), compare=str(static_sweep(tmp_path / "static")))
    top = (folder / "report.md").read_text().split(report.HEADING)[0]
    assert "gone tuned rep01" in top
    # Published results come without the plan.
    (folder / "realism_plan.json").unlink()
    report.main(dir=str(folder), compare=str(static_sweep(tmp_path / "static")))
    assert "missing" not in (folder / "report.md").read_text().split(report.HEADING)[0]


RANGES = {"t_100-2000": (100, 2000), "t_400-8000": (400, 8000)}


def test_other_ranges_get_the_same_tables_over_the_same_traces(tmp_path):
    folder = results(tmp_path / "r", factor=2.0)
    results(folder, factor=1.0, name="only_here")
    for name, limits in RANGES.items():
        results(folder, factor=4.0, name=name, trace_id="t", range_kbit=limits)
    report.main(dir=str(folder), compare=str(static_sweep(tmp_path / "static")))
    text = (folder / "report.md").read_text()
    main = rows_of(text, "## Static sweep vs trace-driven")
    assert (main[0][2], main[0][3]) == ("6", "25 (6)")  # both traces, none of the other ranges
    assert "at every range: t." in text
    for heading, error in (
        ("200 to 4000", "50 (3)"),
        ("100 to 2000", "75 (3)"),
        ("400 to 8000", "75 (3)"),
    ):
        assert rows_of(text, f"#### {heading} kbit/s")[0][3] == error
    assert text.index("#### 200 to 4000") < text.index("#### 100 to 2000")
    assert "only_here" not in text.split("### Other scaling ranges")[1]


def test_one_range_says_so(tmp_path):
    folder = results(tmp_path / "r")
    report.main(dir=str(folder), compare=str(static_sweep(tmp_path / "static")))
    assert "Not measured: the results have one range only." in (folder / "report.md").read_text()


def test_ranges_without_a_common_trace_are_not_compared(tmp_path):
    folder = results(tmp_path / "r")
    results(folder, name="u_100-2000", trace_id="u", range_kbit=(100, 2000))
    report.main(dir=str(folder), compare=str(static_sweep(tmp_path / "static")))
    assert "Not comparable" in (folder / "report.md").read_text()


@pytest.mark.parametrize("options", [{"load": 9.0}, {"player_ok": False}])
def test_runs_that_can_not_be_used_are_named_at_the_top(tmp_path, options):
    folder = results(tmp_path / "r")
    write_cell(folder, "t", DRIVE, latency_ms=measured("tuned", 2.0), rep=2, **options)
    report.main(dir=str(folder), compare=str(static_sweep(tmp_path / "static")))
    top = (folder / "report.md").read_text().split(report.HEADING)[0]
    assert "Do not quote these numbers.** 1 runs" in top and "t tuned rep02" in top


@pytest.mark.parametrize(
    ("modes", "said", "not_said"),
    [
        (["car", "scenario"], ["phone networks", "channel models"], ["generated"]),
        (["synthetic"], ["generated"], ["phone networks", "channel models"]),
        (["train", "synthetic"], ["phone networks", "generated"], ["channel models"]),
    ],
)
def test_generated_traces_are_not_called_recorded(modes, said, not_said):
    rows = [{"mobility_mode": mode} for mode in modes]
    text = report.source_note(rows)
    assert "not how a rover's radio behaves" in text
    for word in said:
        assert word in text
    for word in not_said:
        assert word not in text
    caption = report.plot_note(rows)
    assert ("phone-network traces, rescaled" in caption) == ("phone networks" in said)
    assert ("generated traces" in caption) == ("generated" in said)
    assert ("channel models" in caption) == ("channel models" in said)


def test_what_can_not_be_compared_is_refused(tmp_path):
    folder = results(tmp_path / "r")
    with pytest.raises(ValueError, match="contended"):
        report.main(dir=str(folder), compare=str(static_sweep(tmp_path / "busy", contended=True)))
    with pytest.raises(ValueError, match="not found"):
        report.main(dir=str(folder), compare=str(tmp_path / "nothing"))
    other = results(tmp_path / "other", name="t_100-2000", range_kbit=(100, 2000))
    with pytest.raises(ValueError, match="no results at 200 to 4000"):
        report.main(dir=str(other), compare=str(static_sweep(tmp_path / "static")))


def test_the_same_results_give_the_same_files(tmp_path):
    folder = results(tmp_path / "r")
    static = static_sweep(tmp_path / "static")
    seen = []
    for _ in range(2):
        report.main(dir=str(folder), compare=str(static))
        seen.append([(folder / f).read_bytes() for f in ("report.md", "plots/static_vs_trace.png")])
    assert seen[0] == seen[1]
