import json
import math
from pathlib import Path

import pandas as pd
import pytest
from rover_link_harness import report
from rover_link_harness.schemas import SUMMARY_COLUMNS

DEFAULT_ROW = {
    "condition_id": "c",
    "profile": "tuned",
    "rep": 1,
    "loss_pct": 0.0,
    "loss_model": "bernoulli",
    "delay_ms": 100,
    "jitter_ms": 0,
    "rate_kbit": None,
    "rtt_p50_ms": 200.0,
    "teleop_p50_ms": 100.0,
    "teleop_p95_ms": 150.0,
    "teleop_delivery": 1.0,
    "telemetry_delivery": 1.0,
    "science_delivery": 1.0,
    "science_p95_ms": 200.0,
    "science_crc_fail": 0,
    "video_stall_pct": 1.0,
    "video_stalls_per_min": 0.0,
    "video_displayable_fps": 15.0,
    "video_bitrate_mean_kbps": 2000.0,
    "failsafe_trips": 0,
    "zenoh_reconnects": 0,
    "readback_ok": True,
    "bag_ok": True,
    "backend": "netem",
    "contended": False,
}

EXPECTED_LINE = (
    "Rover Link — teleop p95 250 ms at 20% loss (stock 500 ms); "
    "video stalls cut 80% under an 800 kbit/s cap; failsafe 520 ms"
)


def make_row(condition_id: str, profile: str, rep: int, **overrides: object) -> dict:
    row = dict(DEFAULT_ROW)
    row.update(condition_id=condition_id, profile=profile, rep=rep, **overrides)
    return row


def resume_rows() -> list[dict]:
    rows = []
    for rep, (tuned, baseline) in enumerate(((250.0, 500.0), (250.0, 510.0), (250.0, 490.0)), 1):
        rows.append(
            make_row(
                "c03_l20_d100_r2000",
                "tuned",
                rep,
                loss_pct=20.0,
                rate_kbit=2000,
                teleop_p95_ms=tuned,
            )
        )
        rows.append(
            make_row(
                "c03_l20_d100_r2000",
                "baseline",
                rep,
                loss_pct=20.0,
                rate_kbit=2000,
                teleop_p95_ms=baseline,
            )
        )
    for rep in (1, 2, 3):
        rows.append(
            make_row(
                "c04_l5_d100_r800",
                "tuned",
                rep,
                loss_pct=5.0,
                rate_kbit=800,
                video_stall_pct=5.0,
            )
        )
        rows.append(
            make_row(
                "c04_l5_d100_r800",
                "baseline",
                rep,
                loss_pct=5.0,
                rate_kbit=800,
                video_stall_pct=25.0,
            )
        )
    return rows


def write_summary(directory: Path, rows: list[dict]) -> None:
    directory.mkdir(parents=True, exist_ok=True)
    pd.DataFrame(rows, columns=list(SUMMARY_COLUMNS)).to_csv(directory / "summary.csv", index=False)


def test_resume_line_from_fixture() -> None:
    line = report.render_resume_line(resume_rows(), {"failsafe_ms": 520.0})

    assert line == EXPECTED_LINE


def test_resume_line_without_bypass_omits_failsafe_clause() -> None:
    line = report.render_resume_line(resume_rows(), None)

    assert line == (
        "Rover Link — teleop p95 250 ms at 20% loss (stock 500 ms); "
        "video stalls cut 80% under an 800 kbit/s cap"
    )
    assert "failsafe" not in line


def test_resume_line_omits_null_failsafe() -> None:
    line = report.render_resume_line(resume_rows(), {"failsafe_ms": None})

    assert "failsafe" not in line


def test_resume_line_accepts_plain_condition_ids() -> None:
    rows = []
    for row in resume_rows():
        plain = dict(row)
        plain["condition_id"] = (
            "l20_d100_r2000" if row["condition_id"].endswith("l20_d100_r2000") else "l5_d100_r800"
        )
        rows.append(plain)

    assert report.render_resume_line(rows, None) == report.render_resume_line(resume_rows(), None)


def test_resume_line_rounds_half_up() -> None:
    rows = []
    for spec in resume_rows():
        row = dict(spec)
        if row["profile"] == "tuned" and row["condition_id"] == "c03_l20_d100_r2000":
            row["teleop_p95_ms"] = 250.5
        if row["profile"] == "tuned" and row["condition_id"] == "c04_l5_d100_r800":
            row["video_stall_pct"] = 39.8
        if row["profile"] == "baseline" and row["condition_id"] == "c04_l5_d100_r800":
            row["video_stall_pct"] = 40.0
        rows.append(row)

    line = report.render_resume_line(rows, None)

    assert "teleop p95 251 ms" in line
    assert "video stalls cut 1% under" in line

    assert report.round_half_up(0.5) == 1
    assert report.round_half_up(1.5) == 2
    assert report.round_half_up(2.5) == 3
    assert report.round_half_up(-0.5) == 0
    assert report.round_half_up(-1.5) == -1


def test_resume_line_refuses_contended_data() -> None:
    rows = resume_rows()
    rows[0]["contended"] = True

    with pytest.raises(ValueError, match="contended"):
        report.render_resume_line(rows, None)


def test_resume_line_ignores_variants_of_a_profile() -> None:
    rows = resume_rows()
    for row in resume_rows():
        if row["profile"] == "tuned":
            variant = {"teleop_p95_ms": 1.0, "video_stall_pct": 0.0, "contended": True}
            rows.append(row | variant | {"profile": "tuned:no-fec"})

    assert report.render_resume_line(rows, {"failsafe_ms": 520.0}) == EXPECTED_LINE


def test_resume_line_refuses_nan() -> None:
    rows = resume_rows()
    rows[0]["teleop_p95_ms"] = float("nan")

    with pytest.raises(ValueError, match="NaN"):
        report.render_resume_line(rows, None)


def _baseline_teleop_rows(**overrides: object) -> list[dict]:
    rows = resume_rows()
    for row in rows:
        if row["condition_id"] == "c03_l20_d100_r2000" and row["profile"] == "baseline":
            row.update(overrides)
    return rows


def test_resume_line_reports_an_undeliverable_baseline() -> None:
    rows = _baseline_teleop_rows(teleop_p95_ms=float("nan"), teleop_delivery=0.01)

    line = report.render_resume_line(rows, None)

    assert line == (
        "Rover Link — teleop p95 250 ms at 20% loss (stock: under 5% delivered); "
        "video stalls cut 80% under an 800 kbit/s cap"
    )
    assert "stock: under 5% delivered" in line


def test_resume_line_still_refuses_a_baseline_nan_without_undeliverable_delivery() -> None:
    rows = _baseline_teleop_rows(teleop_p95_ms=float("nan"), teleop_delivery=0.5)

    with pytest.raises(ValueError, match="NaN"):
        report.render_resume_line(rows, None)


def test_resume_line_refuses_a_tuned_nan_even_when_undelivered() -> None:
    rows = resume_rows()
    for row in rows:
        if row["condition_id"] == "c03_l20_d100_r2000" and row["profile"] == "tuned":
            row.update(teleop_p95_ms=float("nan"), teleop_delivery=0.01)

    with pytest.raises(ValueError, match="NaN"):
        report.render_resume_line(rows, None)


def test_resume_line_uses_the_number_for_a_delivered_baseline() -> None:
    rows = _baseline_teleop_rows(teleop_delivery=0.01)

    line = report.render_resume_line(rows, None)

    assert "(stock 500 ms)" in line


def test_resume_line_refuses_zero_baseline_stall() -> None:
    rows = resume_rows()
    for row in rows:
        if row["condition_id"] == "c04_l5_d100_r800" and row["profile"] == "baseline":
            row["video_stall_pct"] = 0.0

    with pytest.raises(ValueError, match="baseline stall is 0"):
        report.render_resume_line(rows, None)


def test_resume_line_missing_condition_raises() -> None:
    rows = [row for row in resume_rows() if row["condition_id"] != "c04_l5_d100_r800"]

    with pytest.raises(ValueError, match="no tuned rows"):
        report.render_resume_line(rows, None)


def test_render_report_has_table_and_notes() -> None:
    text = report.render_report(resume_rows())

    assert text.startswith("# Rover Link — sweep report")
    assert "| " + " | ".join(SUMMARY_COLUMNS) + " |" in text
    assert "emulated" in text
    assert "cannot be seeded" in text
    assert "Backend(s): netem." in text
    assert "Fidelity note" not in text


def test_render_report_takes_counts_from_meta() -> None:
    text = report.render_report(resume_rows(), {"run_count": 102, "condition_count": 17, "reps": 3})

    assert "Runs: 102; conditions: 17; repetitions per profile and condition: 3." in text


def test_render_report_never_makes_up_a_missing_count() -> None:
    text = report.render_report(resume_rows(), {"run_count": 102, "condition_count": 17})

    assert "Runs:" not in text


def test_render_report_without_meta_has_no_counts() -> None:
    text = report.render_report(resume_rows())

    assert "Runs:" not in text


def test_render_report_relay_fidelity_note() -> None:
    rows = resume_rows()
    rows[0]["backend"] = "relay"

    text = report.render_report(rows)

    assert "Fidelity note" in text
    assert "relay" in text
    assert "Backend(s): netem, relay." in text


def test_main_writes_report_and_prints_resume_line(
    tmp_path: Path, capsys: pytest.CaptureFixture
) -> None:
    write_summary(tmp_path, resume_rows())
    (tmp_path / "bypass.json").write_text(json.dumps({"failsafe_ms": 520.0}))

    code = report.main(directory=str(tmp_path), resume_line=True)

    out = capsys.readouterr().out.splitlines()
    assert code == 0
    assert out == [EXPECTED_LINE]
    assert (tmp_path / "report.md").exists()
    assert "| condition_id |" in (tmp_path / "report.md").read_text()


def test_main_reads_counts_from_meta(tmp_path: Path) -> None:
    write_summary(tmp_path, resume_rows())
    (tmp_path / "meta.json").write_text(
        json.dumps({"run_count": 18, "condition_count": 3, "reps": 3})
    )

    report.main(directory=str(tmp_path), resume_line=False)

    assert "Runs: 18; conditions: 3" in (tmp_path / "report.md").read_text()


def test_main_without_resume_line_is_quiet(tmp_path: Path, capsys: pytest.CaptureFixture) -> None:
    write_summary(tmp_path, resume_rows())

    code = report.main(directory=str(tmp_path), resume_line=False)

    assert code == 0
    assert capsys.readouterr().out == ""


def test_main_refuses_contended(tmp_path: Path, capsys: pytest.CaptureFixture) -> None:
    rows = resume_rows()
    rows[0]["contended"] = True
    write_summary(tmp_path, rows)

    with pytest.raises(ValueError, match="contended"):
        report.main(directory=str(tmp_path), resume_line=True)


def test_read_summary_missing_file_raises(tmp_path: Path) -> None:
    with pytest.raises(ValueError, match="summary.csv not found"):
        report.read_summary(tmp_path)


def test_report_nan_is_written_as_nan(tmp_path: Path) -> None:
    rows = resume_rows()
    rows[0]["teleop_p50_ms"] = float("nan")
    text = report.render_report(rows)

    assert "| nan |" in text
    assert math.isnan(rows[0]["teleop_p50_ms"])
