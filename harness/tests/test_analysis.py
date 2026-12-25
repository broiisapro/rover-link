import json
import math
import shutil
import sys
from pathlib import Path

import pandas as pd
import pytest
from mcap.writer import Writer
from rover_link_harness import analysis
from rover_link_harness.metrics import summarize_cell
from rover_link_harness.schemas import SUMMARY_COLUMNS

FIXTURES = Path(__file__).resolve().parent / "fixtures"
sys.path.insert(0, str(FIXTURES / "realism"))
from make_cells import steps_from, write_cell  # noqa: E402

CELL_KNOWN = FIXTURES / "cell_known"

QUEUE = {"kind": "tbf", "options": {"rate": 250000, "burst": 1600, "lat": 96552}}
MATCHING_TC = [
    {
        "kind": "netem",
        "options": {
            "delay": {"delay": 0.1, "jitter": 0.0, "correlation": 0.0},
            "loss-random": {"loss": 0.2, "correlation": 0.0},
            "limit": 10000,
        },
    },
    QUEUE,
]
MISMATCHED_TC = [
    {
        "kind": "netem",
        "options": {
            "delay": {"delay": 0.05, "jitter": 0.0},
            "loss-random": {"loss": 0.2},
            "limit": 10000,
        },
    },
    QUEUE,
]
REQUIRED_TOPIC_COUNTS = {"/rl/rover/state": 5, "/rl/link/quality/rover": 3}


def write_bag(bag_dir: Path, topic_counts: dict[str, int]) -> None:
    bag_dir.mkdir(parents=True, exist_ok=True)
    with open(bag_dir / "bag_0.mcap", "wb") as stream:
        writer = Writer(stream)
        writer.start()
        channels = {
            topic: writer.register_channel(topic=topic, message_encoding="cdr", schema_id=0)
            for topic in topic_counts
        }
        for topic, count in topic_counts.items():
            for index in range(count):
                writer.add_message(
                    channel_id=channels[topic],
                    log_time=index,
                    publish_time=index,
                    data=b"\x00",
                )
        writer.finish()


def make_cell(
    root: Path,
    condition_id: str = "c03_l20_d100_r2000",
    profile: str = "tuned",
    rep: int = 1,
    *,
    readback: list | None = MATCHING_TC,
    with_bags: bool = True,
    load_avg: float | None = 1.0,
    done: bool = True,
) -> Path:
    cell = root / condition_id / profile / f"rep{rep:02d}"
    cell.mkdir(parents=True, exist_ok=True)
    for side in ("rover", "base"):
        shutil.copytree(CELL_KNOWN / side, cell / side)

    condition = json.loads((CELL_KNOWN / "condition.json").read_text())
    condition["condition_id"] = condition_id
    condition["profile"] = profile
    condition["rep"] = rep
    condition["readback"] = {"rover": readback, "base": readback}
    (cell / "condition.json").write_text(json.dumps(condition))

    (cell / "host_stats.json").write_text(
        json.dumps(
            {
                "load_avg_max": load_avg,
                "load_avg_samples": [load_avg],
                "docker_stats": [
                    {"name": "rl-test-rover-1", "cpu_pct": 42.0, "mem_mib": 512.0, "t_ns": 1}
                ],
                "t_start_ns": condition["t_start_ns"],
                "t_end_ns": condition["t_end_ns"],
            }
        )
    )
    if with_bags:
        write_bag(cell / "bag_rover", REQUIRED_TOPIC_COUNTS)
        write_bag(cell / "bag_base", REQUIRED_TOPIC_COUNTS)
    if done:
        (cell / "done.marker").write_text("")
    return cell


def test_summarize_cell_matches_known_answer(tmp_path: Path) -> None:
    cell = make_cell(tmp_path)
    expected = json.loads((CELL_KNOWN / "expected.json").read_text())

    row = summarize_cell(cell)

    for field in (
        "teleop_p50_ms",
        "teleop_p95_ms",
        "teleop_delivery",
        "telemetry_delivery",
        "science_delivery",
        "science_crc_fail",
        "video_stall_pct",
        "video_stalls_per_min",
        "video_displayable_fps",
        "rtt_p50_ms",
    ):
        assert getattr(row, field) == expected[field], field
    assert row.condition_id == "c03_l20_d100_r2000"
    assert row.profile == "tuned"
    assert row.rep == 1
    assert row.loss_pct == 20.0
    assert row.loss_model == "bernoulli"
    assert row.delay_ms == 100
    assert row.jitter_ms == 0
    assert row.rate_kbit == 2000
    assert row.science_p95_ms == 200.0
    assert row.video_bitrate_mean_kbps == 2000.0
    assert row.failsafe_trips == 0
    assert row.zenoh_reconnects == 0
    assert row.readback_ok is True
    assert row.bag_ok is True
    assert row.backend == "netem"
    assert row.contended is False


def test_summarize_cell_mismatched_readback_is_false(tmp_path: Path) -> None:
    cell = make_cell(tmp_path, readback=MISMATCHED_TC)

    row = summarize_cell(cell)

    assert row.readback_ok is False


def test_summarize_cell_missing_readback_side_is_false(tmp_path: Path) -> None:
    cell = make_cell(tmp_path)
    condition = json.loads((cell / "condition.json").read_text())
    condition["readback"] = {"rover": MATCHING_TC}
    (cell / "condition.json").write_text(json.dumps(condition))

    row = summarize_cell(cell)

    assert row.readback_ok is False


def test_summarize_cell_missing_streams_are_nan(tmp_path: Path) -> None:
    cell = make_cell(tmp_path)
    (cell / "base" / "teleop_tx.jsonl").unlink()
    (cell / "base" / "video_rx.jsonl").unlink()

    row = summarize_cell(cell)

    assert math.isnan(row.teleop_delivery)
    assert math.isnan(row.teleop_p50_ms)
    assert math.isnan(row.teleop_p95_ms)
    assert math.isnan(row.video_stall_pct)
    assert row.video_displayable_fps == 0.0
    assert math.isnan(row.rtt_p50_ms) is False


def test_summarize_cell_skips_non_finite_samples(tmp_path: Path) -> None:
    cell = make_cell(tmp_path)
    link_quality_path = cell / "rover" / "link_quality.jsonl"
    records = [json.loads(line) for line in link_quality_path.read_text().splitlines()]
    for record in records[:30]:
        record["rtt_p50_ms"] = float("nan")
    link_quality_path.write_text("".join(json.dumps(record) + "\n" for record in records))

    bitrate_path = cell / "rover" / "bitrate.jsonl"
    bitrate = [json.loads(line) for line in bitrate_path.read_text().splitlines()]
    for record in bitrate[:10]:
        record["bitrate_kbps"] = float("nan")
    bitrate_path.write_text("".join(json.dumps(record) + "\n" for record in bitrate))

    row = summarize_cell(cell)

    assert row.rtt_p50_ms == 200.0
    assert row.video_bitrate_mean_kbps == 2000.0


def test_summarize_cell_all_non_finite_rtt_is_nan(tmp_path: Path) -> None:
    cell = make_cell(tmp_path)
    link_quality_path = cell / "rover" / "link_quality.jsonl"
    records = [json.loads(line) for line in link_quality_path.read_text().splitlines()]
    for record in records:
        record["rtt_p50_ms"] = float("nan")
    link_quality_path.write_text("".join(json.dumps(record) + "\n" for record in records))

    row = summarize_cell(cell)

    assert math.isnan(row.rtt_p50_ms)


def test_summarize_cell_no_bags_is_false(tmp_path: Path) -> None:
    cell = make_cell(tmp_path, with_bags=False)

    row = summarize_cell(cell)

    assert row.bag_ok is False


def test_summarize_cell_unreadable_bag_is_false(tmp_path: Path) -> None:
    cell = make_cell(tmp_path)
    for path in (cell / "bag_rover").glob("*"):
        path.unlink()
    (cell / "bag_rover" / "bag_0.mcap").write_text("not an mcap file")

    row = summarize_cell(cell)

    assert row.bag_ok is False


def test_summarize_cell_bag_missing_required_topic_is_false(tmp_path: Path) -> None:
    cell = make_cell(tmp_path)
    shutil.rmtree(cell / "bag_base")
    write_bag(cell / "bag_base", {"/rl/rover/state": 5})

    row = summarize_cell(cell)

    assert row.bag_ok is False


def test_summarize_cell_contended_threshold(tmp_path: Path) -> None:
    at_threshold = make_cell(tmp_path / "a", load_avg=8.0)
    above = make_cell(tmp_path / "b", load_avg=8.1)

    assert summarize_cell(at_threshold).contended is False
    assert summarize_cell(above).contended is True


def test_summarize_cell_without_host_stats_is_contended(tmp_path: Path) -> None:
    cell = make_cell(tmp_path)
    (cell / "host_stats.json").unlink()

    assert summarize_cell(cell).contended is True


@pytest.mark.parametrize("stats", ["{}", '{"load_avg_max": null}', '{"load_avg_max": NaN}'])
def test_summarize_cell_with_an_unknown_load_is_contended(tmp_path: Path, stats: str) -> None:
    cell = make_cell(tmp_path)
    (cell / "host_stats.json").write_text(stats)

    assert summarize_cell(cell).contended is True


def test_an_analysis_that_stops_half_way_leaves_no_older_meta(tmp_path, monkeypatch) -> None:
    make_cell(tmp_path)
    analysis.analyze(tmp_path)

    def full_disk(*_):
        raise OSError("No space left on device")

    monkeypatch.setattr(analysis, "write_plots", full_disk)
    with pytest.raises(OSError, match="No space left"):
        analysis.analyze(tmp_path)

    assert not (tmp_path / "meta.json").exists()


def test_analyze_does_not_invent_a_load(tmp_path: Path) -> None:
    make_cell(tmp_path, load_avg=None)

    analysis.analyze(tmp_path)

    assert json.loads((tmp_path / "meta.json").read_text())["max_load_avg"] is None


def test_analyze_writes_summary_bags_and_meta(tmp_path: Path) -> None:
    for condition in ("c01_l5_d100", "c02_l10_d100_r2000"):
        for profile in ("baseline", "tuned"):
            make_cell(tmp_path, condition_id=condition, profile=profile, load_avg=2.0)

    result = analysis.analyze(tmp_path)

    assert len(result["rows"]) == 4
    header = (tmp_path / "summary.csv").read_text().splitlines()[0]
    assert header == ",".join(SUMMARY_COLUMNS)

    frame = pd.read_csv(tmp_path / "summary.csv")
    assert list(frame.columns) == list(SUMMARY_COLUMNS)
    assert len(frame) == 4
    assert set(zip(frame["condition_id"], frame["profile"], strict=True)) == {
        ("c01_l5_d100", "baseline"),
        ("c01_l5_d100", "tuned"),
        ("c02_l10_d100_r2000", "baseline"),
        ("c02_l10_d100_r2000", "tuned"),
    }
    assert frame["teleop_delivery"].tolist() == [0.97] * 4

    bags = json.loads((tmp_path / "bags.json").read_text())
    assert bags["required_topics"] == ["/rl/rover/state", "/rl/link/quality/rover"]
    assert len(bags["cells"]) == 4
    assert all(cell["bag_ok"] for cell in bags["cells"])
    assert bags["cells"][0]["bags"]["bag_rover"]["topics"] == REQUIRED_TOPIC_COUNTS
    assert bags["cells"][0]["bags"]["bag_base"]["ok"] is True

    meta = json.loads((tmp_path / "meta.json").read_text())
    assert meta["cell_count"] == 4
    assert meta["run_count"] == 4
    assert meta["condition_count"] == 2
    assert meta["reps"] == 1
    assert meta["backends"] == ["netem"]
    assert meta["git_shas"] == ["0" * 40]
    assert meta["max_load_avg"] == 2.0
    assert meta["docker_stats"]["max_cpu_pct"] == 42.0
    assert meta["docker_stats"]["max_mem_mib"] == 512.0
    assert meta["docker_stats"]["containers"] == ["rl-test-rover-1"]


def test_cells_with_a_router_restart_are_named(tmp_path: Path) -> None:
    """``tuned`` starts a stuck router again and ``baseline`` doesn't, so say when it did."""
    for profile in ("baseline", "tuned"):
        make_cell(tmp_path, condition_id="c01_l5_d100", profile=profile)
    assert analysis.analyze(tmp_path)["meta"]["router_restarts"] == {}
    assert "Router restarts: none." in (tmp_path / "report.md").read_text()

    cell = tmp_path / "c01_l5_d100" / "tuned" / "rep01"
    for side, events in {
        "rover": ["session_lost", "router_restarted"],
        "base": ["router_restarted"],
    }.items():
        lines = [json.dumps({"event": event, "t_ns": 1}) + "\n" for event in events]
        (cell / side / "zenoh_events.jsonl").write_text("".join(lines))

    assert analysis.analyze(tmp_path)["meta"]["router_restarts"] == {"c01_l5_d100/tuned#1": 2}
    assert "Router restarts: 2, in c01_l5_d100/tuned#1 (2)." in (tmp_path / "report.md").read_text()


def test_analyze_skips_cells_without_done_marker(tmp_path: Path) -> None:
    make_cell(tmp_path, condition_id="c01_l5_d100", profile="tuned", done=True)
    make_cell(tmp_path, condition_id="c02_l10_d100_r2000", profile="tuned", done=False)

    rows = analysis.analyze(tmp_path)["rows"]

    assert [row.condition_id for row in rows] == ["c01_l5_d100"]


def test_analyze_without_cells_raises(tmp_path: Path) -> None:
    with pytest.raises(ValueError, match="no completed cells"):
        analysis.analyze(tmp_path)


def test_main_prints_completion(tmp_path: Path, capsys: pytest.CaptureFixture) -> None:
    make_cell(tmp_path)

    code = analysis.main(directory=str(tmp_path))

    out = capsys.readouterr().out
    assert code == 0
    assert out.startswith("ANALYZE COMPLETE: 1 cells")
    assert "summary.csv" in out


def test_analyze_writes_the_realism_tables_only_for_traces(tmp_path: Path) -> None:
    """The gates and the report of phase 4 start from these files."""
    fixed, traces = tmp_path / "fixed", tmp_path / "traces"
    make_cell(fixed, condition_id="c01_l5_d100", profile="tuned", load_avg=2.0)
    for profile in ("baseline", "tuned"):
        steps = steps_from([(10, 0, 2000)])
        write_cell(traces, "t", steps, latency_ms=lambda step: 110.0, profile=profile)

    assert analysis.main(directory=str(fixed)) == 0
    assert analysis.main(directory=str(traces)) == 0

    assert not list(fixed.glob("*_realism.csv"))
    assert list(pd.read_csv(traces / "summary_realism.csv")["profile"]) == ["baseline", "tuned"]
    assert (traces / "windows_realism.csv").is_file()
