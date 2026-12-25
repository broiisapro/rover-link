"""The analysis of trace and scenario cells, on cells whose answers are known."""

from __future__ import annotations

import json
import math
import sys
from pathlib import Path

import pytest
from rover_link_harness.metrics import stall_stats
from rover_link_harness.realism import analysis
from rover_link_harness.realism.analysis import (
    FAILSAFE_TIMEOUT_MS,
    analyze,
    analyze_cell,
    judge_failsafe,
    stalled_ms,
)
from rover_link_harness.schemas import SUMMARY_COLUMNS
from rover_link_harness.traces.manifest import REPO_ROOT

sys.path.insert(0, str(Path(__file__).parent / "fixtures" / "realism"))
from make_cells import MS, T_ZERO_NS, steps_from, write_cell  # noqa: E402

# 30 s: a good link, a slow one, and from 20 to 23 s none at all.
DRIVE = steps_from([(10, 0, 4000), (10, 10, 1000), (3, 100, 200), (7, 0, 4000)])


def by_rate(step):
    if step.is_outage:
        return None
    return 120.0 if step.rate_kbit == 4000 else 300.0


def test_a_cell_has_the_usual_columns_and_the_new_ones(tmp_path):
    cell = write_cell(tmp_path, "t", DRIVE, latency_ms=by_rate, failsafe_s=[(20.7, 24.2)])
    row, _ = analyze_cell(cell)
    assert list(row.model_dump())[: len(SUMMARY_COLUMNS)] == list(SUMMARY_COLUMNS)
    assert (row.trace_id, row.mobility_mode, row.min_kbit, row.max_kbit) == ("t", "car", 200, 4000)
    # 10 s at 0 %, 10 s at 10 %, 3 s at 100 %, 7 s at 0 %.
    assert row.loss_pct == pytest.approx((10 * 10 + 3 * 100) / 30)
    assert row.rate_kbit == round((17 * 4000 + 10 * 1000) / 27)
    assert (row.loss_model, row.delay_ms, row.duration_s) == ("schedule", 100, 30)
    assert row.teleop_delivery == pytest.approx(0.9)
    assert row.teleop_p95_ms == pytest.approx(300)
    assert (row.outage_windows, row.long_outages) == ("20-23", 1)
    assert (row.failsafe_missed, row.failsafe_false_trips) == (0, 0)
    assert (row.player_ok, row.readback_ok, row.bag_ok, row.contended) == (True, True, True, False)


def test_windows_carry_the_link_and_what_was_measured(tmp_path):
    cell = write_cell(tmp_path, "t", DRIVE, latency_ms=by_rate)
    _, (good, slow, broken) = analyze_cell(cell)
    assert [(w.start_ms, w.end_ms) for w in (good, slow, broken)] == [
        (0, 10_000),
        (10_000, 20_000),
        (20_000, 30_000),
    ]
    assert [w.teleop_p95_ms for w in (good, slow, broken)] == pytest.approx([120, 300, 120])
    assert [w.teleop_delivery for w in (good, slow, broken)] == pytest.approx([1, 1, 0.7])
    assert [w.outage_share for w in (good, slow, broken)] == pytest.approx([0, 0, 0.3])
    assert [w.rate_kbit for w in (good, slow, broken)] == pytest.approx([4000, 1000, 4000])
    assert (good.video_stall_pct, slow.video_stall_pct) == pytest.approx((0, 0), abs=1e-6)
    assert broken.video_stall_pct == pytest.approx(30, abs=0.7)


@pytest.mark.parametrize(
    ("late", "ok", "expected_ok", "expected_ms"),
    [
        ({"rover": 3.0, "base": 9.0}, True, True, 9.0),
        ({"rover": 9.0, "base": 3.0}, False, False, 9.0),
    ],
)
def test_the_worse_player_counts(tmp_path, late, ok, expected_ok, expected_ms):
    cell = write_cell(tmp_path, "t", DRIVE, latency_ms=by_rate, late_ms=late, player_ok=ok)
    row, _ = analyze_cell(cell)
    assert (row.player_ok, row.player_late_p95_ms) == (expected_ok, expected_ms)


@pytest.mark.parametrize("side", ["rover", "base"])
@pytest.mark.parametrize("damage", ["missing", "cut off", "not ok"])
def test_one_bad_player_log_is_enough(tmp_path, side, damage):
    cell = write_cell(tmp_path, "t", DRIVE, latency_ms=by_rate)
    log = cell / side / "player_log.jsonl"
    lines = log.read_text().splitlines()
    if damage == "missing":
        log.unlink()
    elif damage == "cut off":
        log.write_text("\n".join([*lines[:-1], lines[-1][:20]]))
    else:
        log.write_text(
            "\n".join([*lines[:-1], json.dumps({**json.loads(lines[-1]), "player_ok": False})])
        )
    row, _ = analyze_cell(cell)
    assert row.player_ok is False
    assert math.isnan(row.player_late_p95_ms) is (damage != "not ok")


def events(*held):
    found = []
    for since, until in held:
        found.append({"event": "failsafe_engaged", "t_ns": T_ZERO_NS + round(since * 1000) * MS})
        if until is not None:
            found.append(
                {"event": "failsafe_rearmed", "t_ns": T_ZERO_NS + round(until * 1000) * MS}
            )
    return found


@pytest.mark.parametrize(
    ("held", "missed"),
    [
        ([], 1),
        ([(20.6, 24.1)], 0),
        ([(20.6, None)], 0),
        ([(18, 19.9)], 1),  # let go before the outage began
        ([(18, 20.1)], 1),  # let go by the last heartbeat before it
        ([(18, 20.2)], 0),  # held already, and into the outage
        ([(23.05, 24)], 0),  # its end takes 100 ms to be noticed
        ([(23.2, 24)], 1),
    ],
)
def test_an_outage_without_the_failsafe_is_missed(held, missed):
    assert judge_failsafe(DRIVE, 30, events(*held), T_ZERO_NS)[:2] == (1, missed)


def test_only_outages_of_a_second_count():
    steps = steps_from([(5, 0, 1000), (0.9, 100, 200), (5, 0, 1000), (1, 100, 200), (5, 0, 1000)])
    assert judge_failsafe(steps, 16.9, events((11.6, 13)), T_ZERO_NS) == (1, 0, 0)
    assert judge_failsafe(steps, 16.9, [], T_ZERO_NS) == (1, 1, 0)


@pytest.mark.parametrize(
    ("at_s", "false_trips"),
    [
        (5, 1),
        (15, 1),  # 10 % loss is no reason
        (20.7, 0),
        (23.5, 0),  # the outage ended half a second ago
        (24.2, 1),
        (-1, 1),  # began in the warm-up and never let go
        (31, 0),  # after measuring
    ],
)
def test_a_trip_needs_a_reason(at_s, false_trips):
    assert judge_failsafe(DRIVE, 30, events((at_s, None)), T_ZERO_NS)[2] == false_trips


@pytest.mark.parametrize(("loss", "false_trips"), [(49.9, 1), (50, 0)])
def test_half_of_the_packets_lost_is_a_reason(loss, false_trips):
    steps = steps_from([(5, 0, 1000), (2, loss, 1000), (5, 0, 1000)])
    assert judge_failsafe(steps, 12, events((7, 9)), T_ZERO_NS)[2] == false_trips


def test_the_loss_counts_while_the_missing_heartbeats_were_sent():
    """A trip comes half a second after them, plus the delay of 100 ms."""
    # Heavy loss trips the failsafe at once; a second of it doesn't have to pass.
    steps = steps_from([(5, 0, 1000), (3, 99, 1000), (5, 0, 1000)])
    for at_s, false_trips in ((5.3, 1), (5.4, 0), (5.6, 0), (8.3, 0), (8.4, 1)):
        found = judge_failsafe(steps, 13, events((at_s, at_s + 1)), T_ZERO_NS)[2]
        assert found == false_trips, at_s
    # The mean counts, not the worst step.
    steps = steps_from([(5, 0, 1000), (0.1, 99, 1000), (5, 0, 1000)])
    assert judge_failsafe(steps, 10, events((5.5, 7)), T_ZERO_NS)[2] == 1
    # A short outage is a reason by itself, for a second.
    steps = steps_from([(5, 0, 1000), (0.1, 100, 200), (5, 0, 1000)])
    for at_s, false_trips in ((6.0, 0), (6.2, 1)):
        assert judge_failsafe(steps, 10, events((at_s, 8)), T_ZERO_NS)[2] == false_trips, at_s


def test_the_timeout_is_the_rovers():
    source = REPO_ROOT / "ros_ws/src/rover_sim/rover_sim/watchdog.py"
    assert f"timeout_ns: int = {FAILSAFE_TIMEOUT_MS}_000_000" in source.read_text()


def test_a_failsafe_that_lets_go_as_the_outage_begins_has_missed_it():
    """The last heartbeat sent before the outage arrives 100 ms into it."""
    steps = steps_from([(5, 0, 1000), (2, 100, 200), (5, 0, 1000)])
    for until_s, missed in ((5.05, 1), (5.1, 1), (5.2, 0)):
        assert judge_failsafe(steps, 12, events((4, until_s)), T_ZERO_NS)[1] == missed, until_s


def test_what_nobody_logged_stays_empty(tmp_path):
    calm = steps_from([(10, 0, 2000)])
    logs = ["base/video_rx.jsonl", "rover/estop_events.jsonl"]
    cell = write_cell(tmp_path, "t", calm, latency_ms=lambda step: 110.0, without=logs)
    row, windows = analyze_cell(cell)
    assert (row.failsafe_missed, row.failsafe_false_trips) == (None, None)
    assert math.isnan(row.video_stall_pct)
    assert [math.isnan(window.video_stall_pct) for window in windows] == [True]
    # A receiver that ran and showed nothing is another matter: that is a stall.
    dead = write_cell(tmp_path, "dead", calm, latency_ms=lambda step: None)
    assert analyze_cell(dead)[1][0].video_stall_pct == pytest.approx(99.3, abs=0.1)


def test_a_trip_that_ended_in_the_warm_up_does_not_count():
    assert judge_failsafe(DRIVE, 30, events((-4, -3)), T_ZERO_NS)[2] == 0


def test_a_warm_up_under_heavy_loss_explains_a_trip():
    steps = steps_from([(5, 80, 1000), (5, 0, 1000)])
    assert judge_failsafe(steps, 10, events((-1, 6.5)), T_ZERO_NS)[2] == 0


FRAME = 1000 / 15


def test_a_gap_over_two_windows_counts_in_both():
    shown = [n * FRAME for n in range(300) if not 120 <= n < 180]
    first, second = (stalled_ms(shown, a, a + 10_000, 20_000) for a in (0, 10_000))
    # The last frame before the gap is shown until 8000 ms, the next one is at 12000.
    assert (first, second) == (pytest.approx(2000), pytest.approx(2000))


def test_stalls_agree_with_the_metric_for_a_whole_run():
    shown = [n * FRAME for n in range(450) if not (100 <= n < 104 or 200 <= n < 203 or n == 300)]
    records = [
        {"frame_seq": n, "t_recv_ns": T_ZERO_NS + round(at * MS), "displayable": True}
        for n, at in enumerate(shown)
    ]
    whole = stall_stats(records, T_ZERO_NS, T_ZERO_NS + 30_000 * MS)
    windows = [stalled_ms(shown, a, a + 10_000, 30_000) for a in (0, 10_000, 20_000)]
    assert whole.pct > 0
    assert 100 * sum(windows) / 30_000 == pytest.approx(whole.pct, abs=1e-3)


@pytest.mark.parametrize("what", ["encoder starts again", "only thumbnails go on"])
def test_the_windows_count_the_same_frames_as_the_run(tmp_path, what):
    calm = steps_from([(30, 0, 2000)])
    cell = write_cell(tmp_path, "t", calm, latency_ms=lambda step: 110.0)
    path = cell / "base" / "video_rx.jsonl"
    frames = [json.loads(line) for line in path.read_text().splitlines()]
    at = [(frame["t_recv_ns"] - T_ZERO_NS) / 1e9 for frame in frames]
    if what == "encoder starts again":
        first = frames[next(n for n, s in enumerate(at) if s >= 10)]["frame_seq"]
        changes = [{"frame_seq": f["frame_seq"] - first} for f in frames]
        expected = [0, 0, 0]
    else:
        changes = [{"stream": "thumbnail"}] * len(frames)
        expected = [0, 99, 100]
    frames = [f | new if s >= 10 else f for f, new, s in zip(frames, changes, at, strict=True)]
    path.write_text("".join(json.dumps(frame) + "\n" for frame in frames))

    row, windows = analyze_cell(cell)
    stalls = [window.video_stall_pct for window in windows]
    assert stalls == pytest.approx(expected, abs=1.5)
    assert sum(stalls) / 3 == pytest.approx(row.video_stall_pct, abs=0.5)


def test_a_picture_that_never_comes_back_stands_still():
    shown = [n * FRAME for n in range(150)]
    assert stalled_ms(shown, 0, 10_000, 30_000) == pytest.approx(0, abs=1)
    assert stalled_ms(shown, 20_000, 30_000, 30_000) == 10_000
    assert stalled_ms([], 0, 10_000, 30_000) == pytest.approx(10_000, rel=0.01)


def test_files_and_reading_them_back(tmp_path):
    calm = steps_from([(10, 0, 2000)])
    write_cell(tmp_path, "calm", calm, latency_ms=lambda step: 110.0)
    write_cell(tmp_path, "t", DRIVE, latency_ms=by_rate, profile="baseline")
    (tmp_path / "c00" / "tuned" / "rep01").mkdir(parents=True)
    (tmp_path / "c00" / "tuned" / "rep01" / "done.marker").write_text("")  # a fixed condition
    unfinished = write_cell(tmp_path, "cut", calm, latency_ms=lambda step: 110.0)
    (unfinished / "done.marker").unlink()

    rows, windows = analyze(tmp_path)
    assert [(row.condition_id, row.profile) for row in rows] == [
        ("calm", "tuned"),
        ("t", "baseline"),
    ]
    assert len(windows) == 1 + 3

    read, read_windows = analysis.load(tmp_path)
    assert [row["outage_windows"] for row in read] == ["", "20-23"]
    assert read[0]["player_ok"] is True
    assert [w["teleop_p95_ms"] for w in read_windows] == pytest.approx([110, 120, 300, 120])


def test_published_results_need_no_cells(tmp_path):
    write_cell(tmp_path / "raw", "t", DRIVE, latency_ms=by_rate)
    analyze(tmp_path / "raw")
    published = tmp_path / "published"
    published.mkdir()
    for name in (analysis.SUMMARY_FILE, analysis.WINDOWS_FILE):
        (published / name).write_bytes((tmp_path / "raw" / name).read_bytes())
    rows, windows = analysis.load(published)
    assert (len(rows), len(windows)) == (1, 3)
    (published / analysis.WINDOWS_FILE).unlink()
    with pytest.raises(ValueError, match="windows_realism.csv"):
        analysis.load(published)
    with pytest.raises(ValueError, match="no completed trace"):
        analyze(published)


def test_old_files_are_made_again_when_the_cells_are_there(tmp_path):
    write_cell(tmp_path, "t", DRIVE, latency_ms=by_rate)
    analyze(tmp_path)
    write_cell(tmp_path, "t", DRIVE, latency_ms=by_rate, rep=2)
    assert len(analysis.load(tmp_path)[0]) == 2
