import json
import math
import shutil
from pathlib import Path

import numpy as np
import pytest
from rover_link_harness import metrics

FIXTURES = Path(__file__).resolve().parent / "fixtures"
CELL_KNOWN = FIXTURES / "cell_known"

T_LO_NS = 1_000_000_000
T_HI_NS = 2_000_000_000


def test_read_jsonl_skips_a_truncated_final_line(tmp_path: Path) -> None:
    path = tmp_path / "stream.jsonl"
    path.write_text('{"a": 1}\n{"a": 2}\n{"a": 3, "tr')

    assert metrics._read_jsonl(path) == [{"a": 1}, {"a": 2}]


def test_read_jsonl_rejects_a_malformed_middle_line(tmp_path: Path) -> None:
    path = tmp_path / "stream.jsonl"
    path.write_text('{"a": 1}\nnot json\n{"a": 3}\n')

    with pytest.raises(json.JSONDecodeError):
        metrics._read_jsonl(path)


def read_jsonl(path: Path) -> list[dict]:
    if not path.exists():
        return []
    return [json.loads(line) for line in path.read_text().splitlines() if line.strip()]


def cell_window(cell: Path) -> tuple[int, int]:
    condition = json.loads((cell / "condition.json").read_text())
    return condition["t_warm_ns"], condition["t_end_ns"]


def teleop_pair() -> tuple[list[dict], list[dict]]:
    tx = [{"seq": seq, "t_sent_ns": T_LO_NS + seq * 100_000_000} for seq in range(10)]
    rx = []
    for seq in range(10):
        t_recv_ns = tx[seq]["t_sent_ns"] + 10_000_000
        if seq == 9:
            t_recv_ns = 2_500_000_000
        rx.append(
            {"seq": seq, "t_sent_ns": tx[seq]["t_sent_ns"], "t_recv_ns": t_recv_ns, "stale": False}
        )
    return tx, rx


def test_window_is_inclusive_on_both_edges() -> None:
    records = [
        {"t_sent_ns": 99},
        {"t_sent_ns": 100},
        {"t_sent_ns": 150},
        {"t_sent_ns": 200},
        {"t_sent_ns": 201},
    ]

    assert metrics.window(records, 100, 200) == records[1:4]
    assert metrics.window(records, 100, 200, key="t_sent_ns") == records[1:4]


def test_teardown_tail_not_counted_as_loss() -> None:
    tx, rx = teleop_pair()
    tx.extend({"seq": 100 + seq, "t_sent_ns": 2_100_000_000 + seq * 10_000_000} for seq in range(5))

    assert metrics.delivery_ratio(tx, rx, T_LO_NS, T_HI_NS) == 1.0

    latencies = metrics.latency_ms(tx, rx, T_LO_NS, T_HI_NS)
    assert len(latencies) == 10
    assert latencies[-1] == 600.0


def test_warmup_excluded() -> None:
    tx = [{"seq": seq, "t_sent_ns": 900_000_000 - seq * 1_000_000} for seq in range(5)]
    tx.extend({"seq": 10 + seq, "t_sent_ns": T_LO_NS + seq * 10_000_000} for seq in range(10))
    tx.extend({"seq": 100 + seq, "t_sent_ns": 2_100_000_000 + seq * 10_000_000} for seq in range(3))

    rx = [
        {
            "seq": seq,
            "t_sent_ns": 900_000_000 - seq * 1_000_000,
            "t_recv_ns": 900_000_000 - seq * 1_000_000 + 5_000_000,
            "stale": False,
        }
        for seq in range(5)
    ]
    rx.append({"seq": 4, "t_sent_ns": 896_000_000, "t_recv_ns": 1_050_000_000, "stale": False})
    rx.extend(
        {
            "seq": 10 + seq,
            "t_sent_ns": T_LO_NS + seq * 10_000_000,
            "t_recv_ns": T_LO_NS + seq * 10_000_000 + 20_000_000,
            "stale": False,
        }
        for seq in range(5)
    )

    assert metrics.delivery_ratio(tx, rx, T_LO_NS, T_HI_NS) == 0.5

    latencies = metrics.latency_ms(tx, rx, T_LO_NS, T_HI_NS)
    assert list(latencies) == [20.0] * 5


def test_delivery_ratio_dedup_and_unique_seq() -> None:
    tx = [{"seq": seq, "t_sent_ns": T_LO_NS + seq * 1_000_000} for seq in (1, 2, 3, 4)]
    rx = [
        {"seq": 1, "t_sent_ns": 1_001_000_000, "t_recv_ns": 1_100_000_000},
        {"seq": 1, "t_sent_ns": 1_001_000_000, "t_recv_ns": 1_130_000_000},
        {"seq": 2, "t_sent_ns": 1_002_000_000, "t_recv_ns": 1_101_000_000},
        {"seq": 2, "t_sent_ns": 1_002_000_000, "t_recv_ns": 1_140_000_000},
        {"seq": 3, "t_sent_ns": 1_003_000_000, "t_recv_ns": 1_102_000_000},
        {"seq": 9_001, "t_sent_ns": 1_500_000_000, "t_recv_ns": 1_600_000_000},
    ]

    assert metrics.delivery_ratio(tx, rx, T_LO_NS, T_HI_NS) == 0.75
    assert list(metrics.latency_ms(tx, rx, T_LO_NS, T_HI_NS)) == [99.0, 99.0, 99.0]


def test_percentile_known_values() -> None:
    x = np.array([10.0, 20.0, 30.0, 40.0])

    assert metrics.percentile(x, 0) == 10.0
    assert metrics.percentile(x, 25) == 17.5
    assert metrics.percentile(x, 50) == 25.0
    assert metrics.percentile(x, 95) == 38.5
    assert metrics.percentile(x, 100) == 40.0
    assert math.isnan(metrics.percentile(np.array([]), 50))


def test_nan_when_almost_nothing_delivered() -> None:
    tx = [{"seq": seq, "t_sent_ns": T_LO_NS + seq * 1_000_000} for seq in range(100)]
    barely = [
        {
            "seq": seq,
            "t_sent_ns": T_LO_NS + seq * 1_000_000,
            "t_recv_ns": T_LO_NS + seq * 1_000_000 + 100_000_000,
            "stale": False,
        }
        for seq in range(4)
    ]
    at_threshold = [
        {
            "seq": seq,
            "t_sent_ns": T_LO_NS + seq * 1_000_000,
            "t_recv_ns": T_LO_NS + seq * 1_000_000 + 100_000_000,
            "stale": False,
        }
        for seq in range(5)
    ]

    assert metrics.delivery_ratio(tx, barely, T_LO_NS, T_HI_NS) == 0.04
    assert len(metrics.latency_ms(tx, barely, T_LO_NS, T_HI_NS)) == 0
    assert math.isnan(metrics.percentile(metrics.latency_ms(tx, barely, T_LO_NS, T_HI_NS), 50))

    threshold_latencies = metrics.latency_ms(tx, at_threshold, T_LO_NS, T_HI_NS)
    assert len(threshold_latencies) == 5
    assert metrics.percentile(threshold_latencies, 50) == 100.0


def test_stall_pct_known_sequence() -> None:
    frame_interval_ns = 1_000_000_000 / 15
    video_rx = [
        {"frame_seq": seq, "t_recv_ns": int(seq * frame_interval_ns), "displayable": True}
        for seq in (0, 1, 2, 3)
    ]
    video_rx += [
        {"frame_seq": 4, "t_recv_ns": int(4 * frame_interval_ns), "displayable": False},
    ]
    video_rx += [
        {"frame_seq": 8, "t_recv_ns": int(8 * frame_interval_ns), "displayable": True},
    ]

    stall_gap_ns = int(8 * frame_interval_ns) - int(3 * frame_interval_ns)
    # The window ends right after the last frame, so there is no gap behind it.
    stats = metrics.stall_stats(video_rx, 0, 600_000_000)

    assert stats.pct == 100.0 * (stall_gap_ns - frame_interval_ns) / 600_000_000
    assert stats.per_min == 100.0
    assert stats.displayable_fps == pytest.approx(5 / 0.6)


def test_stall_stats_deduplicates_frames_and_ignores_decode_time() -> None:
    video_rx = [
        {"frame_seq": 0, "t_recv_ns": 0, "t_decoded_ns": 500, "displayable": True},
        {"frame_seq": 0, "t_recv_ns": 900, "t_decoded_ns": 950, "displayable": True},
        {
            "frame_seq": 1,
            "t_recv_ns": 100_000_000,
            "t_decoded_ns": 9_000_000_000,
            "displayable": True,
        },
    ]

    stats = metrics.stall_stats(video_rx, 0, 200_000_000)

    assert stats.displayable_fps == 10.0
    assert stats.pct == 0.0
    assert stats.per_min == 0.0


def frames_at(*seconds: float, displayable: bool = True) -> list[dict]:
    return [
        {"frame_seq": seq, "t_recv_ns": round(t * 1e9), "displayable": displayable}
        for seq, t in enumerate(seconds)
    ]


@pytest.mark.parametrize(
    ("seconds", "stalled_s", "stalls"),
    [
        # Two pictures in 30 s used to count as 0 % stalled.
        ((14.0, 14.1), 14.0 + 15.9, 2),
        ((29.9,), 29.9, 1),
        ((0.1,), 29.9, 1),
        # Up to three frame intervals at an edge are as normal as in the middle.
        ((0.19, *(0.25 + i / 15 for i in range(444)), 29.81), 0.0, 0),
    ],
)
def test_the_time_before_the_first_and_after_the_last_frame_counts(
    seconds, stalled_s, stalls
) -> None:
    stats = metrics.stall_stats(frames_at(*seconds), 0, 30_000_000_000)
    assert stats.pct == pytest.approx(100 * (stalled_s - stalls / 15) / 30)
    assert stats.per_min == 2 * stalls


def test_an_encoder_that_starts_again_counts_its_frames_from_one_again() -> None:
    """10 s of video, 2 s without, 18 s of video: the new frames are no copies."""
    video_rx = frames_at(*(i / 15 for i in range(150)))
    again = frames_at(*(12 + i / 15 for i in range(270)))
    assert again[0]["frame_seq"] == video_rx[0]["frame_seq"]
    copies = [
        record | {"t_recv_ns": record["t_recv_ns"] + 40_000_000} for record in video_rx + again
    ]

    stats = metrics.stall_stats(video_rx + again + copies, 0, 30_000_000_000)

    assert stats.per_min == 2
    assert stats.pct == pytest.approx(100 * 2 / 30, abs=0.1)
    assert stats.displayable_fps == pytest.approx(420 / 30)


def test_nothing_displayable_is_one_long_stall() -> None:
    stuck = frames_at(1.0, 2.0, displayable=False)
    before = frames_at(-2.0, -1.0)  # good pictures, but only during the warm-up
    for video_rx in (stuck, before):
        stats = metrics.stall_stats(video_rx, 0, 30_000_000_000)
        assert stats.pct == pytest.approx(100 * (30 - 1 / 15) / 30)
        assert (stats.per_min, stats.displayable_fps) == (2.0, 0.0)


def test_displayable_ns_is_the_first_arrival_of_each_frame_in_order() -> None:
    def frame(seq: int, t_ms: int, displayable: bool = True) -> dict:
        return {"frame_seq": seq, "t_recv_ns": t_ms * 1_000_000, "displayable": displayable}

    first, copy, bad, late = frame(1, 100), frame(1, 200), frame(2, 300, False), frame(3, 50)
    restarted = frame(1, 5_000)  # the same number long after: another frame

    arrived = metrics.displayable_ns([restarted, first, copy, bad, late])

    assert arrived == [50_000_000, 100_000_000, 5_000_000_000]


def test_stall_stats_nan_when_the_receiver_logged_nothing() -> None:
    """Then nobody knows whether there was a picture: the receiver may not have run."""
    stats = metrics.stall_stats([], 0, 1_000_000_000)

    assert math.isnan(stats.pct)
    assert math.isnan(stats.per_min)
    assert stats.displayable_fps == 0.0


def test_known_answer_cell_matches_expected() -> None:
    expected = json.loads((CELL_KNOWN / "expected.json").read_text())
    t_lo_ns, t_hi_ns = cell_window(CELL_KNOWN)

    teleop_tx = read_jsonl(CELL_KNOWN / "base" / "teleop_tx.jsonl")
    teleop_rx = read_jsonl(CELL_KNOWN / "rover" / "teleop_rx.jsonl")
    telemetry_tx = read_jsonl(CELL_KNOWN / "rover" / "telemetry_tx.jsonl")
    telemetry_rx = read_jsonl(CELL_KNOWN / "base" / "telemetry_rx.jsonl")
    science_tx = read_jsonl(CELL_KNOWN / "rover" / "science_tx.jsonl")
    science_rx = read_jsonl(CELL_KNOWN / "base" / "science_rx.jsonl")
    video_rx = read_jsonl(CELL_KNOWN / "base" / "video_rx.jsonl")
    link_quality = read_jsonl(CELL_KNOWN / "rover" / "link_quality.jsonl")

    teleop_latencies = metrics.latency_ms(teleop_tx, teleop_rx, t_lo_ns, t_hi_ns)
    science_latencies = metrics.latency_ms(science_tx, science_rx, t_lo_ns, t_hi_ns)
    stall = metrics.stall_stats(video_rx, t_lo_ns, t_hi_ns)
    rtt_samples = [
        record["rtt_p50_ms"]
        for record in metrics.window(link_quality, t_lo_ns, t_hi_ns, key="t_ns")
    ]

    assert metrics.percentile(teleop_latencies, 50) == expected["teleop_p50_ms"]
    assert metrics.percentile(teleop_latencies, 95) == expected["teleop_p95_ms"]
    assert (
        metrics.delivery_ratio(teleop_tx, teleop_rx, t_lo_ns, t_hi_ns)
        == expected["teleop_delivery"]
    )
    assert (
        metrics.delivery_ratio(telemetry_tx, telemetry_rx, t_lo_ns, t_hi_ns)
        == expected["telemetry_delivery"]
    )
    assert (
        metrics.delivery_ratio(science_tx, science_rx, t_lo_ns, t_hi_ns)
        == expected["science_delivery"]
    )
    assert len(science_latencies) == 30
    assert sum(1 for record in science_rx if not record["crc_ok"]) == expected["science_crc_fail"]
    assert stall.pct == expected["video_stall_pct"]
    assert stall.per_min == expected["video_stalls_per_min"]
    assert stall.displayable_fps == expected["video_displayable_fps"]
    assert metrics.percentile(np.array(rtt_samples), 50) == expected["rtt_p50_ms"]


@pytest.mark.parametrize(
    ("events", "trips"),
    [
        ([("engaged", -3)], 1),  # engaged in the warm-up and never released
        ([("engaged", -3), ("rearmed", 2), ("engaged", 4)], 2),
        ([("engaged", -3), ("rearmed", -1)], 0),
        ([("rearmed", -4), ("engaged", 1)], 1),
        ([("engaged", 0)], 1),
    ],
)
def test_a_failsafe_already_engaged_when_measuring_starts_is_a_trip(tmp_path, events, trips):
    cell = tmp_path / "cell"
    shutil.copytree(CELL_KNOWN, cell)
    warm_ns = json.loads((cell / "condition.json").read_text())["t_warm_ns"]
    records = [
        {"event": f"failsafe_{name}", "t_ns": warm_ns + round(at * 1e8)} for name, at in events
    ]
    path = cell / "rover" / "estop_events.jsonl"
    path.write_text("".join(json.dumps(record) + "\n" for record in records))
    assert metrics.summarize_cell(cell).failsafe_trips == trips
