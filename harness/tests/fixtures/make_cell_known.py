"""Generate the deterministic known-answer 30 s cell fixture."""

import argparse
import json
from pathlib import Path

import numpy as np
from rover_link_harness.schemas import STREAMS

T_START_NS = 1_700_000_000_000_000_000
WARMUP_NS = 5_000_000_000
DURATION_NS = 30_000_000_000
T_WARM_NS = T_START_NS + WARMUP_NS
T_END_NS = T_WARM_NS + DURATION_NS
GRACE_NS = 2_200_000_000
FPS = 15.0

FIXTURE_DIR = Path(__file__).resolve().parent
DEFAULT_OUT = FIXTURE_DIR / "cell_known"
TC_READBACK = FIXTURE_DIR / "tc" / "netem_delay_loss_rate.json"

TELEOP_INTERVAL_NS = 50_000_000
TELEMETRY_INTERVAL_NS = 100_000_000
HEARTBEAT_INTERVAL_NS = 100_000_000
LINK_QUALITY_INTERVAL_NS = 500_000_000
LATENCY_PATTERN_MS = (100.0, 110.0, 120.0, 130.0, 140.0)

TELEOP_DROPPED = set(range(251, 261)) | {110, 150, 210, 350, 420, 500, 550, 610}
TELEOP_DUPLICATES = (101, 200, 300, 400, 600)
TELEOP_PHANTOMS = (9001, 9002, 9003)
TELEOP_GRACE_SEQS = set(range(691, 701))

TELEMETRY_DROPPED = {seq for seq in range(1, 301) if seq % 10 == 0}
SCIENCE_CRC_FAIL_SEQ = 115
VIDEO_TOTAL_FRAMES = 449
VIDEO_MISSING_FRAMES = set(range(200, 206))
VIDEO_NON_DISPLAYABLE_FRAMES = set(range(206, 210))


def _frame_time_ns(frame_seq: int) -> int:
    return T_WARM_NS + (2 * frame_seq * 1_000_000_000 + 15) // 30


def _received_at(t_sent_ns: int, latency_ms: float) -> int:
    return t_sent_ns + int(latency_ms * 1_000_000)


def _teleop() -> tuple[list[dict], list[dict], list[float]]:
    warmup_tx = [
        {"seq": seq, "t_sent_ns": T_START_NS + (seq - 1) * TELEOP_INTERVAL_NS}
        for seq in range(1, 41)
    ]
    window_seqs = list(range(101, 701))
    window_tx = {seq: T_WARM_NS + (seq - 101) * TELEOP_INTERVAL_NS for seq in window_seqs}
    delivered = [seq for seq in window_seqs if seq not in TELEOP_DROPPED]

    rx: list[dict] = []
    for record in warmup_tx:
        rx.append(
            {
                "seq": record["seq"],
                "t_sent_ns": record["t_sent_ns"],
                "t_recv_ns": record["t_sent_ns"] + 5_000_000_000,
                "stale": False,
            }
        )

    latencies_ms: list[float] = []
    for index, seq in enumerate(delivered):
        t_sent_ns = window_tx[seq]
        if seq in TELEOP_GRACE_SEQS:
            t_recv_ns = T_END_NS + 50_000_000 + (seq - 691) * 100_000_000
        else:
            latency_ms = LATENCY_PATTERN_MS[index % len(LATENCY_PATTERN_MS)]
            t_recv_ns = _received_at(t_sent_ns, latency_ms)
        latencies_ms.append((t_recv_ns - t_sent_ns) / 1_000_000)
        rx.append(
            {
                "seq": seq,
                "t_sent_ns": t_sent_ns,
                "t_recv_ns": t_recv_ns,
                "stale": False,
            }
        )

    by_seq = {record["seq"]: record for record in rx}
    for seq in TELEOP_DUPLICATES:
        rx.append(dict(by_seq[seq]))

    for index, seq in enumerate(TELEOP_PHANTOMS):
        t_sent_ns = T_WARM_NS + 1_000_000_000 + index * 100_000_000
        rx.append(
            {
                "seq": seq,
                "t_sent_ns": t_sent_ns,
                "t_recv_ns": _received_at(t_sent_ns, 100.0),
                "stale": False,
            }
        )

    tx = list(warmup_tx)
    tx.extend({"seq": seq, "t_sent_ns": t_sent_ns} for seq, t_sent_ns in window_tx.items())
    tx.extend(
        {"seq": seq, "t_sent_ns": T_END_NS + (seq - 700) * TELEOP_INTERVAL_NS}
        for seq in range(701, 706)
    )
    return tx, rx, latencies_ms


def _telemetry() -> tuple[list[dict], list[dict]]:
    warmup_tx = [
        {
            "seq": seq,
            "t_sent_ns": T_START_NS + (seq - 1001) * TELEMETRY_INTERVAL_NS,
            "bytes": 512,
            "tier_hz": 10.0,
        }
        for seq in range(1001, 1051)
    ]
    window_tx = [
        {
            "seq": seq,
            "t_sent_ns": T_WARM_NS + (seq - 1) * TELEMETRY_INTERVAL_NS,
            "bytes": 512,
            "tier_hz": 10.0,
        }
        for seq in range(1, 301)
    ]
    after_tx = [
        {
            "seq": seq,
            "t_sent_ns": T_END_NS + (seq - 300) * TELEMETRY_INTERVAL_NS,
            "bytes": 512,
            "tier_hz": 10.0,
        }
        for seq in range(301, 306)
    ]

    rx = [
        {
            "seq": record["seq"],
            "t_sent_ns": record["t_sent_ns"],
            "t_recv_ns": record["t_sent_ns"] + TELEMETRY_INTERVAL_NS,
        }
        for record in window_tx
        if record["seq"] not in TELEMETRY_DROPPED
    ]
    return warmup_tx + window_tx + after_tx, rx


def _science() -> tuple[list[dict], list[dict]]:
    warmup_tx = [
        {"seq": seq, "t_sent_ns": T_START_NS + (seq - 1) * 1_000_000_000, "bytes": 32768}
        for seq in range(1, 6)
    ]
    window_tx = [
        {"seq": seq, "t_sent_ns": T_WARM_NS + (seq - 101) * 1_000_000_000, "bytes": 32768}
        for seq in range(101, 131)
    ]
    after_tx = [
        {"seq": seq, "t_sent_ns": T_END_NS + (seq - 130) * 1_000_000_000, "bytes": 32768}
        for seq in range(131, 133)
    ]

    rx = [
        {
            "seq": record["seq"],
            "t_sent_ns": record["t_sent_ns"],
            "t_recv_ns": record["t_sent_ns"] + 200_000_000,
            "crc_ok": record["seq"] != SCIENCE_CRC_FAIL_SEQ,
        }
        for record in window_tx
    ]
    return warmup_tx + window_tx + after_tx, rx


def _heartbeat() -> list[dict]:
    warmup = [
        {
            "seq": seq,
            "t_sent_ns": T_START_NS + (seq - 1001) * HEARTBEAT_INTERVAL_NS,
            "t_recv_ns": T_START_NS + (seq - 1001) * HEARTBEAT_INTERVAL_NS + 100_000_000,
        }
        for seq in range(1001, 1051)
    ]
    window = [
        {
            "seq": seq,
            "t_sent_ns": T_WARM_NS + (seq - 1) * HEARTBEAT_INTERVAL_NS,
            "t_recv_ns": T_WARM_NS + (seq - 1) * HEARTBEAT_INTERVAL_NS + 100_000_000,
        }
        for seq in range(1, 301)
        if seq % 20 != 0
    ]
    after = [
        {
            "seq": seq,
            "t_sent_ns": T_END_NS + (seq - 300) * HEARTBEAT_INTERVAL_NS,
            "t_recv_ns": T_END_NS + (seq - 300) * HEARTBEAT_INTERVAL_NS + 100_000_000,
        }
        for seq in range(301, 306)
    ]
    return warmup + window + after


def _video() -> tuple[list[dict], list[dict], list[int], float, float, float]:
    tx: list[dict] = []
    rx: list[dict] = []
    displayable_recv_ns: list[int] = []

    for frame_seq in range(VIDEO_TOTAL_FRAMES):
        frame_ns = _frame_time_ns(frame_seq)
        keyframe = frame_seq % 15 == 0
        tx.append(
            {
                "frame_seq": frame_seq,
                "t_capture_ns": frame_ns,
                "t_sent_ns": frame_ns + 5_000_000,
                "bytes": 16667,
                "keyframe": keyframe,
                "bitrate_kbps": 2000,
                "codec": "h264",
            }
        )
        if frame_seq in VIDEO_MISSING_FRAMES:
            continue
        t_recv_ns = frame_ns + 100_000_000
        displayable = frame_seq not in VIDEO_NON_DISPLAYABLE_FRAMES
        if displayable:
            displayable_recv_ns.append(t_recv_ns)
        rx.append(
            {
                "frame_seq": frame_seq,
                "t_recv_ns": t_recv_ns,
                "t_decoded_ns": t_recv_ns + 10_000_000,
                "decode_ok": True,
                "displayable": displayable,
                "keyframe": keyframe,
            }
        )

    frame_interval_ns = 1_000_000_000 / FPS
    stall_gaps = [
        later - earlier
        for earlier, later in zip(displayable_recv_ns, displayable_recv_ns[1:], strict=False)
        if later - earlier > 3.0 * frame_interval_ns
    ]
    stall_pct = 100.0 * sum(gap - frame_interval_ns for gap in stall_gaps) / (T_END_NS - T_WARM_NS)
    stalls_per_min = len(stall_gaps) / ((T_END_NS - T_WARM_NS) / 60_000_000_000)
    displayable_fps = len(displayable_recv_ns) / ((T_END_NS - T_WARM_NS) / 1_000_000_000)
    return tx, rx, displayable_recv_ns, stall_pct, stalls_per_min, displayable_fps


def _link_quality(side: str) -> list[dict]:
    return [
        {
            "side": side,
            "t_ns": T_WARM_NS + index * LINK_QUALITY_INTERVAL_NS,
            "rtt_p50_ms": 200.0,
            "rtt_p95_ms": 220.0,
            "probe_loss_pct": 0.0,
            "rx_kbps": 2500.0,
            "rssi_dbm": -70.0,
            "rssi_source": "simulated",
        }
        for index in range(60)
    ]


def _bitrate() -> list[dict]:
    return [
        {
            "t_ns": T_WARM_NS + index * 1_000_000_000,
            "bitrate_kbps": 2000,
            "reason": "steady",
        }
        for index in range(30)
    ]


def _estop_events() -> list[dict]:
    return [
        {"event": "failsafe_engaged", "t_ns": T_START_NS + 1_000_000_000},
        {"event": "failsafe_rearmed", "t_ns": T_START_NS + 2_000_000_000},
    ]


def _write_jsonl(path: Path, records: list[dict]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    text = "".join(json.dumps(record, sort_keys=True) + "\n" for record in records)
    path.write_text(text)


def _write_json(path: Path, payload: dict) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(payload, indent=2, sort_keys=True) + "\n")


def build(out_dir: Path) -> None:
    teleop_tx, teleop_rx, teleop_latencies = _teleop()
    telemetry_tx, telemetry_rx = _telemetry()
    science_tx, science_rx = _science()
    heartbeat_rx = _heartbeat()
    video_tx, video_rx, displayable_recv_ns, stall_pct, stalls_per_min, displayable_fps = _video()

    rover_streams = {
        "teleop_rx.jsonl": teleop_rx,
        "heartbeat_rx.jsonl": heartbeat_rx,
        "telemetry_tx.jsonl": telemetry_tx,
        "science_tx.jsonl": science_tx,
        "video_tx.jsonl": video_tx,
        "bitrate.jsonl": _bitrate(),
        "link_quality.jsonl": _link_quality("rover"),
        "estop_events.jsonl": _estop_events(),
        "zenoh_events.jsonl": [],
    }
    base_streams = {
        "teleop_tx.jsonl": teleop_tx,
        "telemetry_rx.jsonl": telemetry_rx,
        "science_rx.jsonl": science_rx,
        "video_rx.jsonl": video_rx,
        "link_quality.jsonl": _link_quality("base"),
        "zenoh_events.jsonl": [],
    }
    assert set(rover_streams) | set(base_streams) == set(STREAMS)

    for name, records in rover_streams.items():
        _write_jsonl(out_dir / "rover" / name, records)
    for name, records in base_streams.items():
        _write_jsonl(out_dir / "base" / name, records)

    tc_readback = json.loads(TC_READBACK.read_text())
    condition = {
        "condition_id": "c03_l20_d100_r2000",
        "profile": "tuned",
        "rep": 1,
        "params": {
            "loss_pct": 20.0,
            "loss_model": "bernoulli",
            "ge": None,
            "delay_ms": 100,
            "jitter_ms": 0,
            "rate_kbit": 2000,
            "limit_pkts": None,
        },
        "readback": {"rover": tc_readback, "base": tc_readback},
        "t_start_ns": T_START_NS,
        "t_warm_ns": T_WARM_NS,
        "t_end_ns": T_END_NS,
        "backend": "netem",
        "git_sha": "0" * 40,
        "image_id": "sha256:" + "0" * 64,
        "seed": 42,
    }
    _write_json(out_dir / "condition.json", condition)

    expected = {
        "teleop_p50_ms": float(np.percentile(teleop_latencies, 50, method="linear")),
        "teleop_p95_ms": float(np.percentile(teleop_latencies, 95, method="linear")),
        "teleop_delivery": len(teleop_latencies) / 600,
        "telemetry_delivery": len(telemetry_rx) / 300,
        "science_delivery": len(science_rx) / 30,
        "science_crc_fail": sum(1 for record in science_rx if not record["crc_ok"]),
        "video_stall_pct": stall_pct,
        "video_stalls_per_min": stalls_per_min,
        "video_displayable_fps": displayable_fps,
        "rtt_p50_ms": 200.0,
        "_derivation": {
            "window": (
                f"t_start={T_START_NS}, t_warm={T_WARM_NS}, t_end={T_END_NS} "
                f"(30 s measured), grace={GRACE_NS} ns."
            ),
            "teleop": (
                "20 Hz from t_warm to t_end (seq 101-700, 600 sent). Dropped 18: "
                "contiguous 251-260 and 110,150,210,350,420,500,550,610; "
                "582 delivered = 0.97. Warm-up seq 1-40 (5 s latency) and 5 sends "
                "after t_end are outside the window. 5 duplicate receipts "
                "(101,200,300,400,600) and 3 never-sent seqs (9001-9003) are ignored. "
                "The 10 sends in the final second (691-700) arrive after t_end but "
                "inside the 2.2 s grace and count as delivered. Latencies repeat "
                "(100,110,120,130,140) ms; the final 10 have 550-1000 ms, still "
                "below the p95 position. Strictly increasing seq order is the "
                "delivery order used for the latency pattern."
            ),
            "telemetry": (
                "10 Hz, seq 1-300 sent in the window; every seq divisible by 10 was "
                "dropped, so 270/300 = 0.9 delivered."
            ),
            "science": (
                "1 Hz, seq 101-130 all delivered; seq 115 has crc_ok=false, so "
                "science_crc_fail=1 and science_delivery=1.0."
            ),
            "video": (
                "15 fps, frames 0-448 at 1/15 s. Frames 200-205 are missing, and "
                "frames 206-209 stay non-displayable until keyframe 210. The only "
                "stall is the gap from displayable frame 199 to 210: 11 frame "
                "intervals, so stall time = 10 * T = 0.6666667 s, stall_pct = "
                "100 * 0.6666667 / 30 = 2.2222%. 439 displayable frames over 30 s "
                "gives 14.6333 fps; one stall in 0.5 min gives 2.0 stalls/min."
            ),
            "link_quality": "2 Hz for both sides with constant rtt_p50_ms=200.0.",
            "estop_events": (
                "One engaged/rearmed pair at t_start+1 s and +2 s, during warm-up, "
                "so it is outside the measured window. zenoh_events is empty."
            ),
            "readback": (
                "condition.json embeds the recorded tc -j qdisc show sample from "
                "harness/tests/fixtures/tc/netem_delay_loss_rate.json for both sides."
            ),
        },
    }
    _write_json(out_dir / "expected.json", expected)


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, default=DEFAULT_OUT)
    args = parser.parse_args()
    build(args.out)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
