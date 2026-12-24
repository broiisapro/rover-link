"""Generate a deterministic synthetic 12-cell quick-sweep tree.

The tree has the six quick-sweep conditions (PRD section 6) times the two
profiles, one repetition each, with designed stream values: teleop latency,
delivery fractions, science integrity, video stalls and RTT are fixed by
construction, the ``tc -j`` readback matches each condition, bags contain
messages on the required topics and ``host_stats.json`` reports an idle host.
No randomness is used, so two runs produce identical files.
"""

import argparse
import json
from pathlib import Path

from rover_link_harness.impair.netem import BURST_BYTES, DELAY_LINE_PKTS, queue_bytes

T_START_NS = 1_700_000_000_000_000_000
WARMUP_NS = 2_000_000_000
DURATION_NS = 10_000_000_000
T_WARM_NS = T_START_NS + WARMUP_NS
T_END_NS = T_WARM_NS + DURATION_NS
FPS = 15.0
FRAME_INTERVAL_NS = 1_000_000_000 / FPS
VIDEO_FRAMES = 150
VIDEO_RECV_DELAY_NS = 50_000_000
VIDEO_MISSING = {"tuned": set(range(31, 34)), "baseline": set(range(31, 41))}
TELEOP_SENDS = 100
TELEOP_INTERVAL_NS = 100_000_000
TELEMETRY_SENDS = 100
SCIENCE_SENDS = 10
SCIENCE_LATENCY_NS = 200_000_000

CONDITIONS = [
    {"condition_id": "c00_clean_d50", "loss_pct": 0.0, "delay_ms": 50, "rate_kbit": None},
    {"condition_id": "c01_l5_d100", "loss_pct": 5.0, "delay_ms": 100, "rate_kbit": None},
    {"condition_id": "c02_l10_d100_r2000", "loss_pct": 10.0, "delay_ms": 100, "rate_kbit": 2000},
    {"condition_id": "c03_l20_d100_r2000", "loss_pct": 20.0, "delay_ms": 100, "rate_kbit": 2000},
    {"condition_id": "c04_l5_d100_r800", "loss_pct": 5.0, "delay_ms": 100, "rate_kbit": 800},
    {"condition_id": "c05_l40_d300_r1000", "loss_pct": 40.0, "delay_ms": 300, "rate_kbit": 1000},
]

TELEOP_LATENCY_MS = {
    "c00_clean_d50": {"tuned": 60.0, "baseline": 65.0},
    "c01_l5_d100": {"tuned": 110.0, "baseline": 125.0},
    "c02_l10_d100_r2000": {"tuned": 130.0, "baseline": 145.0},
    "c03_l20_d100_r2000": {"tuned": 250.0, "baseline": 500.0},
    "c04_l5_d100_r800": {"tuned": 160.0, "baseline": 185.0},
    "c05_l40_d300_r1000": {"tuned": 620.0, "baseline": 900.0},
}

DESIGNED = {
    "conditions": len(CONDITIONS),
    "profiles": ["baseline", "tuned"],
    "reps": 1,
    "c00_tuned_teleop_p50_ms": 60.0,
    "c00_tuned_rtt_p50_ms": 100.0,
    "c01_tuned_rtt_p50_ms": 200.0,
    "c03_tuned_teleop_p95_ms": 250.0,
    "c03_baseline_teleop_p95_ms": 500.0,
    "c03_tuned_telemetry_delivery": 0.8,
    "c04_tuned_video_stall_pct": 2.0,
    "c04_baseline_video_stall_pct": 100.0 * (10 * FRAME_INTERVAL_NS) / DURATION_NS,
    "resume_teleop_p95_ms": 250,
    "resume_stock_teleop_p95_ms": 500,
    "resume_stall_cut_pct": 70,
    "failsafe_ms": 520.0,
}


def _write_jsonl(path: Path, records: list[dict]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    text = "".join(json.dumps(record, sort_keys=True) + "\n" for record in records)
    path.write_text(text)


def _write_json(path: Path, payload: dict) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(payload, indent=2, sort_keys=True) + "\n")


def _write_bag(bag_dir: Path, topic_counts: dict[str, int]) -> None:
    from mcap.writer import Writer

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


def _tc_readback(condition: dict) -> list[dict]:
    options: dict = {
        "delay": {
            "delay": condition["delay_ms"] / 1000.0,
            "jitter": 0.0,
            "correlation": 0.0,
        },
        "loss-random": {"loss": condition["loss_pct"] / 100.0, "correlation": 0.0},
        "ecn": False,
        "gap": 0,
    }
    shown = [{"kind": "netem", "handle": "1:", "root": True, "options": options}]
    if condition["rate_kbit"] is not None:
        rate_kbit = condition["rate_kbit"]
        rate = rate_kbit * 1000 / 8
        lat = round((queue_bytes(rate_kbit) - BURST_BYTES) / rate * 1e6)
        options["limit"] = DELAY_LINE_PKTS
        queue = {"rate": rate, "burst": BURST_BYTES, "lat": lat}
        shown.append({"kind": "tbf", "handle": "10:", "parent": "1:1", "options": queue})
    return shown


def _teleop(condition: dict, profile: str) -> tuple[list[dict], list[dict]]:
    latency_ms = TELEOP_LATENCY_MS[condition["condition_id"]][profile]
    delivery = 1.0 - condition["loss_pct"] / 100.0
    delivered = int(round(TELEOP_SENDS * delivery))
    tx = [
        {"seq": seq, "t_sent_ns": T_WARM_NS + seq * TELEOP_INTERVAL_NS}
        for seq in range(TELEOP_SENDS)
    ]
    rx = [
        {
            "seq": record["seq"],
            "t_sent_ns": record["t_sent_ns"],
            "t_recv_ns": record["t_sent_ns"] + int(latency_ms * 1_000_000),
            "stale": False,
        }
        for record in tx[:delivered]
    ]
    return tx, rx


def _telemetry(condition: dict) -> tuple[list[dict], list[dict]]:
    delivery = 1.0 - condition["loss_pct"] / 100.0
    delivered = int(round(TELEMETRY_SENDS * delivery))
    tx = [
        {
            "seq": seq,
            "t_sent_ns": T_WARM_NS + seq * TELEOP_INTERVAL_NS,
            "bytes": 512,
            "tier_hz": 10.0,
        }
        for seq in range(TELEMETRY_SENDS)
    ]
    rx = [
        {
            "seq": record["seq"],
            "t_sent_ns": record["t_sent_ns"],
            "t_recv_ns": record["t_sent_ns"] + 2 * condition["delay_ms"] * 1_000_000,
        }
        for record in tx[:delivered]
    ]
    return tx, rx


def _science() -> tuple[list[dict], list[dict]]:
    tx = [
        {"seq": seq, "t_sent_ns": T_WARM_NS + seq * 1_000_000_000, "bytes": 32768}
        for seq in range(SCIENCE_SENDS)
    ]
    rx = [
        {
            "seq": record["seq"],
            "t_sent_ns": record["t_sent_ns"],
            "t_recv_ns": record["t_sent_ns"] + SCIENCE_LATENCY_NS,
            "crc_ok": True,
        }
        for record in tx
    ]
    return tx, rx


def _video(profile: str, bitrate_kbps: int) -> tuple[list[dict], list[dict]]:
    tx = []
    rx = []
    missing = VIDEO_MISSING[profile]
    for frame_seq in range(VIDEO_FRAMES):
        capture_ns = T_WARM_NS + (frame_seq * 1_000_000_000) // 15
        keyframe = frame_seq % 15 == 0
        tx.append(
            {
                "frame_seq": frame_seq,
                "t_capture_ns": capture_ns,
                "t_sent_ns": capture_ns + 5_000_000,
                "bytes": 16667,
                "keyframe": keyframe,
                "bitrate_kbps": bitrate_kbps,
                "codec": "h264",
            }
        )
        if frame_seq in missing:
            continue
        t_recv_ns = capture_ns + VIDEO_RECV_DELAY_NS
        rx.append(
            {
                "frame_seq": frame_seq,
                "t_recv_ns": t_recv_ns,
                "t_decoded_ns": t_recv_ns + 10_000_000,
                "decode_ok": True,
                "displayable": True,
                "keyframe": keyframe,
            }
        )
    return tx, rx


def _link_quality(condition: dict, side: str) -> list[dict]:
    return [
        {
            "side": side,
            "t_ns": T_WARM_NS + index * 500_000_000,
            "rtt_p50_ms": 2.0 * condition["delay_ms"],
            "rtt_p95_ms": 2.0 * condition["delay_ms"] + 20.0,
            "probe_loss_pct": condition["loss_pct"],
            "rx_kbps": 2500.0,
            "rssi_dbm": -70.0,
            "rssi_source": "simulated",
        }
        for index in range(20)
    ]


def _bitrate(condition: dict) -> list[dict]:
    bitrate_kbps = condition["rate_kbit"] if condition["rate_kbit"] is not None else 2000
    return [
        {
            "t_ns": T_WARM_NS + index * 1_000_000_000,
            "bitrate_kbps": bitrate_kbps,
            "reason": "steady",
        }
        for index in range(DURATION_NS // 1_000_000_000)
    ]


def build(out_dir: Path) -> None:
    for condition in CONDITIONS:
        readback = _tc_readback(condition)
        for profile in ("baseline", "tuned"):
            cell = out_dir / condition["condition_id"] / profile / "rep01"
            cell.mkdir(parents=True, exist_ok=True)

            teleop_tx, teleop_rx = _teleop(condition, profile)
            telemetry_tx, telemetry_rx = _telemetry(condition)
            science_tx, science_rx = _science()
            video_tx, video_rx = _video(
                profile, condition["rate_kbit"] if condition["rate_kbit"] is not None else 2000
            )

            _write_jsonl(cell / "base" / "teleop_tx.jsonl", teleop_tx)
            _write_jsonl(cell / "rover" / "teleop_rx.jsonl", teleop_rx)
            _write_jsonl(cell / "rover" / "heartbeat_rx.jsonl", [])
            _write_jsonl(cell / "rover" / "telemetry_tx.jsonl", telemetry_tx)
            _write_jsonl(cell / "base" / "telemetry_rx.jsonl", telemetry_rx)
            _write_jsonl(cell / "rover" / "science_tx.jsonl", science_tx)
            _write_jsonl(cell / "base" / "science_rx.jsonl", science_rx)
            _write_jsonl(cell / "rover" / "video_tx.jsonl", video_tx)
            _write_jsonl(cell / "base" / "video_rx.jsonl", video_rx)
            _write_jsonl(cell / "rover" / "bitrate.jsonl", _bitrate(condition))
            _write_jsonl(cell / "rover" / "link_quality.jsonl", _link_quality(condition, "rover"))
            _write_jsonl(cell / "base" / "link_quality.jsonl", _link_quality(condition, "base"))
            _write_jsonl(cell / "rover" / "estop_events.jsonl", [])
            _write_jsonl(cell / "rover" / "zenoh_events.jsonl", [])
            _write_jsonl(cell / "base" / "zenoh_events.jsonl", [])

            _write_json(
                cell / "condition.json",
                {
                    "condition_id": condition["condition_id"],
                    "profile": profile,
                    "rep": 1,
                    "params": {
                        "loss_pct": condition["loss_pct"],
                        "loss_model": "bernoulli",
                        "ge": None,
                        "delay_ms": condition["delay_ms"],
                        "jitter_ms": 0,
                        "rate_kbit": condition["rate_kbit"],
                        "limit_pkts": None,
                    },
                    "readback": {"rover": readback, "base": readback},
                    "t_start_ns": T_START_NS,
                    "t_warm_ns": T_WARM_NS,
                    "t_end_ns": T_END_NS,
                    "backend": "netem",
                    "git_sha": "1" * 40,
                    "image_id": "sha256:" + "1" * 64,
                    "seed": 42,
                },
            )
            _write_json(
                cell / "host_stats.json",
                {
                    "load_avg_max": 1.5,
                    "load_avg_samples": [1.0, 1.5],
                    "docker_stats": [
                        {
                            "name": "rl-agent-e-rover-1",
                            "cpu_pct": 30.0,
                            "mem_mib": 400.0,
                            "t_ns": T_WARM_NS,
                        }
                    ],
                    "t_start_ns": T_START_NS,
                    "t_end_ns": T_END_NS,
                },
            )
            required = {"/rl/rover/state": 20, "/rl/link/quality/rover": 20}
            _write_bag(cell / "bag_rover", required)
            _write_bag(cell / "bag_base", required)
            (cell / "done.marker").write_text("")


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, required=True)
    args = parser.parse_args()
    build(args.out)
    _write_json(args.out / "designed.json", DESIGNED)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
