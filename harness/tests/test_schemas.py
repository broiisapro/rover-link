import math

import pytest
from pydantic import ValidationError
from rover_link_harness.schemas import (
    STREAMS,
    SUMMARY_COLUMNS,
    BitrateEvent,
    ConditionJson,
    ConditionParams,
    EstopEvent,
    GEParams,
    HeartbeatRx,
    LinkQualityEvent,
    ProbeResult,
    Readback,
    ScienceRx,
    ScienceTx,
    SummaryRow,
    TelemetryRx,
    TelemetryTx,
    TeleopRx,
    TeleopTx,
    VideoRx,
    VideoTx,
    ZenohEvent,
)

SAMPLES = {
    TeleopTx: {"seq": 1, "t_sent_ns": 1_700_000_005_000_000_000},
    TeleopRx: {
        "seq": 1,
        "t_sent_ns": 1_700_000_005_000_000_000,
        "t_recv_ns": 1_700_000_005_100_000_000,
        "stale": False,
    },
    HeartbeatRx: {
        "seq": 2,
        "t_sent_ns": 1_700_000_005_000_000_000,
        "t_recv_ns": 1_700_000_005_100_000_000,
    },
    TelemetryTx: {
        "seq": 3,
        "t_sent_ns": 1_700_000_005_000_000_000,
        "bytes": 120,
        "tier_hz": 10.0,
    },
    TelemetryRx: {
        "seq": 3,
        "t_sent_ns": 1_700_000_005_000_000_000,
        "t_recv_ns": 1_700_000_005_100_000_000,
    },
    ScienceTx: {"seq": 4, "t_sent_ns": 1_700_000_005_000_000_000, "bytes": 32768},
    ScienceRx: {
        "seq": 4,
        "t_sent_ns": 1_700_000_005_000_000_000,
        "t_recv_ns": 1_700_000_005_100_000_000,
        "crc_ok": True,
    },
    VideoTx: {
        "frame_seq": 5,
        "t_capture_ns": 1_700_000_005_000_000_000,
        "t_sent_ns": 1_700_000_005_001_000_000,
        "bytes": 16667,
        "keyframe": True,
        "bitrate_kbps": 2000,
        "codec": "h264",
    },
    VideoRx: {
        "frame_seq": 5,
        "t_recv_ns": 1_700_000_005_100_000_000,
        "t_decoded_ns": 1_700_000_005_110_000_000,
        "decode_ok": True,
        "displayable": True,
        "keyframe": True,
    },
    BitrateEvent: {"t_ns": 1_700_000_005_000_000_000, "bitrate_kbps": 2000, "reason": "abr"},
    LinkQualityEvent: {
        "side": "base",
        "t_ns": 1_700_000_005_000_000_000,
        "rtt_p50_ms": 200.0,
        "rtt_p95_ms": 220.0,
        "probe_loss_pct": 0.0,
        "rx_kbps": 2500.0,
        "rssi_dbm": -70.0,
        "rssi_source": "simulated",
    },
    EstopEvent: {"event": "failsafe_engaged", "t_ns": 1_700_000_005_000_000_000},
    ZenohEvent: {"event": "session_lost", "t_ns": 1_700_000_005_000_000_000},
    GEParams: {"p": 0.01, "r": 0.1, "h": 0.7, "k": 0.001},
    ConditionParams: {
        "loss_pct": 20.0,
        "loss_model": "bernoulli",
        "ge": None,
        "delay_ms": 100,
        "jitter_ms": 0,
        "rate_kbit": 2000,
        "limit_pkts": 17,
    },
    ConditionJson: {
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
            "limit_pkts": 17,
        },
        "readback": {"rover": [{"kind": "netem"}], "base": [{"kind": "netem"}]},
        "t_start_ns": 1_700_000_000_000_000_000,
        "t_warm_ns": 1_700_000_005_000_000_000,
        "t_end_ns": 1_700_000_035_000_000_000,
        "backend": "netem",
        "git_sha": "0" * 40,
        "image_id": "sha256:" + "0" * 64,
        "seed": 42,
    },
    ProbeResult: {"available": True, "detail": "kernel 6.12.76-linuxkit"},
    Readback: {"rover": [{"kind": "netem"}], "base": [{"kind": "netem"}], "ok": True},
}

SUMMARY_SAMPLE = {
    "condition_id": "c03_l20_d100_r2000",
    "profile": "tuned",
    "rep": 1,
    "loss_pct": 20.0,
    "loss_model": "bernoulli",
    "delay_ms": 100,
    "jitter_ms": 0,
    "rate_kbit": 2000,
    "rtt_p50_ms": 200.0,
    "teleop_p50_ms": 120.0,
    "teleop_p95_ms": 140.0,
    "teleop_delivery": 0.97,
    "telemetry_delivery": 0.9,
    "science_delivery": 1.0,
    "science_p95_ms": 210.0,
    "science_crc_fail": 1,
    "video_stall_pct": 2.2222,
    "video_stalls_per_min": 2.0,
    "video_displayable_fps": 14.6333,
    "video_bitrate_mean_kbps": 2000.0,
    "failsafe_trips": 0,
    "zenoh_reconnects": 0,
    "readback_ok": True,
    "bag_ok": True,
    "backend": "netem",
    "contended": False,
}

EXPECTED_COLUMNS = [
    "condition_id",
    "profile",
    "rep",
    "loss_pct",
    "loss_model",
    "delay_ms",
    "jitter_ms",
    "rate_kbit",
    "rtt_p50_ms",
    "teleop_p50_ms",
    "teleop_p95_ms",
    "teleop_delivery",
    "telemetry_delivery",
    "science_delivery",
    "science_p95_ms",
    "science_crc_fail",
    "video_stall_pct",
    "video_stalls_per_min",
    "video_displayable_fps",
    "video_bitrate_mean_kbps",
    "failsafe_trips",
    "zenoh_reconnects",
    "readback_ok",
    "bag_ok",
    "backend",
    "contended",
]


@pytest.mark.parametrize("model", list(SAMPLES), ids=lambda model: model.__name__)
def test_round_trip(model: type) -> None:
    sample = SAMPLES[model]

    instance = model.model_validate(sample)

    assert model.model_validate(instance.model_dump()) == instance


@pytest.mark.parametrize("model", list(SAMPLES), ids=lambda model: model.__name__)
def test_extra_field_rejected(model: type) -> None:
    sample = {**SAMPLES[model], "unexpected": 1}

    with pytest.raises(ValidationError):
        model.model_validate(sample)


def test_summary_row_round_trip() -> None:
    row = SummaryRow.model_validate(SUMMARY_SAMPLE)

    assert SummaryRow.model_validate(row.model_dump()) == row


def test_summary_row_accepts_nan() -> None:
    row = SummaryRow.model_validate(
        {**SUMMARY_SAMPLE, "teleop_p50_ms": float("nan"), "teleop_p95_ms": float("nan")}
    )

    assert math.isnan(row.teleop_p50_ms)
    assert math.isnan(row.teleop_p95_ms)


def test_summary_columns_are_exact() -> None:
    assert list(SUMMARY_COLUMNS) == EXPECTED_COLUMNS


def test_stream_table_names() -> None:
    assert set(STREAMS) == {
        "teleop_tx.jsonl",
        "teleop_rx.jsonl",
        "heartbeat_rx.jsonl",
        "telemetry_tx.jsonl",
        "telemetry_rx.jsonl",
        "science_tx.jsonl",
        "science_rx.jsonl",
        "video_tx.jsonl",
        "video_rx.jsonl",
        "bitrate.jsonl",
        "link_quality.jsonl",
        "estop_events.jsonl",
        "zenoh_events.jsonl",
    }
