import math

import pytest
from pydantic import ValidationError
from rover_link_harness.schemas import (
    OPTIONAL_STREAMS,
    STREAMS,
    SUMMARY_COLUMNS,
    BitrateEvent,
    BreadcrumbEvent,
    ConditionJson,
    ConditionParams,
    EstopEvent,
    GEParams,
    HeartbeatRx,
    LinkQualityEvent,
    ModeEvent,
    NetworkEvent,
    ProbeResult,
    RadioHealthEvent,
    Readback,
    ScienceRx,
    ScienceTx,
    SummaryRow,
    TelemetryRx,
    TelemetryTx,
    TeleopRx,
    TeleopTx,
    VideoModeEvent,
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
    RadioHealthEvent: {
        "t_ns": 1_700_000_005_000_000_000,
        "radio": "radio24",
        "up": False,
        "loss_pct": 100.0,
        "rtt_ms": 12.0,
        "rx_kbps": 0.0,
        "last_reply_ns": 1_700_000_004_000_000_000,
    },
    VideoModeEvent: {
        "t_ns": 1_700_000_005_000_000_000,
        "mode": "thumbnail",
        "reason": "radio24 down",
    },
    ModeEvent: {
        "t_ns": 1_700_000_005_000_000_000,
        "mode": "AUTONOMY_RETURN",
        "reason": "no link for 2 s",
        "target_x": 120.5,
        "target_y": -4.0,
    },
    BreadcrumbEvent: {
        "t_ns": 1_700_000_005_000_000_000,
        "x": 120.5,
        "y": -4.0,
        "rssi_dbm": -72.0,
        "probe_loss_pct": 1.0,
    },
    NetworkEvent: {
        "t_s": 10.0,
        "network": "radio24",
        "action": "apply",
        "params": {
            "loss_pct": 5.0,
            "loss_model": "bernoulli",
            "delay_ms": 5,
            "jitter_ms": 0,
        },
    },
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


def test_optional_stream_table_names() -> None:
    assert set(OPTIONAL_STREAMS) == {
        "radio_health.jsonl",
        "video_mode.jsonl",
        "mode_events.jsonl",
        "breadcrumbs.jsonl",
    }
    # The two tables never overlap: a log is either in every cell or it is not.
    assert not set(OPTIONAL_STREAMS) & set(STREAMS)


def test_unknown_link_mode_is_rejected() -> None:
    with pytest.raises(ValidationError):
        ModeEvent.model_validate({**SAMPLES[ModeEvent], "mode": "LOST"})


def test_video_records_without_the_new_fields_mean_the_full_stream() -> None:
    assert VideoTx.model_validate(SAMPLES[VideoTx]).stream == "full"
    assert VideoRx.model_validate(SAMPLES[VideoRx]).stream == "full"


def test_video_records_accept_thumbnails_and_error_correction() -> None:
    sent = VideoTx.model_validate(
        {**SAMPLES[VideoTx], "stream": "thumbnail", "fec_k": 8, "fec_m": 2}
    )
    received = VideoRx.model_validate(
        {**SAMPLES[VideoRx], "stream": "full", "fec_k": 8, "fec_m": 2, "shards_rx": 9}
    )
    assert (sent.stream, sent.fec_k, sent.fec_m) == ("thumbnail", 8, 2)
    assert received.shards_rx == 9

    with pytest.raises(ValidationError):
        VideoTx.model_validate({**SAMPLES[VideoTx], "stream": "thumb"})


def _two_radio_condition(**changes) -> dict:
    params = SAMPLES[ConditionJson]["params"]
    netem = [{"kind": "netem"}]
    return {
        **SAMPLES[ConditionJson],
        "profile": "tuned-dual",
        "networks": {"radio900": params, "radio24": params},
        "readback": {
            "rover": {"radio900": netem, "radio24": netem},
            "base": {"radio900": netem, "radio24": netem},
        },
        **changes,
    }


def test_condition_accepts_two_radios_and_a_variant() -> None:
    condition = ConditionJson.model_validate(
        _two_radio_condition(
            variant="key3",
            params_override={"encoder_node": {"key_int_max": 3}},
            events=[
                {"t_s": 10.0, "network": "radio24", "action": "blackout"},
                {"t_s": 15.0, "network": "radio24", "action": "restore"},
            ],
        )
    )
    assert condition.networks is not None and condition.networks["radio24"].delay_ms == 100
    assert condition.events is not None and condition.events[0].action == "blackout"


ONE_RADIO = {"radio24": SAMPLES[ConditionJson]["params"]}


@pytest.mark.parametrize(
    ("changes", "reason"),
    [
        ({"networks": None}, "only with it"),
        ({"profile": "tuned"}, "only with it"),
        ({"networks": ONE_RADIO}, "radio900 and radio24"),
        ({"readback": {"rover": [], "base": []}}, "readback of rover"),
        ({"readback": {"base": {"radio900": [], "radio5": []}}}, "readback of base"),
    ],
)
def test_half_described_two_radio_conditions_are_rejected(changes: dict, reason: str) -> None:
    with pytest.raises(ValidationError, match=reason):
        ConditionJson.model_validate(_two_radio_condition(**changes))


def test_events_need_two_radios() -> None:
    event = {"t_s": 10.0, "network": "radio24", "action": "blackout"}
    with pytest.raises(ValidationError, match="need networks"):
        ConditionJson.model_validate({**SAMPLES[ConditionJson], "events": [event]})


def test_condition_without_the_new_fields_still_validates() -> None:
    condition = ConditionJson.model_validate(SAMPLES[ConditionJson])
    assert condition.variant is None
    assert condition.params_override is None
    assert condition.networks is None
    assert condition.events is None


@pytest.mark.parametrize(
    "event",
    [
        {"t_s": 1.0, "network": "radio5", "action": "blackout"},
        {"t_s": 1.0, "network": "radio24", "action": "explode"},
        {"t_s": -1.0, "network": "radio24", "action": "blackout"},
        # `apply` has to say what to apply, and only `apply` may.
        {"t_s": 1.0, "network": "radio24", "action": "apply"},
        {
            "t_s": 1.0,
            "network": "radio24",
            "action": "restore",
            "params": SAMPLES[ConditionParams],
        },
    ],
)
def test_bad_network_events_are_rejected(event: dict) -> None:
    with pytest.raises(ValidationError):
        NetworkEvent.model_validate(event)
