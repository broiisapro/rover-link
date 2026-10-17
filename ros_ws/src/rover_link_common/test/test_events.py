"""Wall-clock timestamps and the PRD section 9 stream schemas."""

import inspect
import json
import time

import pytest
from rover_link_common import events

SCHEMAS = {
    "teleop_tx": {"seq", "t_sent_ns"},
    "teleop_rx": {"seq", "t_sent_ns", "t_recv_ns", "stale"},
    "heartbeat_rx": {"seq", "t_sent_ns", "t_recv_ns"},
    "telemetry_tx": {"seq", "t_sent_ns", "bytes", "tier_hz"},
    "telemetry_rx": {"seq", "t_sent_ns", "t_recv_ns"},
    "science_tx": {"seq", "t_sent_ns", "bytes"},
    "science_rx": {"seq", "t_sent_ns", "t_recv_ns", "crc_ok"},
    "video_tx": {
        "frame_seq",
        "t_capture_ns",
        "t_sent_ns",
        "bytes",
        "keyframe",
        "bitrate_kbps",
        "codec",
    },
    "video_rx": {
        "frame_seq",
        "t_recv_ns",
        "t_decoded_ns",
        "decode_ok",
        "displayable",
        "keyframe",
    },
    "bitrate": {"t_ns", "bitrate_kbps", "reason"},
    "link_quality": {
        "side",
        "t_ns",
        "rtt_p50_ms",
        "rtt_p95_ms",
        "probe_loss_pct",
        "rx_kbps",
        "rssi_dbm",
        "rssi_source",
    },
    "estop_events": {"event", "t_ns"},
    "zenoh_events": {"event", "t_ns"},
}

BOOL_KEYS = {"stale", "crc_ok", "keyframe", "decode_ok", "displayable"}
STR_KEYS = {"side", "rssi_source", "codec", "reason", "event"}
INT_KEYS = {"seq", "frame_seq", "bytes", "bitrate_kbps"}


def _sample(keys: set[str]) -> dict:
    record = {}
    for key in keys:
        if key in BOOL_KEYS:
            record[key] = True
        elif key in STR_KEYS:
            record[key] = f"{key}-value"
        elif key.endswith("_ns"):
            record[key] = 1_700_000_000_000_000_000
        elif key in INT_KEYS:
            record[key] = 3
        else:
            record[key] = 1.5
    return record


def test_writer_uses_wall_clock_ns(monkeypatch):
    sentinel = 1_700_000_000_000_000_000
    monkeypatch.setattr(events.time, "time_ns", lambda: sentinel)
    assert events.now_ns() == sentinel

    monkeypatch.undo()
    before = time.time_ns()
    assert abs(events.now_ns() - before) < 1_000_000_000

    source = inspect.getsource(events)
    assert "rclpy" not in source
    assert "Clock" not in source


@pytest.mark.parametrize("stream", sorted(SCHEMAS))
def test_schema_roundtrip(tmp_path, stream):
    sample = _sample(SCHEMAS[stream])
    path = tmp_path / f"{stream}.jsonl"

    with events.EventWriter(path) as writer:
        writer.write(sample)
        writer.write(sample)

    lines = path.read_text(encoding="utf-8").splitlines()
    assert len(lines) == 2
    for line in lines:
        loaded = json.loads(line)
        assert loaded == sample
        assert set(loaded) == SCHEMAS[stream]


def test_stream_path_layout(monkeypatch, tmp_path):
    monkeypatch.setenv("RL_RUN_DIR", str(tmp_path))
    monkeypatch.setenv("RL_SIDE", "rover")
    expected = tmp_path / "rover" / "teleop_rx.jsonl"
    assert events.stream_path("teleop_rx") == expected
    assert events.stream_path("teleop_rx.jsonl") == expected


def test_stream_path_requires_environment(monkeypatch):
    monkeypatch.delenv("RL_RUN_DIR", raising=False)
    monkeypatch.delenv("RL_SIDE", raising=False)
    with pytest.raises(RuntimeError):
        events.stream_path("teleop_rx")
