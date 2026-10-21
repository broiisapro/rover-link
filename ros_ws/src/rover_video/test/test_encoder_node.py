"""Encoder node unit tests: message construction and bitrate command handling."""

from __future__ import annotations

import pytest
from rover_video.encoder_node import (
    BitrateCommandHandler,
    ForcedKeyframeHandler,
    build_video_frame,
    key_int_max_for,
    video_tx_record,
)
from rover_video.pipeline import AccessUnit

UNIT = AccessUnit(
    data=b"\x00\x01\x02\x03",
    keyframe=True,
    pts_ns=1_000_000_000,
    capture_ns=1_700_000_000_000_000_000,
)


class FakePipeline:
    def __init__(self, bitrate_kbps: int = 2000) -> None:
        self.bitrate_kbps = bitrate_kbps
        self.calls: list[int] = []

    def set_bitrate(self, bitrate_kbps: int) -> None:
        self.calls.append(bitrate_kbps)
        self.bitrate_kbps = bitrate_kbps


class FakeWriter:
    def __init__(self) -> None:
        self.records: list[dict] = []

    def write(self, record: dict) -> None:
        self.records.append(record)


class FakeKeyframePipeline(FakePipeline):
    def __init__(self, bitrate_kbps: int = 2000, accepted: bool = True) -> None:
        super().__init__(bitrate_kbps)
        self.accepted = accepted
        self.forced = 0

    def force_keyframe(self) -> bool:
        self.forced += 1
        return self.accepted


def test_build_video_frame_fields() -> None:
    msg = build_video_frame(UNIT, 7, "h264", 2000, t_sent_ns=42)
    assert msg.frame_seq == 7
    assert msg.t_capture_ns == UNIT.capture_ns
    assert msg.t_sent_ns == 42
    assert msg.keyframe is True
    assert msg.codec == "h264"
    assert msg.bitrate_kbps == 2000
    assert bytes(msg.data) == UNIT.data


def test_build_video_frame_uses_wall_clock_when_unspecified() -> None:
    msg = build_video_frame(UNIT, 1, "h265", 400)
    assert msg.t_sent_ns > 1_600_000_000_000_000_000


def test_video_tx_record_schema_and_bytes() -> None:
    record = video_tx_record(UNIT, 3, "h265", 400, t_sent_ns=99)
    assert set(record) == {
        "frame_seq",
        "t_capture_ns",
        "t_sent_ns",
        "bytes",
        "keyframe",
        "bitrate_kbps",
        "codec",
    }
    assert record["bytes"] == len(UNIT.data)
    assert record["frame_seq"] == 3
    assert record["keyframe"] is True


def test_bitrate_command_applies_and_logs() -> None:
    pipeline = FakePipeline(2000)
    writer = FakeWriter()
    handler = BitrateCommandHandler(pipeline, writer)

    record = handler.handle(400, "manual")

    assert pipeline.calls == [400]
    assert pipeline.bitrate_kbps == 400
    assert record is not None
    assert set(record) == {"t_ns", "bitrate_kbps", "reason"}
    assert record["bitrate_kbps"] == 400
    assert record["reason"] == "manual"
    assert writer.records == [record]


def test_bitrate_command_ignores_the_current_value() -> None:
    pipeline = FakePipeline(2000)
    writer = FakeWriter()
    handler = BitrateCommandHandler(pipeline, writer)

    assert handler.handle(2000, "abr") is None
    assert pipeline.calls == []
    assert writer.records == []


def test_bitrate_command_default_reason() -> None:
    pipeline = FakePipeline(2000)
    writer = FakeWriter()
    handler = BitrateCommandHandler(pipeline, writer)

    record = handler.handle(1500, "")

    assert record is not None
    assert record["reason"] == "unspecified"


def test_bitrate_command_rejects_invalid_value() -> None:
    pipeline = FakePipeline(2000)
    writer = FakeWriter()
    handler = BitrateCommandHandler(pipeline, writer)

    with pytest.raises(ValueError):
        handler.handle(0, "manual")
    assert pipeline.calls == []
    assert writer.records == []


def test_forced_keyframe_logs_to_the_bitrate_stream() -> None:
    pipeline = FakeKeyframePipeline(800)
    writer = FakeWriter()
    handler = ForcedKeyframeHandler(pipeline, writer)

    record = handler.handle(1_000_000_000)

    assert pipeline.forced == 1
    assert record is not None
    assert set(record) == {"t_ns", "bitrate_kbps", "reason"}
    assert record["reason"] == "keyframe_request"
    assert record["bitrate_kbps"] == 800
    assert writer.records == [record]


def test_forced_keyframe_is_rate_limited_to_one_per_200ms() -> None:
    pipeline = FakeKeyframePipeline(800)
    writer = FakeWriter()
    handler = ForcedKeyframeHandler(pipeline, writer)

    assert handler.handle(1_000_000_000) is not None
    assert handler.handle(1_150_000_000) is None
    assert handler.handle(1_199_000_000) is None
    assert handler.handle(1_200_000_000) is not None
    assert pipeline.forced == 2
    assert len(writer.records) == 2


def test_rejected_force_key_unit_event_is_not_logged() -> None:
    pipeline = FakeKeyframePipeline(800, accepted=False)
    writer = FakeWriter()
    handler = ForcedKeyframeHandler(pipeline, writer)

    assert handler.handle(0) is None
    assert pipeline.forced == 1
    assert writer.records == []


def test_keyframe_interval_defaults_per_profile() -> None:
    assert key_int_max_for("baseline", 0) == 15
    assert key_int_max_for("tuned", 0) == 10
    assert key_int_max_for("unknown", 0) == 15


def test_positive_keyframe_interval_overrides_the_profile() -> None:
    assert key_int_max_for("tuned", 7) == 7
    assert key_int_max_for("baseline", 30) == 30
