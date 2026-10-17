"""Encoder node unit tests: message construction and bitrate command handling."""

from __future__ import annotations

import pytest
from rover_video.encoder_node import (
    BitrateCommandHandler,
    build_video_frame,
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
