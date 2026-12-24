"""Encoder node unit tests: message construction and bitrate command handling."""

from __future__ import annotations

from dataclasses import replace

import pytest
from rover_link_common.classes import TopicClass
from rover_link_common.qos import profile_for
from rover_link_msgs.msg import LinkQuality, RadioHealth
from rover_video import fec
from rover_video.duplicate import DuplicateCopy, FrameDuplicator, duplicate_limit_for
from rover_video.encoder_node import (
    BitrateCommandHandler,
    ForcedKeyframeHandler,
    build_video_frame,
    build_video_shards,
    intra_refresh_for,
    key_int_max_for,
    loss_source,
    low_rate_summary,
    small_picture_summary,
    video_loss_pct,
    video_tx_record,
)
from rover_video.low_rate import LowRateInterval, SmallPicture
from rover_video.pipeline import AccessUnit
from rover_video.shard_qos import shard_qos
from rover_video.shards import QUEUE_DEPTH, split_frame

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
        "stream",
    }
    assert record["stream"] == "full"
    assert record["bytes"] == len(UNIT.data)
    assert record["frame_seq"] == 3
    assert record["keyframe"] is True


def test_video_tx_record_names_the_thumbnail_stream() -> None:
    record = video_tx_record(UNIT, 1, "h264", 48, t_sent_ns=99, stream="thumbnail")
    assert record["stream"] == "thumbnail"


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
    assert key_int_max_for("tuned-dual", 0) == 10
    assert key_int_max_for("unknown", 0) == 15


def test_positive_keyframe_interval_overrides_the_profile() -> None:
    assert key_int_max_for("tuned", 7) == 7
    assert key_int_max_for("baseline", 30) == 30


def _copy(frame_seq: int = 1, bitrate_kbps: int = 300) -> DuplicateCopy:
    return DuplicateCopy(UNIT, frame_seq, "h264", bitrate_kbps)


def test_duplication_off_by_default() -> None:
    duplicator = FrameDuplicator(0)

    assert duplicator.enabled is False
    assert duplicator.should_duplicate(150) is False
    duplicator.schedule(_copy(), 0)
    assert duplicator.due(10**12) == []


def test_duplication_is_active_at_or_below_the_limit() -> None:
    duplicator = FrameDuplicator(400)

    assert duplicator.should_duplicate(150) is True
    assert duplicator.should_duplicate(400) is True
    assert duplicator.should_duplicate(401) is False
    assert duplicator.should_duplicate(2000) is False


def test_duplicate_is_due_half_a_frame_interval_later() -> None:
    duplicator = FrameDuplicator(400)
    duplicator.schedule(_copy(frame_seq=7), 1_000_000_000)

    assert duplicator.due(1_010_000_000) == []
    due = duplicator.due(1_034_000_000)

    assert len(due) == 1
    assert due[0].frame_seq == 7
    assert due[0].bitrate_kbps == 300
    assert duplicator.scheduled == 1
    assert duplicator.due(2_000_000_000) == []


def test_duplicates_keep_send_order() -> None:
    duplicator = FrameDuplicator(400)
    duplicator.schedule(_copy(frame_seq=1), 0)
    duplicator.schedule(_copy(frame_seq=2), 66_000_000)

    assert [copy.frame_seq for copy in duplicator.due(100_000_000)] == [1, 2]


def test_duplicate_queue_drops_the_oldest_copy_when_it_overflows() -> None:
    duplicator = FrameDuplicator(400, max_pending=2)
    duplicator.schedule(_copy(frame_seq=1), 0)
    duplicator.schedule(_copy(frame_seq=2), 1)
    duplicator.schedule(_copy(frame_seq=3), 2)

    assert duplicator.dropped == 1
    assert [copy.frame_seq for copy in duplicator.due(10**12)] == [2, 3]


def test_duplication_rejects_invalid_settings() -> None:
    with pytest.raises(ValueError):
        FrameDuplicator(-1)
    with pytest.raises(ValueError):
        FrameDuplicator(400, spacing_s=0)


def test_duplication_limit_is_tuned_only() -> None:
    assert duplicate_limit_for("tuned", 400) == 400
    assert duplicate_limit_for("tuned-dual", 400) == 400
    assert duplicate_limit_for("baseline", 400) == 0
    assert duplicate_limit_for("baseline", 0) == 0
    assert duplicate_limit_for("tuned", 0) == 0
    assert duplicate_limit_for("unknown", 400) == 0


def test_duplication_limit_rejects_a_negative_value() -> None:
    with pytest.raises(ValueError):
        duplicate_limit_for("tuned", -1)


def test_low_rate_interval_is_reported_off_unless_both_settings_are_positive() -> None:
    assert low_rate_summary(LowRateInterval(0, 0), 10) == "off"
    assert low_rate_summary(LowRateInterval(3, 0), 10) == "off"
    assert low_rate_summary(LowRateInterval(0, 300), 10) == "off"


def test_low_rate_interval_is_reported_with_its_threshold() -> None:
    assert (
        low_rate_summary(LowRateInterval(3, 300), 10)
        == "at least every 3 frames while the target is <= 300 kbit/s"
    )


def test_low_rate_interval_that_shortens_nothing_is_reported() -> None:
    for key_int in (10, 11):
        assert (
            low_rate_summary(LowRateInterval(key_int, 300), 10)
            == f"no effect, low_rate_key_int {key_int} is not below key_int_max 10"
        )


def test_low_rate_interval_is_reported_as_ignored_with_intra_refresh() -> None:
    summary = low_rate_summary(LowRateInterval(3, 300), 10, intra_refresh=True)
    assert summary == "ignored, intra_refresh is on"
    assert low_rate_summary(LowRateInterval(0, 0), 10, intra_refresh=True) == "off"


def test_intra_refresh_is_for_h264_only() -> None:
    assert intra_refresh_for("h264", True) is True
    assert intra_refresh_for("h265", True) is False
    assert intra_refresh_for("h264", False) is False


def test_small_picture_is_reported_with_its_size_and_threshold() -> None:
    assert small_picture_summary(SmallPicture()) == "off"
    assert (
        small_picture_summary(SmallPicture(300, 320, 240))
        == "320x240 while the target is <= 300 kbit/s"
    )


def test_shards_carry_the_frame_and_what_is_needed_to_rebuild_it() -> None:
    unit = replace(UNIT, data=bytes(range(256)) * 12)
    fields = split_frame(unit.data, 0.5)
    k, m = fields[0]["k"], fields[0]["m"]
    assert (k, m) == (3, 2)
    shards = build_video_shards(unit, 7, "h264", 500, fields, 123)
    assert [shard.shard_index for shard in shards] == list(range(k + m))
    assert {(s.frame_seq, s.k, s.m, s.codec, s.bitrate_kbps, s.t_sent_ns) for s in shards} == {
        (7, k, m, "h264", 500, 123)
    }
    assert {(s.keyframe, s.frame_bytes) for s in shards} == {(unit.keyframe, len(unit.data))}
    arrived = {s.shard_index: bytes(s.data) for s in shards[m:]}
    assert fec.decode(arrived, k, m, len(unit.data)) == unit.data


def test_tx_record_names_the_shards_only_when_there_are_any() -> None:
    plain = video_tx_record(UNIT, 7, "h264", 500, 123)
    assert "fec_k" not in plain and "fec_m" not in plain
    sharded = video_tx_record(UNIT, 7, "h264", 500, 123, shards=[{"k": 3, "m": 1}] * 4)
    assert sharded == plain | {"fec_k": 3, "fec_m": 1}


@pytest.mark.parametrize("profile", ["baseline", "tuned"])
def test_the_shard_queue_holds_two_whole_frames(profile: str) -> None:
    qos = shard_qos(profile)
    assert qos.depth >= QUEUE_DEPTH
    assert qos.reliability == profile_for(TopicClass.VIDEO, profile).reliability


def test_parity_follows_the_radio_that_carries_the_video() -> None:
    assert loss_source("tuned") == (LinkQuality, "/rl/link/quality/rover")
    assert video_loss_pct(LinkQuality(probe_loss_pct=12.5)) == 12.5
    # With two radios the link quality is that of the control radio.
    assert loss_source("tuned-dual") == (RadioHealth, "/rl/link/radio_health")
    assert video_loss_pct(RadioHealth(radio="radio24", loss_pct=25.0)) == 25.0
    assert video_loss_pct(RadioHealth(radio="radio900", loss_pct=1.0)) is None
