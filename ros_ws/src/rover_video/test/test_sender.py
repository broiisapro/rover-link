"""Which stream is sent when, with stand-in encoders and a fake clock."""

from __future__ import annotations

from types import SimpleNamespace

import pytest
from recorded import load_intra_refresh
from rover_video.displayable import DisplayableTracker
from rover_video.duplicate import FrameDuplicator
from rover_video.nal import is_keyframe, recovery_frame_cnt
from rover_video.sender import THUMBNAIL_MAX_KBPS, ByteRateLimit, PipelineRestarter, VideoSender

S_NS = 1_000_000_000
FRAME_NS = S_NS // 15
THUMB_NS = S_NS // 2


def _unit(keyframe: bool = False, nbytes: int = 1000) -> SimpleNamespace:
    return SimpleNamespace(data=bytes(nbytes), keyframe=keyframe, capture_ns=0)


class FakeEncoder:
    codec = "h264"

    def __init__(self, bitrate_kbps: int) -> None:
        self.bitrate_kbps = bitrate_kbps
        self.queue: list[SimpleNamespace] = []
        self.forced = 0

    def drain(self) -> list[SimpleNamespace]:
        units, self.queue = self.queue, []
        return units

    def force_keyframe(self) -> bool:
        self.forced += 1
        return True


class Rig:
    def __init__(self, duplicate_max_kbps: int = 0) -> None:
        self.full = FakeEncoder(300)
        self.thumbnails = FakeEncoder(48)
        self.sent: list[tuple[str, int, bool, int, int]] = []
        self.now = 0
        self.sender = VideoSender(
            self.full, self.thumbnails, FrameDuplicator(duplicate_max_kbps), self._send
        )

    def _send(self, stream, unit, frame_seq, codec, bitrate_kbps) -> int:
        self.sent.append((stream, frame_seq, unit.keyframe, len(unit.data), self.now))
        return self.now

    def tick(self, now: int, *, full=(), thumbnails=()) -> list[tuple[str, int]]:
        """Run one drain; return the (stream, frame_seq) pairs it sent."""
        self.now = now
        self.full.queue += full
        self.thumbnails.queue += thumbnails
        before = len(self.sent)
        self.sender.drain(now)
        return [entry[:2] for entry in self.sent[before:]]


def test_only_the_full_stream_is_sent_by_default() -> None:
    rig = Rig()
    assert rig.tick(0, full=[_unit(True), _unit()], thumbnails=[_unit(True)]) == [
        ("full", 1),
        ("full", 2),
    ]


def test_a_waiting_copy_leaves_before_the_next_frame() -> None:
    """The base ignores a copy that a newer frame has overtaken."""
    rig = Rig(duplicate_max_kbps=400)
    early = FRAME_NS // 4
    assert rig.tick(0, full=[_unit(True)]) == [("full", 1)]
    assert rig.tick(early, full=[_unit()]) == [("full", 1), ("full", 2)]
    assert rig.tick(2 * early) == [], "no copy goes out a third time"
    assert rig.tick(4 * early, full=[_unit()]) == [("full", 2), ("full", 3)]


def test_thumbnails_made_before_the_switch_are_not_sent_after_it() -> None:
    rig = Rig()
    for index in range(4):
        rig.tick(index * THUMB_NS, full=[_unit(True)], thumbnails=[_unit(True)])
    rig.sender.set_mode("thumbnail")
    assert rig.tick(2 * S_NS, thumbnails=[_unit(True)]) == [("thumbnail", 1)]


def test_the_thumbnail_limit_leaves_room_on_the_control_radio() -> None:
    assert THUMBNAIL_MAX_KBPS <= 60


def test_thumbnail_mode_sends_no_full_frame() -> None:
    rig = Rig()
    rig.tick(0, full=[_unit(True)])
    assert rig.sender.set_mode("thumbnail") is True
    for index in range(30):
        thumbnails = [_unit(True)] if index % 8 == 0 else []
        # Regular keyframes keep coming out of the paused encoder too.
        rig.tick((index + 1) * FRAME_NS, full=[_unit(index % 10 == 0)], thumbnails=thumbnails)
    assert [entry[0] for entry in rig.sent] == ["full"] + ["thumbnail"] * 4
    assert [entry[1] for entry in rig.sent[1:]] == [1, 2, 3, 4], "thumbnails have their own count"


def test_a_waiting_second_copy_is_not_sent_in_thumbnail_mode() -> None:
    rig = Rig(duplicate_max_kbps=400)
    assert rig.tick(0, full=[_unit(True)]) == [("full", 1)]
    rig.sender.set_mode("thumbnail")
    assert rig.tick(S_NS) == []
    rig.sender.set_mode("full")
    assert rig.tick(2 * S_NS) == [], "the old copy must not come back either"


def test_the_full_stream_resumes_with_a_keyframe_and_no_gap() -> None:
    rig = Rig()
    rig.tick(0, full=[_unit(True), _unit()])
    rig.sender.set_mode("thumbnail")
    rig.tick(S_NS, full=[_unit(), _unit(True), _unit()])
    assert rig.full.forced == 0
    assert rig.sender.set_mode("full") is True
    assert rig.full.forced == 1

    # The encoder needs a frame or two; until the keyframe nothing is sent.
    assert rig.tick(2 * S_NS, full=[_unit(), _unit()], thumbnails=[_unit(True)]) == []
    assert rig.tick(3 * S_NS, full=[_unit(), _unit(True), _unit()]) == [("full", 3), ("full", 4)]
    assert rig.sent[-2][2] is True


def test_repeating_the_mode_changes_nothing() -> None:
    rig = Rig()
    rig.tick(0, full=[_unit(True)])
    assert rig.sender.set_mode("full") is False
    assert rig.full.forced == 0
    assert rig.tick(FRAME_NS, full=[_unit()]) == [("full", 2)], "must not wait for a keyframe"
    rig.sender.set_mode("thumbnail")
    assert rig.sender.set_mode("thumbnail") is False


def test_an_unknown_mode_is_refused_and_keeps_the_current_one() -> None:
    rig = Rig()
    with pytest.raises(ValueError, match="unknown video mode"):
        rig.sender.set_mode("off")
    assert rig.tick(0, full=[_unit(True)]) == [("full", 1)]


def test_thumbnails_stay_under_the_rate_limit_whatever_the_encoder_does() -> None:
    rig = Rig()
    rig.sender.set_mode("thumbnail")
    for index in range(40):
        rig.tick(index * THUMB_NS, thumbnails=[_unit(True, 3000 + 500 * (index % 7))])
    assert len(rig.sent) >= 20, "the limit must thin the stream, not stop it"
    for *_, start in rig.sent:
        in_window = sum(entry[3] for entry in rig.sent if start <= entry[4] < start + S_NS)
        assert in_window * 8 / 1000 <= THUMBNAIL_MAX_KBPS
    assert [entry[1] for entry in rig.sent] == list(range(1, len(rig.sent) + 1)), (
        "a thumbnail held back is not a loss, so it takes no number"
    )


def test_byte_rate_limit_frees_up_after_one_second() -> None:
    limit = ByteRateLimit(max_kbps=8)  # 1000 bytes a second
    assert limit.allow(600, 0) is True
    assert limit.allow(500, S_NS // 2) is False
    assert limit.allow(400, S_NS // 2) is True
    assert limit.allow(600, S_NS - 1) is False
    assert limit.allow(600, S_NS) is True


def _refresh_units() -> list[SimpleNamespace]:
    return [
        SimpleNamespace(data=frame.data, keyframe=is_keyframe("h264", frame.data), capture_ns=0)
        for frame in load_intra_refresh()
    ]


def test_the_full_stream_resumes_at_the_start_of_a_refresh_cycle() -> None:
    """The base must not show the first frames, which refer to unsent ones."""
    rig = Rig()
    received: list[tuple[int, SimpleNamespace]] = []

    def send(stream, unit, frame_seq, codec, bitrate_kbps) -> int:
        received.append((frame_seq, unit))
        return 0

    rig.sender = VideoSender(rig.full, rig.thumbnails, FrameDuplicator(0), send)
    units = _refresh_units()
    rig.tick(0, full=units[:3])
    rig.sender.set_mode("thumbnail")
    rig.tick(S_NS, full=units[3:6])
    rig.sender.set_mode("full")
    assert rig.full.forced == 1
    rig.tick(2 * S_NS, full=units[6:])

    # Resumes with unit 10. Number 4 is left out: the base takes it for a loss.
    assert [seq for seq, _ in received] == [1, 2, 3, *range(5, 30)]
    assert received[3][1] is units[10]

    tracker = DisplayableTracker()
    shown = [
        unit
        for seq, unit in received
        if tracker.update(seq, unit.keyframe, True, recovery_frame_cnt("h264", unit.data))
    ]
    assert [units.index(unit) for unit in shown] == [0, 1, 2, *range(19, 35)]


def test_an_idr_resumes_an_intra_refresh_stream_without_a_gap() -> None:
    rig = Rig()
    units = _refresh_units()
    rig.tick(0, full=units[:2])
    rig.sender.set_mode("thumbnail")
    rig.sender.set_mode("full")
    assert rig.tick(S_NS, full=[units[5], units[0], units[1]]) == [("full", 3), ("full", 4)]


class BreakingPipeline:
    def __init__(self) -> None:
        self.last_error: str | None = None
        self.calls: list[str] = []

    def stop(self) -> None:
        self.calls.append("stop")

    def start(self) -> None:
        self.calls.append("start")
        self.last_error = None


def test_a_failed_encoder_is_started_again_at_most_once_a_second() -> None:
    pipeline = BreakingPipeline()
    warnings: list[str] = []
    restarter = PipelineRestarter(pipeline, warnings.append)
    second = 1_000_000_000
    restarter.poll(0)
    assert pipeline.calls == []

    for now_ns in range(0, 3 * second, second // 10):
        pipeline.last_error = "broken"
        restarter.poll(now_ns)
    assert pipeline.calls == ["stop", "start"] * 3
    assert len(warnings) == 3
