"""Encoder pipeline tests.

The bitrate tests run on the production source: ``videotestsrc
pattern=smpte`` scrolling 16 px per frame. The previous ``ball`` pattern was
so cheap that even at constant quantizer 0 it produced ~287 kbit/s for H.264
and less for H.265 (measured), so a 400 kbit/s target could never be
exercised on it. The SMPTE bars with that scroll fill 150-2500 kbit/s within
3 % for H.264 (measured, see docs/epic-02-video-pipeline.md), so the tests
exercise the real pipeline instead of a test-only pattern.
"""

from __future__ import annotations

import time

import pytest
from gi.repository import GLib, Gst
from rover_video.pipeline import (
    DEFAULT_HORIZONTAL_SPEED,
    DEFAULT_PATTERN,
    KEY_INT_MAX,
    EncoderPipeline,
    build_pipeline_description,
    timeoverlay_available,
)
from rover_video.sender import PipelineRestarter

MEDIA_TIMEOUT_S = 90.0


def _collect_until(
    pipeline: EncoderPipeline,
    seconds: float,
    timeout_s: float = MEDIA_TIMEOUT_S,
    base_pts_ns: int | None = None,
) -> list:
    """Drain access units until the newest one is ``seconds`` of media time
    past ``base_pts_ns`` (default: the first access unit's PTS)."""
    units = []
    deadline = time.monotonic() + timeout_s
    last_pts = None
    while time.monotonic() < deadline:
        unit = pipeline.get_au(timeout=0.5)
        if unit is None:
            if pipeline.last_error:
                raise AssertionError(f"pipeline error: {pipeline.last_error}")
            continue
        if base_pts_ns is None:
            base_pts_ns = unit.pts_ns
        units.append(unit)
        last_pts = unit.pts_ns
        if unit.pts_ns >= base_pts_ns + int(seconds * 1e9):
            return units
    raise AssertionError(
        f"did not reach {seconds}s of media within {timeout_s}s "
        f"(last pts {last_pts}, codec {pipeline.codec})"
    )


def test_pipeline_description_h264_matches_spec() -> None:
    description = build_pipeline_description("h264", 2000, overlay=None)
    assert f"videotestsrc pattern={DEFAULT_PATTERN} is-live=true" in description
    assert f"horizontal-speed={DEFAULT_HORIZONTAL_SPEED}" in description
    assert "video/x-raw,width=640,height=480,framerate=15/1" in description
    assert "videoconvert" in description
    assert (
        "x264enc name=enc tune=zerolatency speed-preset=ultrafast "
        "key-int-max=15 bitrate=2000" in description
    )
    assert "video/x-h264,stream-format=byte-stream,alignment=au" in description
    assert "appsink name=sink" in description
    assert "h265parse" not in description
    assert ("timeoverlay" in description) == timeoverlay_available()


def test_pipeline_description_changes_only_with_intra_refresh_on() -> None:
    normal = build_pipeline_description("h264", 500, key_int_max=10, overlay=False)
    assert normal == (
        "videotestsrc pattern=smpte is-live=true horizontal-speed=16 ! "
        "video/x-raw,width=640,height=480,framerate=15/1 ! videoconvert ! "
        "x264enc name=enc tune=zerolatency speed-preset=ultrafast "
        "key-int-max=10 bitrate=500 vbv-buf-capacity=500 ! "
        "video/x-h264,stream-format=byte-stream,alignment=au ! "
        "appsink name=sink emit-signals=true sync=false max-buffers=100 drop=false"
    )
    refreshing = build_pipeline_description(
        "h264", 500, key_int_max=10, overlay=False, intra_refresh=True
    )
    added = 'intra-refresh=true option-string="fast-pskip=0" '
    assert refreshing.replace(added, "") == normal != refreshing
    with pytest.raises(ValueError, match="needs h264"):
        build_pipeline_description("h265", 500, intra_refresh=True)


def test_production_source_is_moving_smpte() -> None:
    """The locked source is the scrolling SMPTE pattern at 16 px per frame."""
    assert DEFAULT_PATTERN == "smpte"
    assert DEFAULT_HORIZONTAL_SPEED == 16
    description = build_pipeline_description("h264", 2000)
    assert "videotestsrc pattern=smpte is-live=true horizontal-speed=16" in description


def test_keyframe_interval_and_scroll_are_parameters() -> None:
    description = build_pipeline_description(
        "h264", 800, horizontal_speed=32, key_int_max=7, overlay=False
    )
    assert "horizontal-speed=32" in description
    assert "key-int-max=7 bitrate=800" in description
    with pytest.raises(ValueError):
        build_pipeline_description("h264", 800, key_int_max=0)


def test_pipeline_description_h265_includes_h265parse() -> None:
    description = build_pipeline_description("h265", 2000, overlay=None)
    assert "x265enc name=enc tune=zerolatency speed-preset=ultrafast" in description
    assert "key-int-max=15 bitrate=2000" in description
    assert "h265parse" in description
    assert "video/x-h265,stream-format=byte-stream,alignment=au" in description
    assert "appsink name=sink" in description
    assert "x264enc" not in description


def test_pipeline_description_rejects_bad_arguments() -> None:
    with pytest.raises(ValueError):
        build_pipeline_description("h266", 2000)
    with pytest.raises(ValueError):
        build_pipeline_description("h264", 0)


def test_pipeline_description_omits_timeoverlay_when_unavailable() -> None:
    description = build_pipeline_description("h264", 2000, overlay=False)
    assert "timeoverlay" not in description
    description = build_pipeline_description("h264", 2000, overlay=True)
    assert "timeoverlay !" in description


@pytest.mark.parametrize("codec", ["h264", "h265"])
def test_bitrate_change_applied_live(codec: str) -> None:
    """Switching 2000 -> 400 kbit/s must show up in the following 3-6 s window."""
    pipeline = EncoderPipeline(codec, 2000)
    pipeline.start()
    try:
        units = _collect_until(pipeline, 4.0)
        pts_change = units[-1].pts_ns
        pipeline.set_bitrate(400)
        units += _collect_until(pipeline, 6.2, base_pts_ns=pts_change)
    finally:
        pipeline.stop()

    def rate_kbps(lo_ns: int, hi_ns: int) -> float:
        window = [unit for unit in units if lo_ns <= unit.pts_ns <= hi_ns]
        total_bytes = sum(len(unit.data) for unit in window)
        return total_bytes * 8 / 3.0 / 1000

    before = rate_kbps(pts_change - 3_000_000_000, pts_change)
    after = rate_kbps(pts_change + 3_000_000_000, pts_change + 6_000_000_000)
    print(f"{codec}: before={before:.1f} kbit/s after={after:.1f} kbit/s")

    assert before > 900, f"{codec}: content did not exceed the target before the change"
    assert 300 <= after <= 500, f"{codec}: measured {after:.1f} kbit/s, expected 400 +/- 25%"


def test_access_units_rate_and_keyframes() -> None:
    """About 15 AUs/s with a keyframe every 15 AUs on the production pipeline."""
    pipeline = EncoderPipeline("h264", 2000)
    pipeline.start()
    started = time.monotonic()
    try:
        units = _collect_until(pipeline, 5.0, timeout_s=30.0)
    finally:
        elapsed = time.monotonic() - started
        pipeline.stop()

    assert 70 <= len(units) <= 80, f"{len(units)} access units in {elapsed:.1f}s"
    keyframe_indices = [index for index, unit in enumerate(units) if unit.keyframe]
    assert keyframe_indices[0] == 0
    assert all(index % KEY_INT_MAX == 0 for index in keyframe_indices), keyframe_indices
    assert len(keyframe_indices) in (len(units) // KEY_INT_MAX, len(units) // KEY_INT_MAX + 1)


def test_force_keyframe_produces_keyframe_before_the_regular_interval() -> None:
    pipeline = EncoderPipeline("h264", 2000)
    pipeline.start()
    try:
        units = _collect_until(pipeline, 0.4, timeout_s=15.0)
        assert len(units) < KEY_INT_MAX, "too many AUs before the forced keyframe"
        assert pipeline.force_keyframe() is True
        units += _collect_until(pipeline, 0.5, timeout_s=15.0, base_pts_ns=units[-1].pts_ns)
    finally:
        pipeline.stop()

    forced = [index for index, unit in enumerate(units[1:], start=1) if unit.keyframe]
    assert forced, "no keyframe arrived after force_keyframe()"
    assert forced[0] < KEY_INT_MAX, f"first keyframe at {forced[0]}, not forced early"


def test_a_pipeline_started_again_after_an_error_begins_with_a_keyframe() -> None:
    pipeline = EncoderPipeline("h264", 400)
    pipeline.start()
    try:
        last_pts_ns = _collect_until(pipeline, 0.5)[-1].pts_ns
        pipeline._pipeline.post_message(
            Gst.Message.new_error(pipeline._pipeline, GLib.Error("broken on purpose"), "test")
        )
        deadline = time.monotonic() + 10.0
        while pipeline.last_error is None and time.monotonic() < deadline:
            time.sleep(0.01)
        assert "broken on purpose" in (pipeline.last_error or "")

        PipelineRestarter(pipeline, lambda _: None).poll(time.time_ns())
        assert pipeline.last_error is None
        assert pipeline.bitrate_kbps == 400
        pipeline.set_bitrate(300)
        # Timestamps start again, which tells new frames from leftover ones.
        unit = pipeline.get_au(timeout=10.0)
        while unit is not None and unit.pts_ns >= last_pts_ns:
            unit = pipeline.get_au(timeout=10.0)
        assert unit is not None and unit.keyframe
    finally:
        pipeline.stop()
