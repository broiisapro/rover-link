"""The shorter low-bitrate keyframe interval on the real encoders.

Frames are numbered by timestamp, so a missing or repeated access unit shows
up as a break in the numbers. Keyframes are recognised from the encoded bytes.
"""

from __future__ import annotations

import time

import pytest
from rover_video.low_rate import LowRateInterval
from rover_video.nal import is_keyframe
from rover_video.pipeline import CODECS, FPS, AccessUnit, EncoderPipeline

LOW_KBPS = 300
NORMAL_KBPS = 2000
MEDIA_TIMEOUT_S = 60.0

# A frame already on its way into the encoder when the target changes still
# follows the old interval, so the first frames after a switch are not judged.
SWITCH_LATENCY_FRAMES = 2

# x265enc applies a new bitrate by closing its encoder and opening another,
# without collecting the frames still inside, one per frame thread. This
# happens on every H.265 bitrate change, with or without the short interval.
X265_LOST_AT_BITRATE_CHANGE = 4


def _collect(pipeline: EncoderPipeline, count: int) -> list[AccessUnit]:
    """The next ``count`` access units plus any that are already waiting."""
    units: list[AccessUnit] = []
    deadline = time.monotonic() + MEDIA_TIMEOUT_S
    while len(units) < count and time.monotonic() < deadline:
        unit = pipeline.get_au(timeout=0.5)
        if unit is not None:
            units.append(unit)
        elif pipeline.last_error:
            raise AssertionError(f"pipeline error: {pipeline.last_error}")
    assert len(units) >= count, f"{len(units)} of {count} access units arrived"
    return units + pipeline.drain()


def _numbers(units: list[AccessUnit]) -> list[int]:
    first = units[0].pts_ns
    return [round((unit.pts_ns - first) * FPS / 1e9) for unit in units]


def _keyframes(codec: str, units: list[AccessUnit]) -> list[int]:
    numbers = _numbers(units)
    return [n for n, unit in zip(numbers, units, strict=True) if is_keyframe(codec, unit.data)]


def _run(pipeline: EncoderPipeline, count: int) -> list[AccessUnit]:
    pipeline.start()
    try:
        return _collect(pipeline, count)
    finally:
        pipeline.stop()


@pytest.mark.parametrize("codec", CODECS)
def test_default_keeps_the_normal_interval_at_a_low_bitrate(codec: str) -> None:
    units = _run(EncoderPipeline(codec, LOW_KBPS), 40)

    assert _numbers(units) == list(range(len(units)))
    assert _keyframes(codec, units) == list(range(0, len(units), 15))


@pytest.mark.parametrize("codec", CODECS)
def test_short_interval_applies_from_the_startup_bitrate(codec: str) -> None:
    """No command is sent, so only the startup bitrate can have enabled it."""
    units = _run(EncoderPipeline(codec, LOW_KBPS, low_rate=LowRateInterval(1, LOW_KBPS)), 30)

    # Includes the frames that enter x265 before its first output leaves it.
    assert _numbers(units) == list(range(len(units)))
    assert _keyframes(codec, units) == list(range(len(units)))


@pytest.mark.parametrize("codec", CODECS)
def test_interval_three_leaves_at_most_two_delta_frames_in_a_row(codec: str) -> None:
    units = _run(EncoderPipeline(codec, LOW_KBPS, low_rate=LowRateInterval(3, LOW_KBPS)), 40)

    assert _numbers(units) == list(range(len(units)))
    pattern = "".join("K" if is_keyframe(codec, unit.data) else "." for unit in units)
    assert pattern.startswith("K")
    assert max(len(run) for run in pattern.split("K")) == 2, pattern


@pytest.mark.parametrize("codec", CODECS)
def test_interval_switches_live_in_both_directions(codec: str) -> None:
    """2000 -> 300 -> 2000 -> 300 kbit/s on one running pipeline."""
    key_int_max = 10
    pipeline = EncoderPipeline(
        codec, NORMAL_KBPS, key_int_max=key_int_max, low_rate=LowRateInterval(1, LOW_KBPS)
    )
    targets = (NORMAL_KBPS, LOW_KBPS, NORMAL_KBPS, LOW_KBPS)
    units: list[AccessUnit] = []
    ends: list[int] = []
    pipeline.start()
    try:
        for target in targets:
            if target != pipeline.bitrate_kbps:
                pipeline.set_bitrate(target)
            units += _collect(pipeline, 30)
            ends.append(len(units))
    finally:
        pipeline.stop()

    numbers = _numbers(units)
    last_before_switch = [numbers[end - 1] for end in ends[:-1]]
    for before, after in zip(numbers, numbers[1:], strict=False):
        missing = after - before - 1
        at_switch = any(0 <= before - n <= SWITCH_LATENCY_FRAMES for n in last_before_switch)
        allowed = X265_LOST_AT_BITRATE_CHANGE if codec == "h265" and at_switch else 0
        assert 0 <= missing <= allowed, f"frame {after} follows {before}"

    keyframes = set(_keyframes(codec, units))
    start = 0
    for phase, (target, end) in enumerate(zip(targets, ends, strict=True)):
        skip = SWITCH_LATENCY_FRAMES if phase else 0
        window = numbers[start:end][skip:]
        found = [n for n in window if n in keyframes]
        context = f"phase {phase} at {target} kbit/s, {skip} frames after the switch ignored"
        if target == LOW_KBPS:
            assert found == window, context
        else:
            spacing = [b - a for a, b in zip(found, found[1:], strict=False)]
            assert spacing and set(spacing) == {key_int_max}, f"{context}: {found}"
        start = end


@pytest.mark.parametrize("codec", CODECS)
def test_requested_keyframe_still_works_during_the_short_interval(codec: str) -> None:
    interval = 12
    pipeline = EncoderPipeline(codec, LOW_KBPS, low_rate=LowRateInterval(interval, LOW_KBPS))
    pipeline.start()
    try:
        units = _collect(pipeline, 2)
        assert pipeline.force_keyframe() is True
        units += _collect(pipeline, 28)
    finally:
        pipeline.stop()

    keyframes = _keyframes(codec, units)
    assert any(0 < n < interval for n in keyframes), keyframes
    # The request does not postpone the regular ones.
    assert {0, interval, 2 * interval} <= set(keyframes), keyframes


def test_short_interval_not_below_the_normal_one_changes_nothing() -> None:
    pipeline = EncoderPipeline(
        "h264", LOW_KBPS, key_int_max=5, low_rate=LowRateInterval(7, LOW_KBPS)
    )
    units = _run(pipeline, 20)

    assert _keyframes("h264", units) == list(range(0, len(units), 5))
