"""When the shorter keyframe interval applies, and which frames it asks for."""

from __future__ import annotations

import pytest
from rover_video.low_rate import KeyframeCounter, LowRateInterval, SmallPicture


def test_interval_shortens_at_the_threshold_and_not_above_it() -> None:
    low_rate = LowRateInterval(key_int=3, max_kbps=300)

    low_rate.update(301)
    assert low_rate.interval == 0
    low_rate.update(300)
    assert low_rate.interval == 3


def test_interval_returns_only_more_than_ten_percent_above_the_threshold() -> None:
    low_rate = LowRateInterval(key_int=3, max_kbps=300)
    low_rate.update(150)

    low_rate.update(301)
    assert low_rate.interval == 3
    low_rate.update(330)
    assert low_rate.interval == 3
    low_rate.update(331)
    assert low_rate.interval == 0


def test_a_target_inside_the_band_keeps_whichever_interval_was_in_use() -> None:
    low_rate = LowRateInterval(key_int=3, max_kbps=300)
    intervals = []
    for bitrate_kbps in (2000, 320, 300, 320, 331, 320, 299):
        low_rate.update(bitrate_kbps)
        intervals.append(low_rate.interval)

    assert intervals == [0, 0, 3, 3, 0, 0, 3]


def test_the_band_is_exact_when_ten_percent_is_not_a_whole_number() -> None:
    low_rate = LowRateInterval(key_int=3, max_kbps=305)  # leaves above 335.5
    low_rate.update(305)

    low_rate.update(335)
    assert low_rate.interval == 3
    low_rate.update(336)
    assert low_rate.interval == 0


def test_the_normal_interval_applies_until_a_target_is_known() -> None:
    assert LowRateInterval(key_int=3, max_kbps=300).interval == 0


@pytest.mark.parametrize(("key_int", "max_kbps"), [(0, 0), (0, 300), (3, 0)])
def test_either_setting_at_zero_disables_it(key_int: int, max_kbps: int) -> None:
    low_rate = LowRateInterval(key_int, max_kbps)
    low_rate.update(1)

    assert low_rate.enabled is False
    assert low_rate.interval == 0


@pytest.mark.parametrize(
    ("key_int", "max_kbps", "name"),
    [(-1, 300, "low_rate_key_int"), (3, -1, "low_rate_kbps"), (-1, 0, "low_rate_key_int")],
)
def test_negative_settings_are_refused_by_name(key_int: int, max_kbps: int, name: str) -> None:
    with pytest.raises(ValueError, match=f"{name} must not be negative"):
        LowRateInterval(key_int, max_kbps)


def _forced(interval: int, frames: int) -> list[int]:
    counter = KeyframeCounter()
    return [frame for frame in range(frames) if counter.keyframe_due(interval)]


def test_every_interval_th_frame_is_due_after_the_first() -> None:
    # The encoder starts every stream with a keyframe, so frame 0 is not forced.
    assert _forced(3, 10) == [3, 6, 9]
    assert _forced(1, 5) == [1, 2, 3, 4]


def test_no_frame_is_due_at_the_normal_interval() -> None:
    assert _forced(0, 50) == []


def test_a_keyframe_is_due_at_once_when_the_interval_shortens() -> None:
    counter = KeyframeCounter()
    assert not any(counter.keyframe_due(0) for _ in range(8))

    assert [counter.keyframe_due(3) for _ in range(5)] == [True, False, False, True, False]


def test_a_switch_shortly_after_a_forced_keyframe_keeps_counting_from_it() -> None:
    counter = KeyframeCounter()
    assert [counter.keyframe_due(2) for _ in range(3)] == [False, False, True]
    assert counter.keyframe_due(0) is False

    assert [counter.keyframe_due(3) for _ in range(2)] == [False, True]


FULL = (640, 480)


def test_small_picture_is_off_by_default() -> None:
    small = SmallPicture()
    for bitrate in (1, 300, 2000):
        small.update(bitrate)
        assert small.size(FULL) == FULL
    assert small.enabled is False


def test_small_picture_follows_the_bitrate_with_hysteresis() -> None:
    small = SmallPicture(300, 320, 240)
    sizes = []
    for bitrate in (2000, 301, 300, 330, 331, 320, 300, 150):
        small.update(bitrate)
        sizes.append(small.size(FULL))
    low = (320, 240)
    assert sizes == [FULL, FULL, low, low, FULL, FULL, low, low]


@pytest.mark.parametrize(
    ("max_kbps", "width", "height", "name"),
    [
        (-1, 320, 240, "low_res_kbps"),
        (300, 0, 240, "low_res_width"),
        (300, 321, 240, "low_res_width"),
        (300, 320, -2, "low_res_height"),
        (300, 320, 241, "low_res_height"),
    ],
)
def test_small_picture_refuses_unusable_settings(
    max_kbps: int, width: int, height: int, name: str
) -> None:
    with pytest.raises(ValueError, match=name):
        SmallPicture(max_kbps, width, height)
