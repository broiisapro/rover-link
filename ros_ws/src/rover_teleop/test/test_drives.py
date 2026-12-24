"""Named drives: loading, geometry, and the default drive staying as it was."""

from __future__ import annotations

import math

import pytest
from rover_teleop.profile import (
    STOP,
    DriveClock,
    Segment,
    command_at,
    drive_names,
    expand,
    load_profile,
    loop_duration,
)

NAMED = ("out_and_back_600m", "ridge_occlusion", "crater_descent", "out_of_range")
SEEDS = (0, 1, 7, 42, 1234)
SECOND = 1_000_000_000

#: The default drive as every published measurement ran it.
DEFAULT_SEGMENTS = (
    Segment(6.0, 0.5, 0.0),
    Segment(3.0, 0.3, 0.6),
    Segment(3.0, 0.0, 0.0),
    Segment(5.0, 0.4, -0.5),
    Segment(4.0, -0.3, 0.0),
    Segment(2.0, 0.0, 0.8),
    Segment(2.0, 0.0, 0.0),
)
DEFAULT_DURATIONS_SEED_42 = (
    6.139426798457884,
    2.525010755222667,
    2.7750293183691195,
    4.723210738148823,
    4.236471214164013,
    2.176699487422911,
    2.3921795677048454,
)


def track(segments: tuple[Segment, ...]) -> list[tuple[float, float, float, float]]:
    """(time, x, y, heading) at every segment boundary; every turn is on the spot."""
    t = x = y = heading = 0.0
    points = [(t, x, y, heading)]
    for segment in segments:
        assert segment.linear_x == 0.0 or segment.angular_z == 0.0
        x += segment.linear_x * segment.duration_s * math.cos(heading)
        y += segment.linear_x * segment.duration_s * math.sin(heading)
        heading += segment.angular_z * segment.duration_s
        t += segment.duration_s
        points.append((t, x, y, heading))
    return points


def seconds_inside(segments: tuple[Segment, ...], x_from: float, x_to: float) -> float:
    """Time spent with x between two marks, for a drive that only goes forward in x."""
    points = track(segments)
    total = 0.0
    for (t0, x0, _, _), (t1, x1, _, _) in zip(points, points[1:], strict=False):
        if x1 > x0:
            overlap = max(0.0, min(x1, x_to) - max(x0, x_from))
            total += (t1 - t0) * overlap / (x1 - x0)
    return total


def test_default_drive_is_unchanged() -> None:
    spec = load_profile()

    assert spec.segments == DEFAULT_SEGMENTS
    assert spec.jitter_duration_s == 0.5
    assert spec.loop is True
    expanded = expand(spec, 42)
    assert [s.duration_s for s in expanded] == pytest.approx(DEFAULT_DURATIONS_SEED_42, abs=1e-12)
    assert command_at(expanded, loop_duration(expanded) + 1.0) == expanded[0]


def test_committed_drives_are_the_named_ones() -> None:
    assert drive_names() == NAMED


@pytest.mark.parametrize("name", NAMED)
def test_named_drive_loads_and_is_deterministic(name: str) -> None:
    spec = load_profile(drive=name)

    assert expand(spec, 42) == expand(spec, 42)
    assert expand(spec, 42) != expand(spec, 43)


@pytest.mark.parametrize("name", NAMED)
def test_named_drive_ends_at_rest_instead_of_looping(name: str) -> None:
    spec = load_profile(drive=name)
    segments = expand(spec, 42)

    assert spec.loop is False
    assert command_at(segments, loop_duration(segments) - 0.01, loop=False) == segments[-1]
    assert command_at(segments, loop_duration(segments), loop=False) == STOP
    assert command_at(segments, 1e6, loop=False) == STOP


@pytest.mark.parametrize("seed", SEEDS)
@pytest.mark.parametrize("name", NAMED)
def test_jitter_never_changes_a_turn(name: str, seed: int) -> None:
    spec = load_profile(drive=name)

    for nominal, expanded in zip(spec.segments, expand(spec, seed), strict=True):
        if nominal.angular_z != 0.0:
            assert expanded == nominal
        assert abs(expanded.duration_s - nominal.duration_s) <= spec.jitter_duration_s


@pytest.mark.parametrize("seed", SEEDS)
def test_out_and_back_covers_600_m_and_comes_home(seed: int) -> None:
    segments = expand(load_profile(drive="out_and_back_600m"), seed)
    points = track(segments)

    travelled = sum(abs(s.linear_x) * s.duration_s for s in segments)
    assert travelled == pytest.approx(600.0, abs=2.0)
    assert max(x for _, x, _, _ in points) == pytest.approx(300.0, abs=1.0)
    assert math.hypot(points[-1][1], points[-1][2]) <= 2.0
    assert abs(points[-1][3]) == pytest.approx(math.pi, abs=1e-6)


@pytest.mark.parametrize("seed", SEEDS)
def test_ridge_occlusion_crosses_the_whole_blocked_stretch(seed: int) -> None:
    segments = expand(load_profile(drive="ridge_occlusion"), seed)
    end_x = track(segments)[-1][1]

    assert end_x > 100.0 + 20.0
    assert seconds_inside(segments, 60.0, 100.0) == pytest.approx(20.0, abs=1e-9)


@pytest.mark.parametrize("seed", SEEDS)
def test_crater_floor_takes_exactly_six_seconds(seed: int) -> None:
    segments = expand(load_profile(drive="crater_descent"), seed)
    end_x = track(segments)[-1][1]

    assert end_x > 66.0 + 20.0
    assert seconds_inside(segments, 60.0, 66.0) == pytest.approx(6.0, abs=1e-9)


def test_unknown_drive_names_the_ones_that_exist() -> None:
    with pytest.raises(ValueError, match="nowhere.*out_and_back_600m"):
        load_profile(drive="nowhere")


@pytest.mark.parametrize(
    "drives",
    [
        "drives: 3\n",
        "drives:\n  a: 3\n",
        "drives:\n  a: {segments: []}\n",
        "drives:\n  a: {jitter_duration_s: 0.0, segments: []}\n",
        "drives:\n  a:\n    jitter_duration_s: 0.0\n    note: x\n    segments:\n"
        "      - {duration_s: 1.0, linear_x: 0.0, angular_z: 0.0}\n",
        *(
            "drives:\n  a:\n    jitter_duration_s: 0.0\n    segments:\n"
            f"      - {{duration_s: 1.0, linear_x: {value}, angular_z: 0.0}}\n"
            for value in (".nan", ".inf")
        ),
    ],
)
def test_malformed_drives_are_rejected(tmp_path, drives: str) -> None:
    path = tmp_path / "profile.yaml"
    path.write_text(
        "jitter_duration_s: 0.1\nsegments:\n"
        "  - {duration_s: 1.0, linear_x: 0.1, angular_z: 0.0}\n" + drives,
        encoding="utf-8",
    )

    with pytest.raises(ValueError):
        load_profile(path, drive="a")
    with pytest.raises(ValueError):
        load_profile(path)


SHORT = (Segment(1.0, 2.0, 0.0), Segment(1.0, 0.0, 0.5))


def test_clock_runs_from_the_start_when_not_held() -> None:
    clock = DriveClock(SHORT, loop=False, start_ns=5 * SECOND, held=False)

    assert clock.command(5 * SECOND) == SHORT[0]
    assert clock.command(6 * SECOND) == SHORT[1]
    assert clock.command(7 * SECOND) == STOP


def test_held_clock_stands_still_and_starts_from_the_beginning_when_released() -> None:
    clock = DriveClock(SHORT, loop=False, start_ns=0, held=True)

    assert clock.command(0) == STOP
    assert clock.command(90 * SECOND) == STOP

    clock.set_held(False, 100 * SECOND)
    assert clock.command(100 * SECOND) == SHORT[0]
    assert clock.command(101 * SECOND) == SHORT[1]


def test_repeated_release_does_not_restart_the_drive() -> None:
    clock = DriveClock(SHORT, loop=False, start_ns=0, held=False)

    clock.set_held(False, SECOND)

    assert clock.command(SECOND) == SHORT[1]


def test_holding_mid_drive_stops_and_the_next_release_starts_over() -> None:
    clock = DriveClock(SHORT, loop=False, start_ns=0, held=False)

    clock.set_held(True, SECOND // 2)
    assert clock.command(SECOND // 2) == STOP

    clock.set_held(False, 10 * SECOND)
    assert clock.command(10 * SECOND) == SHORT[0]


@pytest.mark.parametrize("name", ["", *NAMED])
def test_nothing_is_driven_before_the_start(name: str) -> None:
    spec = load_profile(drive=name)
    segments = expand(spec, 42)

    for t_s in (-0.001, -5.0, -1000.0):
        assert command_at(segments, t_s, loop=spec.loop) == STOP
