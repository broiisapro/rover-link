"""Teleop profile loading, seeded expansion and time lookup."""

import pytest
from rover_teleop.profile import (
    ProfileSpec,
    Segment,
    command_at,
    expand,
    load_profile,
    loop_duration,
)

NOMINAL = ProfileSpec(
    segments=(
        Segment(duration_s=2.0, linear_x=0.5, angular_z=0.0),
        Segment(duration_s=1.0, linear_x=0.3, angular_z=0.6),
        Segment(duration_s=1.0, linear_x=0.0, angular_z=0.0),
    ),
    jitter_duration_s=0.25,
)

EXACT = ProfileSpec(segments=NOMINAL.segments, jitter_duration_s=0.0)


def test_profile_deterministic_given_seed():
    first = expand(NOMINAL, 42)
    second = expand(NOMINAL, 42)
    other = expand(NOMINAL, 43)

    assert first == second
    assert first != other
    assert len(first) == len(NOMINAL.segments)
    for expanded, nominal in zip(first, NOMINAL.segments, strict=True):
        assert expanded.linear_x == nominal.linear_x
        assert expanded.angular_z == nominal.angular_z
        assert 0.0 < expanded.duration_s <= nominal.duration_s + NOMINAL.jitter_duration_s
        assert abs(expanded.duration_s - nominal.duration_s) <= NOMINAL.jitter_duration_s


def test_expand_zero_jitter_is_identity():
    assert expand(EXACT, 7) == EXACT.segments


def test_command_at_covers_segments_and_wraps():
    segments = expand(EXACT, 42)
    assert loop_duration(segments) == pytest.approx(4.0)

    assert command_at(segments, 0.0) == segments[0]
    assert command_at(segments, 1.999) == segments[0]
    assert command_at(segments, 2.0) == segments[1]
    assert command_at(segments, 2.999) == segments[1]
    assert command_at(segments, 3.0) == segments[2]
    assert command_at(segments, 4.0) == segments[0]
    assert command_at(segments, 6.0) == segments[1]
    assert command_at(segments, 25.5) == command_at(segments, 1.5)


def test_committed_profile_has_straight_turn_and_stop_segments():
    spec = load_profile()

    assert spec.segments
    assert spec.jitter_duration_s > 0
    assert any(s.linear_x != 0 and s.angular_z == 0 for s in spec.segments)
    assert any(s.linear_x == 0 and s.angular_z != 0 for s in spec.segments)
    assert any(s.linear_x == 0 and s.angular_z == 0 for s in spec.segments)

    expanded = expand(spec, 42)
    assert loop_duration(expanded) > 0
    assert command_at(expanded, 1e9) == command_at(expanded, 1e9 % loop_duration(expanded))


def test_load_profile_rejects_malformed_files(tmp_path):
    cases = {
        "not-a-mapping.yaml": "- 1\n- 2\n",
        "missing-jitter.yaml": "segments:\n  - {duration_s: 1.0, linear_x: 0.0, angular_z: 0.0}\n",
        "empty-segments.yaml": "jitter_duration_s: 0.1\nsegments: []\n",
        "unknown-top-field.yaml": (
            "jitter_duration_s: 0.1\nsegments:\n"
            "  - {duration_s: 1.0, linear_x: 0.0, angular_z: 0.0}\nextra: 1\n"
        ),
        "unknown-segment-field.yaml": (
            "jitter_duration_s: 0.1\nsegments:\n"
            "  - {duration_s: 1.0, linear_x: 0.0, angular_z: 0.0, note: x}\n"
        ),
        "negative-duration.yaml": (
            "jitter_duration_s: 0.1\nsegments:\n"
            "  - {duration_s: -1.0, linear_x: 0.0, angular_z: 0.0}\n"
        ),
        "jitter-too-large.yaml": (
            "jitter_duration_s: 2.0\nsegments:\n"
            "  - {duration_s: 1.0, linear_x: 0.0, angular_z: 0.0}\n"
        ),
        "non-numeric-velocity.yaml": (
            "jitter_duration_s: 0.1\nsegments:\n"
            "  - {duration_s: 1.0, linear_x: fast, angular_z: 0.0}\n"
        ),
    }
    for name, text in cases.items():
        path = tmp_path / name
        path.write_text(text, encoding="utf-8")
        with pytest.raises(ValueError):
            load_profile(path)

    with pytest.raises(FileNotFoundError):
        load_profile(tmp_path / "absent.yaml")
