"""Scripted teleop profile: load, deterministic expansion and lookup.

The profile file (``configs/teleop_profile.yaml``) holds nominal segments of
straight driving, turns and stops. :func:`expand` adds a seeded, bounded jitter
to every segment length, so the same seed always yields the same command
sequence and different seeds yield different ones. Velocities are not jittered:
a stop segment means exactly zero command.
"""

from __future__ import annotations

import random
from dataclasses import dataclass
from pathlib import Path

import yaml
from rover_link_common.paths import config_dir

_FIELDS = ("duration_s", "linear_x", "angular_z")
_TOP_FIELDS = ("jitter_duration_s", "segments")


@dataclass(frozen=True)
class Segment:
    """One commanded segment of the looped profile."""

    duration_s: float
    linear_x: float
    angular_z: float


@dataclass(frozen=True)
class ProfileSpec:
    """The nominal profile before seeded expansion."""

    segments: tuple[Segment, ...]
    jitter_duration_s: float


def _number(value: object, where: str) -> float:
    if not isinstance(value, (int, float)) or isinstance(value, bool):
        raise ValueError(f"{where}: expected a number, got {value!r}")
    return float(value)


def load_profile(path: str | Path | None = None) -> ProfileSpec:
    """Read and validate the teleop profile.

    Raises ValueError on a malformed file, and FileNotFoundError when the
    profile does not exist.
    """
    profile_path = Path(path) if path is not None else config_dir() / "teleop_profile.yaml"
    if not profile_path.is_file():
        raise FileNotFoundError(f"teleop profile not found: {profile_path}")

    with profile_path.open(encoding="utf-8") as handle:
        data = yaml.safe_load(handle)
    if not isinstance(data, dict):
        raise ValueError(f"{profile_path}: expected a mapping")
    missing = [field for field in _TOP_FIELDS if field not in data]
    if missing:
        raise ValueError(f"{profile_path}: missing field(s): {', '.join(missing)}")
    extra = [field for field in data if field not in _TOP_FIELDS]
    if extra:
        raise ValueError(f"{profile_path}: unknown field(s): {', '.join(extra)}")

    jitter = _number(data["jitter_duration_s"], f"{profile_path} jitter_duration_s")
    if jitter < 0:
        raise ValueError(f"{profile_path}: jitter_duration_s must be >= 0")

    raw_segments = data["segments"]
    if not isinstance(raw_segments, list) or not raw_segments:
        raise ValueError(f"{profile_path}: 'segments' must be a non-empty list")

    segments: list[Segment] = []
    for index, entry in enumerate(raw_segments):
        where = f"{profile_path} segment #{index}"
        if not isinstance(entry, dict):
            raise ValueError(f"{where}: expected a mapping")
        missing = [field for field in _FIELDS if field not in entry]
        if missing:
            raise ValueError(f"{where}: missing field(s): {', '.join(missing)}")
        extra = [field for field in entry if field not in _FIELDS]
        if extra:
            raise ValueError(f"{where}: unknown field(s): {', '.join(extra)}")
        duration = _number(entry["duration_s"], f"{where} duration_s")
        if duration <= 0:
            raise ValueError(f"{where}: duration_s must be > 0")
        if jitter >= duration:
            raise ValueError(f"{where}: jitter_duration_s must be smaller than duration_s")
        segments.append(
            Segment(
                duration_s=duration,
                linear_x=_number(entry["linear_x"], f"{where} linear_x"),
                angular_z=_number(entry["angular_z"], f"{where} angular_z"),
            )
        )

    return ProfileSpec(segments=tuple(segments), jitter_duration_s=jitter)


def expand(spec: ProfileSpec, seed: int) -> tuple[Segment, ...]:
    """Expand nominal segments with seeded, bounded length jitter.

    Deterministic for a given ``(spec, seed)`` pair: the jitter is drawn from a
    private ``random.Random(seed)`` in segment order, one draw per segment.
    """
    rng = random.Random(seed)
    jitter = spec.jitter_duration_s
    expanded: list[Segment] = []
    for segment in spec.segments:
        duration = segment.duration_s + rng.uniform(-jitter, jitter)
        expanded.append(
            Segment(
                duration_s=duration,
                linear_x=segment.linear_x,
                angular_z=segment.angular_z,
            )
        )
    return tuple(expanded)


def loop_duration(segments: tuple[Segment, ...]) -> float:
    """Total duration of one pass through the profile."""
    if not segments:
        raise ValueError("profile has no segments")
    return sum(segment.duration_s for segment in segments)


def command_at(segments: tuple[Segment, ...], t_s: float) -> Segment:
    """The segment active at time ``t_s``, wrapping around the loop."""
    total = loop_duration(segments)
    offset = t_s % total
    for segment in segments:
        if offset < segment.duration_s:
            return segment
        offset -= segment.duration_s
    return segments[-1]
