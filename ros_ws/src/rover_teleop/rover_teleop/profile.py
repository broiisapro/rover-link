"""Scripted teleop drives: load, deterministic expansion and lookup.

The profile file (``configs/teleop_profile.yaml``) holds nominal segments of
straight driving, turns and stops: a default drive that repeats, and named
drives that run once along a planned path. :func:`expand` adds a seeded, bounded
jitter to the segment lengths, so the same seed always yields the same command
sequence and different seeds yield different ones. Velocities are not jittered:
a stop segment means exactly zero command.
"""

from __future__ import annotations

import math
import random
from dataclasses import dataclass
from pathlib import Path

import yaml
from rover_link_common.paths import config_dir

_FIELDS = ("duration_s", "linear_x", "angular_z")
_DRIVE_FIELDS = ("jitter_duration_s", "segments")


@dataclass(frozen=True)
class Segment:
    """One commanded segment of a drive."""

    duration_s: float
    linear_x: float
    angular_z: float


#: What a held or finished drive commands.
STOP = Segment(duration_s=0.0, linear_x=0.0, angular_z=0.0)


@dataclass(frozen=True)
class ProfileSpec:
    """The nominal profile before seeded expansion."""

    segments: tuple[Segment, ...]
    jitter_duration_s: float
    #: The default drive repeats; a named drive ends at rest.
    loop: bool = True
    #: A named drive keeps its turns exact, so its path keeps its shape.
    jitter_turns: bool = True


def _number(value: object, where: str) -> float:
    if not isinstance(value, (int, float)) or isinstance(value, bool):
        raise ValueError(f"{where}: expected a number, got {value!r}")
    if not math.isfinite(value):
        raise ValueError(f"{where}: expected a finite number, got {value!r}")
    return float(value)


def _read(path: str | Path | None) -> tuple[Path, dict]:
    profile_path = Path(path) if path is not None else config_dir() / "teleop_profile.yaml"
    if not profile_path.is_file():
        raise FileNotFoundError(f"teleop profile not found: {profile_path}")

    with profile_path.open(encoding="utf-8") as handle:
        data = yaml.safe_load(handle)
    if not isinstance(data, dict):
        raise ValueError(f"{profile_path}: expected a mapping")
    return profile_path, data


def _parse(data: object, where: str, *, named: bool) -> ProfileSpec:
    """Validate one drive: its jitter and its segments."""
    if not isinstance(data, dict):
        raise ValueError(f"{where}: expected a mapping")
    missing = [field for field in _DRIVE_FIELDS if field not in data]
    if missing:
        raise ValueError(f"{where}: missing field(s): {', '.join(missing)}")
    extra = [field for field in data if field not in _DRIVE_FIELDS]
    if extra:
        raise ValueError(f"{where}: unknown field(s): {', '.join(map(str, extra))}")

    jitter = _number(data["jitter_duration_s"], f"{where} jitter_duration_s")
    if jitter < 0:
        raise ValueError(f"{where}: jitter_duration_s must be >= 0")

    raw_segments = data["segments"]
    if not isinstance(raw_segments, list) or not raw_segments:
        raise ValueError(f"{where}: 'segments' must be a non-empty list")

    segments: list[Segment] = []
    for index, entry in enumerate(raw_segments):
        segment_where = f"{where} segment #{index}"
        if not isinstance(entry, dict):
            raise ValueError(f"{segment_where}: expected a mapping")
        missing = [field for field in _FIELDS if field not in entry]
        if missing:
            raise ValueError(f"{segment_where}: missing field(s): {', '.join(missing)}")
        extra = [field for field in entry if field not in _FIELDS]
        if extra:
            raise ValueError(f"{segment_where}: unknown field(s): {', '.join(map(str, extra))}")
        duration = _number(entry["duration_s"], f"{segment_where} duration_s")
        if duration <= 0:
            raise ValueError(f"{segment_where}: duration_s must be > 0")
        if jitter >= duration:
            raise ValueError(f"{segment_where}: jitter_duration_s must be smaller than duration_s")
        segments.append(
            Segment(
                duration_s=duration,
                linear_x=_number(entry["linear_x"], f"{segment_where} linear_x"),
                angular_z=_number(entry["angular_z"], f"{segment_where} angular_z"),
            )
        )

    return ProfileSpec(
        segments=tuple(segments),
        jitter_duration_s=jitter,
        loop=not named,
        jitter_turns=not named,
    )


def _parse_all(path: Path, data: dict) -> tuple[ProfileSpec, dict[str, ProfileSpec]]:
    """The default drive and every named one; one bad drive rejects the file."""
    data = dict(data)
    raw_drives = data.pop("drives", {})
    if not isinstance(raw_drives, dict):
        raise ValueError(f"{path}: 'drives' must map names to drives")
    default = _parse(data, str(path), named=False)
    drives = {
        str(name): _parse(entry, f"{path} drive {name}", named=True)
        for name, entry in raw_drives.items()
    }
    return default, drives


def load_profile(path: str | Path | None = None, drive: str = "") -> ProfileSpec:
    """Read and validate the teleop profile; return the default or a named drive.

    Raises ValueError on a malformed file or an unknown drive, and
    FileNotFoundError when the profile does not exist.
    """
    profile_path, data = _read(path)
    default, drives = _parse_all(profile_path, data)
    if not drive:
        return default
    if drive not in drives:
        raise ValueError(f"unknown drive {drive!r}: choose from {', '.join(drives) or 'none'}")
    return drives[drive]


def drive_names(path: str | Path | None = None) -> tuple[str, ...]:
    """Names of the drives in the profile, in file order, without the default."""
    profile_path, data = _read(path)
    return tuple(_parse_all(profile_path, data)[1])


def expand(spec: ProfileSpec, seed: int) -> tuple[Segment, ...]:
    """Expand nominal segments with seeded, bounded length jitter.

    Deterministic for a given ``(spec, seed)`` pair: the jitter is drawn from a
    private ``random.Random(seed)`` in segment order, one draw per segment. The
    draw is made, but not applied, for the turns of a named drive.
    """
    rng = random.Random(seed)
    jitter = spec.jitter_duration_s
    expanded: list[Segment] = []
    for segment in spec.segments:
        draw = rng.uniform(-jitter, jitter)
        exact = segment.angular_z != 0.0 and not spec.jitter_turns
        duration = segment.duration_s if exact else segment.duration_s + draw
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


def command_at(segments: tuple[Segment, ...], t_s: float, loop: bool = True) -> Segment:
    """The segment active at time ``t_s``.

    A looping drive wraps around; any other commands :data:`STOP` once it is over.
    Before its start, a negative time, no drive commands anything.
    """
    total = loop_duration(segments)
    if t_s < 0 or (not loop and t_s >= total):
        return STOP
    offset = t_s % total
    for segment in segments:
        if offset < segment.duration_s:
            return segment
        offset -= segment.duration_s
    return segments[-1]


class DriveClock:
    """Where a drive is in time, and whether it is being held.

    A held drive commands a stop. Releasing it starts it from its beginning, so
    a run can wait for its own start and still follow the planned path.
    """

    def __init__(
        self, segments: tuple[Segment, ...], *, loop: bool, start_ns: int, held: bool
    ) -> None:
        self._segments = segments
        self._loop = loop
        self._start_ns = start_ns
        self._held = held

    def set_held(self, held: bool, now_ns: int) -> None:
        """Hold or release; repeating the current value changes nothing."""
        if self._held and not held:
            self._start_ns = now_ns
        self._held = held

    def command(self, now_ns: int) -> Segment:
        if self._held:
            return STOP
        return command_at(self._segments, (now_ns - self._start_ns) / 1e9, self._loop)
