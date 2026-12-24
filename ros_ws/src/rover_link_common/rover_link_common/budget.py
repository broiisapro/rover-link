"""Bandwidth budget: the profile loader, the allocator and the token bucket.

The rules the allocator and the bucket satisfy (FR-1.9) are in their
docstrings.
"""

from __future__ import annotations

import time
from collections.abc import Callable
from dataclasses import dataclass, field
from pathlib import Path

import yaml

from rover_link_common.classes import TopicClass
from rover_link_common.paths import config_dir
from rover_link_common.topics import RADIOS


@dataclass
class ClassBudget:
    """Reserved and maximum rate for one class."""

    reserve_kbps: float
    max_kbps: float


@dataclass
class RadioBudget:
    """The classes one radio carries, in the order their reserves are met.

    ``limit_kbps`` is the radio's fixed rate, or None for the radio whose
    capacity is measured. That is the radio that carries video.
    """

    limit_kbps: float | None
    classes: tuple[TopicClass, ...]


@dataclass
class BudgetConfig:
    """The parsed budget.yaml for one profile.

    ``radios`` is empty on a profile with a single radio, which all classes
    share.
    """

    enabled: bool
    classes: dict[TopicClass, ClassBudget]
    video_min_kbps: float
    video_max_kbps: float
    telemetry_tiers: list[tuple[float, float]]
    radios: dict[str, RadioBudget] = field(default_factory=dict)

    def sharing_with(self, cls: TopicClass) -> tuple[TopicClass, ...]:
        """Every class on the same radio as ``cls``, itself included."""
        radio = self.radio_of(cls)
        return tuple(TopicClass) if radio is None else self.radios[radio].classes

    def radio_of(self, cls: TopicClass) -> str | None:
        """The radio that carries a class, or None on a one-radio profile."""
        return next((name for name, radio in self.radios.items() if cls in radio.classes), None)


def load_budget(profile: str) -> BudgetConfig:
    """Load and validate configs/profiles/<profile>/budget.yaml."""
    path = config_dir() / "profiles" / profile / "budget.yaml"
    if not path.is_file():
        raise ValueError(f"unknown profile: {path} is missing")
    with path.open(encoding="utf-8") as handle:
        data = yaml.safe_load(handle)
    if not isinstance(data, dict):
        raise ValueError(f"{path}: expected a mapping")

    enabled = data.get("enabled")
    if not isinstance(enabled, bool):
        raise ValueError(f"{path}: 'enabled' must be a boolean")

    raw_classes = data.get("classes")
    if not isinstance(raw_classes, dict) or not raw_classes:
        raise ValueError(f"{path}: expected a non-empty 'classes' mapping")
    classes: dict[TopicClass, ClassBudget] = {}
    for name, entry in raw_classes.items():
        try:
            cls = TopicClass(str(name))
        except ValueError:
            raise ValueError(f"{path}: unknown class {name!r}") from None
        if not isinstance(entry, dict):
            raise ValueError(f"{path}: class {name!r} must be a mapping")
        unknown = set(entry) - {"reserve_kbps", "max_kbps"}
        if unknown:
            raise ValueError(f"{path}: class {name!r} has unknown field(s): {sorted(unknown)}")
        reserve = entry.get("reserve_kbps")
        maximum = entry.get("max_kbps")
        if not isinstance(reserve, (int, float)) or isinstance(reserve, bool):
            raise ValueError(f"{path}: class {name!r} needs a numeric reserve_kbps")
        if not isinstance(maximum, (int, float)) or isinstance(maximum, bool):
            raise ValueError(f"{path}: class {name!r} needs a numeric max_kbps")
        if reserve < 0 or maximum < 0 or reserve > maximum:
            raise ValueError(f"{path}: class {name!r} needs 0 <= reserve_kbps <= max_kbps")
        classes[cls] = ClassBudget(float(reserve), float(maximum))

    video_min = data.get("video_min_kbps")
    video_max = data.get("video_max_kbps")
    for label, value in (("video_min_kbps", video_min), ("video_max_kbps", video_max)):
        if not isinstance(value, (int, float)) or isinstance(value, bool) or value < 0:
            raise ValueError(f"{path}: {label} must be a non-negative number")
    if video_min > video_max:
        raise ValueError(f"{path}: video_min_kbps must not exceed video_max_kbps")

    raw_tiers = data.get("telemetry_tiers")
    if not isinstance(raw_tiers, list) or not raw_tiers:
        raise ValueError(f"{path}: 'telemetry_tiers' must be a non-empty list")
    tiers: list[tuple[float, float]] = []
    for index, tier in enumerate(raw_tiers):
        if (
            not isinstance(tier, list)
            or len(tier) != 2
            or not all(
                isinstance(value, (int, float)) and not isinstance(value, bool) for value in tier
            )
        ):
            raise ValueError(f"{path}: telemetry_tiers[{index}] must be [min_alloc_kbps, hz]")
        tiers.append((float(tier[0]), float(tier[1])))

    return BudgetConfig(
        enabled=enabled,
        classes=classes,
        video_min_kbps=float(video_min),
        video_max_kbps=float(video_max),
        telemetry_tiers=tiers,
        radios=_load_radios(path, data.get("radios"), classes),
    )


def _load_radios(
    path: Path, raw: object, classes: dict[TopicClass, ClassBudget]
) -> dict[str, RadioBudget]:
    """Validate the optional ``radios`` mapping of a two-radio profile."""
    if raw is None:
        return {}
    if not isinstance(raw, dict) or set(raw) != set(RADIOS):
        raise ValueError(f"{path}: 'radios' must describe exactly {', '.join(RADIOS)}")
    radios: dict[str, RadioBudget] = {}
    carried: list[TopicClass] = []
    for name, entry in raw.items():
        if not isinstance(entry, dict) or set(entry) != {"limit_kbps", "classes"}:
            raise ValueError(f"{path}: radio {name!r} needs exactly limit_kbps and classes")
        names = entry["classes"]
        if not isinstance(names, list) or not names:
            raise ValueError(f"{path}: radio {name!r} needs a list of classes")
        order = []
        for item in names:
            if item not in [cls.value for cls in classes]:
                raise ValueError(f"{path}: radio {name!r} carries {item!r}, which has no budget")
            order.append(TopicClass(item))
        limit = entry["limit_kbps"]
        if TopicClass.VIDEO in order:
            if limit is not None:
                raise ValueError(
                    f"{path}: radio {name!r} carries video, so its capacity is measured: "
                    "limit_kbps must be null"
                )
        elif isinstance(limit, bool) or not isinstance(limit, (int, float)) or not limit > 0:
            raise ValueError(f"{path}: radio {name!r} needs a limit_kbps above 0")
        else:
            limit = float(limit)
            reserved = sum(classes[cls].reserve_kbps for cls in order)
            if reserved > limit:
                raise ValueError(
                    f"{path}: radio {name!r} reserves {reserved:g} kbit/s of its {limit:g}"
                )
        radios[name] = RadioBudget(limit, tuple(order))
        carried += order
    if sorted(carried) != sorted(classes):
        raise ValueError(f"{path}: every class must be on exactly one radio")
    return radios


_RESERVE_PRIORITY = (
    TopicClass.ESTOP,
    TopicClass.TELEOP,
    TopicClass.LINK,
    TopicClass.TELEMETRY,
    TopicClass.VIDEO_THUMB,
    TopicClass.SCIENCE,
)


def allocate(capacity_kbps: float, cfg: BudgetConfig) -> dict[TopicClass, float]:
    """Split a measured capacity among the classes (FR-1.9).

    Satisfies the class reserves in priority order (estop, teleop, link,
    telemetry, video_thumb, science), caps each class at its max_kbps, and gives
    video the remainder clamped to [video_min_kbps, video_max_kbps]. If capacity
    is below the sum of reserves, lower classes are cut to zero in reverse
    priority order. Estop and teleop come first, so they keep their full
    reserves as long as the capacity covers those two. Below that estop is
    served before teleop, and teleop's share can reach zero.

    On a two-radio profile each radio is split like this on its own, in the
    order its classes are listed. ``capacity_kbps`` is then the capacity of the
    radio that carries video; the other one has a fixed limit, so what happens
    on the video radio cannot take anything from the control classes.
    """
    allocation: dict[TopicClass, float] = {cls: 0.0 for cls in TopicClass}
    capacity = max(0.0, float(capacity_kbps))
    if not cfg.radios:
        _split(capacity, cfg, _RESERVE_PRIORITY, True, allocation)
    for radio in cfg.radios.values():
        _split(
            capacity if radio.limit_kbps is None else radio.limit_kbps,
            cfg,
            tuple(cls for cls in radio.classes if cls is not TopicClass.VIDEO),
            TopicClass.VIDEO in radio.classes,
            allocation,
        )
    return allocation


def _split(
    capacity_kbps: float,
    cfg: BudgetConfig,
    reserves: tuple[TopicClass, ...],
    carries_video: bool,
    allocation: dict[TopicClass, float],
) -> None:
    """Fill ``allocation`` for the classes that share one capacity."""
    remaining = capacity_kbps
    reserves_met = True
    for cls in reserves:
        entry = cfg.classes.get(cls)
        if entry is None:
            continue
        want = min(float(entry.reserve_kbps), float(entry.max_kbps))
        granted = min(want, remaining)
        allocation[cls] = granted
        remaining -= granted
        if granted < want:
            reserves_met = False

    # Video takes whatever is left once every reserve is met. It is kept off
    # entirely while reserves are still being starved, and when the leftover
    # cannot cover its minimum: a sub-minimum stream is not worth the bytes.
    video = cfg.classes.get(TopicClass.VIDEO)
    if carries_video and video is not None and reserves_met and remaining >= cfg.video_min_kbps:
        allocation[TopicClass.VIDEO] = min(
            remaining,
            float(cfg.video_max_kbps),
            float(video.max_kbps),
        )


class ClassRateLimiter:
    """Token bucket gating one class's offered rate (FR-1.9)."""

    def __init__(
        self,
        rate_kbps: float,
        burst_bytes: int,
        clock: Callable[[], float] = time.monotonic,
    ) -> None:
        self.rate_kbps = float(rate_kbps)
        self.burst_bytes = int(burst_bytes)
        self.clock = clock
        self._tokens = float(max(0, self.burst_bytes))
        self._last_s = clock()

    def _refill(self) -> None:
        now = self.clock()
        elapsed = now - self._last_s
        self._last_s = now
        if elapsed <= 0:
            return
        if self.rate_kbps <= 0:
            self._tokens = float(max(0, self.burst_bytes))
            return
        refill = elapsed * self.rate_kbps * 1000.0 / 8.0
        self._tokens = min(float(max(0, self.burst_bytes)), self._tokens + refill)

    def try_consume(self, nbytes: int) -> bool:
        """True if nbytes can be sent now, consuming them from the bucket."""
        size = int(nbytes)
        if size <= 0:
            return True
        if self.rate_kbps <= 0:
            return True
        if size > self.burst_bytes:
            return False
        self._refill()
        if self._tokens < size:
            return False
        self._tokens -= size
        return True

    def set_rate(self, rate_kbps: float) -> None:
        """Change the refill rate without discarding the current tokens."""
        self._refill()
        self.rate_kbps = float(rate_kbps)
        if self.rate_kbps <= 0:
            self._tokens = float(max(0, self.burst_bytes))
