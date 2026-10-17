"""QoS profiles rendered from configs/profiles/<profile>/qos_profiles.yaml.

This is the only module in the repository that constructs an rclpy QoSProfile.
"""

from __future__ import annotations

from functools import cache
from pathlib import Path
from typing import Any

import rclpy.duration
import rclpy.qos
import yaml

from rover_link_common.classes import TopicClass
from rover_link_common.paths import config_dir

_RELIABILITY = {
    "reliable": rclpy.qos.ReliabilityPolicy.RELIABLE,
    "best_effort": rclpy.qos.ReliabilityPolicy.BEST_EFFORT,
}
_HISTORY = {
    "keep_last": rclpy.qos.HistoryPolicy.KEEP_LAST,
    "keep_all": rclpy.qos.HistoryPolicy.KEEP_ALL,
}
_DURABILITY = {
    "volatile": rclpy.qos.DurabilityPolicy.VOLATILE,
    "transient_local": rclpy.qos.DurabilityPolicy.TRANSIENT_LOCAL,
}
_ZENOH_PRIORITIES = {
    "real_time",
    "interactive_high",
    "interactive_low",
    "data_high",
    "data",
    "data_low",
    "background",
}
_CONGESTION_CONTROL = {"drop", "block"}

_REQUIRED_FIELDS = ("reliability", "history", "depth", "durability")
_OPTIONAL_FIELDS = ("deadline_ms", "zenoh_priority", "congestion_control")
_ALLOWED_FIELDS = _REQUIRED_FIELDS + _OPTIONAL_FIELDS


def _validate_entry(entry: Any, where: str) -> None:
    if not isinstance(entry, dict):
        raise ValueError(f"{where}: expected a mapping")
    for field in _REQUIRED_FIELDS:
        if field not in entry:
            raise ValueError(f"{where}: missing field {field!r}")
    for field in entry:
        if field not in _ALLOWED_FIELDS:
            raise ValueError(f"{where}: unknown field {field!r}")
    if entry["reliability"] not in _RELIABILITY:
        raise ValueError(f"{where}: unknown reliability {entry['reliability']!r}")
    if entry["history"] not in _HISTORY:
        raise ValueError(f"{where}: unknown history {entry['history']!r}")
    if entry["durability"] not in _DURABILITY:
        raise ValueError(f"{where}: unknown durability {entry['durability']!r}")
    depth = entry["depth"]
    if not isinstance(depth, int) or isinstance(depth, bool) or depth < 1:
        raise ValueError(f"{where}: depth must be a positive integer")
    deadline_ms = entry.get("deadline_ms")
    if deadline_ms is not None and (
        not isinstance(deadline_ms, (int, float))
        or isinstance(deadline_ms, bool)
        or deadline_ms < 0
    ):
        raise ValueError(f"{where}: deadline_ms must be null or a non-negative number")
    priority = entry.get("zenoh_priority")
    if priority is not None and priority not in _ZENOH_PRIORITIES:
        raise ValueError(f"{where}: unknown zenoh_priority {priority!r}")
    congestion = entry.get("congestion_control")
    if congestion is not None and congestion not in _CONGESTION_CONTROL:
        raise ValueError(f"{where}: unknown congestion_control {congestion!r}")


@cache
def _load_file(path_str: str) -> tuple[dict[str, dict], dict[str, dict]]:
    path = Path(path_str)
    if not path.is_file():
        raise ValueError(f"unknown profile: {path} is missing")
    with path.open(encoding="utf-8") as handle:
        data = yaml.safe_load(handle)
    if not isinstance(data, dict):
        raise ValueError(f"{path}: expected a mapping")

    classes = data.get("classes")
    if not isinstance(classes, dict) or not classes:
        raise ValueError(f"{path}: expected a non-empty 'classes' mapping")
    for name, entry in classes.items():
        try:
            TopicClass(str(name))
        except ValueError:
            raise ValueError(f"{path}: unknown class {name!r}") from None
        _validate_entry(entry, f"{path} class {name!r}")

    overrides = data.get("overrides") or {}
    if not isinstance(overrides, dict):
        raise ValueError(f"{path}: expected 'overrides' to be a mapping")
    for name, entry in overrides.items():
        _validate_entry(entry, f"{path} override {name!r}")

    return classes, overrides


def _profile_path(profile: str) -> Path:
    return config_dir() / "profiles" / profile / "qos_profiles.yaml"


def profile_for(
    cls: TopicClass,
    profile: str,
    topic: str | None = None,
) -> rclpy.qos.QoSProfile:
    """Build the QoS profile for a class (or a per-topic override).

    A per-topic override in the profile's ``overrides`` mapping wins field by
    field over the class entry. Raises ValueError for an unknown profile,
    class or field.
    """
    topic_cls = cls if isinstance(cls, TopicClass) else TopicClass(str(cls))
    classes, overrides = _load_file(str(_profile_path(profile)))

    if topic_cls.value not in classes:
        raise ValueError(f"profile {profile!r}: class {topic_cls.value!r} has no entry")

    entry = dict(classes[topic_cls.value])
    if topic is not None and topic in overrides:
        entry.update(overrides[topic])

    kwargs: dict[str, Any] = {
        "reliability": _RELIABILITY[entry["reliability"]],
        "history": _HISTORY[entry["history"]],
        "depth": int(entry["depth"]),
        "durability": _DURABILITY[entry["durability"]],
    }
    deadline_ms = entry.get("deadline_ms")
    if deadline_ms is not None:
        kwargs["deadline"] = rclpy.duration.Duration(
            nanoseconds=int(round(float(deadline_ms) * 1e6))
        )
    return rclpy.qos.QoSProfile(**kwargs)
