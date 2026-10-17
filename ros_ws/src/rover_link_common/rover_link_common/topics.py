"""The frozen topic table (configs/topics.yaml)."""

from __future__ import annotations

from dataclasses import dataclass
from importlib import import_module
from pathlib import Path
from typing import Any

import yaml

from rover_link_common.classes import TopicClass
from rover_link_common.paths import config_dir

SIDES = ("rover", "base")

_FIELDS = ("name", "type", "class", "pub", "pub_node", "sub")


@dataclass(frozen=True)
class TopicSpec:
    """One row of the topic table."""

    name: str
    type: str
    cls: TopicClass
    pub: str
    pub_node: str
    sub: tuple[str, ...]


def load(path: str | None = None) -> list[TopicSpec]:
    """Read and validate the topic table.

    Raises ValueError on an unknown class, an unknown side, a duplicate topic
    name, a malformed message type or a missing/extra field.
    """
    table_path = Path(path) if path is not None else config_dir() / "topics.yaml"
    if not table_path.is_file():
        raise FileNotFoundError(f"topic table not found: {table_path}")

    with table_path.open(encoding="utf-8") as handle:
        data = yaml.safe_load(handle)
    if not isinstance(data, dict) or not isinstance(data.get("topics"), list):
        raise ValueError(f"{table_path}: expected a top-level 'topics' list")

    specs: list[TopicSpec] = []
    seen: set[str] = set()
    for index, entry in enumerate(data["topics"]):
        where = f"{table_path} topic #{index}"
        if not isinstance(entry, dict):
            raise ValueError(f"{where}: expected a mapping")
        missing = [field for field in _FIELDS if field not in entry]
        if missing:
            raise ValueError(f"{where}: missing field(s): {', '.join(missing)}")
        extra = [field for field in entry if field not in _FIELDS]
        if extra:
            raise ValueError(f"{where}: unknown field(s): {', '.join(extra)}")

        name = entry["name"]
        if not isinstance(name, str) or not name.startswith("/"):
            raise ValueError(f"{where}: topic name must be an absolute ROS name")
        if name in seen:
            raise ValueError(f"{where}: duplicate topic name {name}")
        seen.add(name)

        msg_type = entry["type"]
        if not isinstance(msg_type, str) or msg_type.count("/") != 2:
            raise ValueError(f"{where}: type must look like pkg/msg/Type")
        pkg, kind, _ = msg_type.split("/")
        if kind != "msg" or not pkg:
            raise ValueError(f"{where}: type must look like pkg/msg/Type")

        try:
            cls = TopicClass(str(entry["class"]))
        except ValueError:
            raise ValueError(f"{where}: unknown class {entry['class']!r}") from None

        pub = entry["pub"]
        if pub not in SIDES:
            raise ValueError(f"{where}: unknown publisher side {pub!r}")

        pub_node = entry["pub_node"]
        if not isinstance(pub_node, str) or pub_node.count("/") != 1:
            raise ValueError(f"{where}: pub_node must look like package/executable")

        sub = entry["sub"]
        if not isinstance(sub, list) or not sub:
            raise ValueError(f"{where}: sub must be a non-empty list of sides")
        if len(set(sub)) != len(sub):
            raise ValueError(f"{where}: sub has duplicate sides")
        for side in sub:
            if side not in SIDES:
                raise ValueError(f"{where}: unknown subscriber side {side!r}")

        specs.append(
            TopicSpec(
                name=name,
                type=msg_type,
                cls=cls,
                pub=pub,
                pub_node=pub_node,
                sub=tuple(sub),
            )
        )
    return specs


def by_name() -> dict[str, TopicSpec]:
    """The default topic table keyed by topic name."""
    return {spec.name: spec for spec in load()}


def msg_class(spec: TopicSpec) -> type[Any]:
    """Import and return the message class named by spec.type."""
    pkg, kind, name = spec.type.split("/")
    module = import_module(f"{pkg}.{kind}")
    try:
        return getattr(module, name)
    except AttributeError:
        raise ValueError(
            f"topic {spec.name}: message class {name!r} not found in {spec.type}"
        ) from None
