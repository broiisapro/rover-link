"""Render the tuned QoS profile into the Zenoh session JSON5 (FR-1.3/FR-1.4).

``configs/profiles/tuned/qos_profiles.yaml`` is the single source of truth for
both the ROS QoS (read by ``rover_link_common.qos.profile_for``) and the Zenoh
per-publication overrides (this module). ``make configs`` replaces the block
between the generated markers in ``configs/profiles/tuned/zenoh_session.json5``
with ``qos.publication`` entries: one per traffic class (all its topics) and
one per per-topic override, keyed on the rmw_zenoh key expressions
``<domain>/<topic>/<type>/<hash>`` matched as ``*/rl/<topic>/**``.

The ``tuned-dual`` profile is ``tuned`` on two radios. Its router file differs
only in the TCP send buffer and its session file only in the rendered block, so
both are written from the tuned ones and cannot drift apart.

Everything outside the markers is left byte-identical, so the rest of the
session file stays reviewable against the stock rmw_zenoh 0.2.11 config and
later transport tuning survives a re-render. The baseline profile is never
touched. The block is valid JSON5 and is deterministic:
classes follow ``qos_profiles.yaml`` order, topics follow ``topics.yaml``
order, and a second render changes nothing.
"""

from __future__ import annotations

import json
import sys
from collections.abc import Iterable
from pathlib import Path

import yaml

REPO_ROOT = Path(__file__).resolve().parents[2]
TOPICS_PATH = REPO_ROOT / "configs" / "topics.yaml"
QOS_PATH = REPO_ROOT / "configs" / "profiles" / "tuned" / "qos_profiles.yaml"
TUNED_SESSION_PATH = REPO_ROOT / "configs" / "profiles" / "tuned" / "zenoh_session.json5"
BASELINE_SESSION_PATH = REPO_ROOT / "configs" / "profiles" / "baseline" / "zenoh_session.json5"

BEGIN_MARKER = "// BEGIN rendered by make configs"
END_MARKER = "// END rendered by make configs"
EXPRESS_CLASSES = frozenset({"estop", "teleop"})


def key_expression(topic: str) -> str:
    """Return the rmw_zenoh key-expression pattern for a ROS topic.

    rmw_zenoh keys are ``<domain_id>/<topic>/<type>/<hash>`` with the topic's
    leading slash stripped, so ``/rl/teleop/cmd`` becomes
    ``*/rl/teleop/cmd/**`` (the ``*`` matches any ROS domain id).
    """
    name = topic.lstrip("/")
    return f"*/{name}/**"


def _publication_config(fields: dict) -> dict:
    config: dict = {}
    if fields.get("congestion_control") is not None:
        config["congestion_control"] = str(fields["congestion_control"])
    if fields.get("zenoh_priority") is not None:
        config["priority"] = str(fields["zenoh_priority"])
    return config


def publication_entries(qos: dict, topics: Iterable[dict]) -> list[dict]:
    """Build the deterministic ``qos.publication`` entries.

    Class topics keep ``topics.yaml`` order; per-topic overrides replace the
    topic's class fields and produce their own entry, so a later override can
    never be shadowed by an earlier class entry.
    """
    by_class: dict[str, list[str]] = {}
    class_of: dict[str, str] = {}
    for topic in topics:
        by_class.setdefault(str(topic["class"]), []).append(str(topic["name"]))
        class_of[str(topic["name"])] = str(topic["class"])
    overrides: dict[str, dict] = dict(qos.get("overrides") or {})
    classes: dict[str, dict] = dict(qos.get("classes") or {})

    entries: list[dict] = []
    for class_name, fields in classes.items():
        names = [name for name in by_class.get(class_name, []) if name not in overrides]
        config = _publication_config(fields)
        if class_name in EXPRESS_CLASSES:
            config["express"] = True
        if names and config:
            entries.append(
                {
                    "key_exprs": [key_expression(name) for name in names],
                    "config": config,
                }
            )

    for topic_name, fields in overrides.items():
        config = _publication_config(fields)
        if class_of.get(topic_name) in EXPRESS_CLASSES:
            config["express"] = True
        if config:
            entries.append(
                {
                    "key_exprs": [key_expression(topic_name)],
                    "config": config,
                }
            )
    return entries


def render_block(entries: list[dict]) -> str:
    """Render the markers and the ``qos`` object as an indented text block."""
    lines = [
        f"  {BEGIN_MARKER}",
        "  // Generated from qos_profiles.yaml and topics.yaml by make configs.",
        "  // Edit those files, not this block.",
        "  qos: {",
        "    publication: [",
    ]
    for entry in entries:
        key_exprs = ", ".join(json.dumps(expr) for expr in entry["key_exprs"])
        config = ", ".join(
            f"{name}: {json.dumps(value)}" for name, value in entry["config"].items()
        )
        lines.extend(
            [
                "      {",
                f"        key_exprs: [{key_exprs}],",
                f"        config: {{ {config} }},",
                "      },",
            ]
        )
    lines.extend(["    ],", "  },", f"  {END_MARKER}"])
    return "\n".join(lines)


def _marker_block_bounds(lines: list[str]) -> tuple[int, int] | None:
    begin = end = None
    for index, line in enumerate(lines):
        if line.strip().startswith(BEGIN_MARKER):
            begin = index
        elif line.strip().startswith(END_MARKER):
            end = index
            if begin is not None:
                return begin, end
    return None


def replace_rendered_block(text: str, block: str) -> str:
    """Replace the marked block, or insert one before the final ``}``.

    Repeated renders are idempotent. When the file was still a stock copy,
    the block goes immediately before the closing brace of the top-level
    object so every stock byte keeps its position.
    """
    lines = text.splitlines()
    bounds = _marker_block_bounds(lines)
    if bounds is not None:
        begin, end = bounds
        return "\n".join([*lines[:begin], block, *lines[end + 1 :]]) + "\n"

    for index in range(len(lines) - 1, -1, -1):
        if lines[index].strip() == "}":
            return "\n".join([*lines[:index], block, *lines[index:]]) + "\n"
    raise ValueError("session file has no closing brace to insert the rendered block before")


def render_session_text(template: str, qos: dict, topics: Iterable[dict]) -> str:
    """Return ``template`` with its rendered block replaced by a fresh render."""
    return replace_rendered_block(template, render_block(publication_entries(qos, topics)))


def load_inputs(repo_root: Path = REPO_ROOT, profile: str = "tuned") -> tuple[dict, list[dict]]:
    qos_path = repo_root / "configs" / "profiles" / profile / "qos_profiles.yaml"
    qos = yaml.safe_load(qos_path.read_text(encoding="utf-8"))
    topics = yaml.safe_load((repo_root / "configs" / "topics.yaml").read_text(encoding="utf-8"))
    return qos, topics["topics"]


def render_files(repo_root: Path = REPO_ROOT) -> dict[Path, str]:
    """The text of every generated Zenoh file."""
    profiles = repo_root / "configs" / "profiles"
    template = (profiles / "tuned" / "zenoh_session.json5").read_text(encoding="utf-8")
    rendered = {
        profiles / profile / "zenoh_session.json5": render_session_text(
            template, *load_inputs(repo_root, profile)
        )
        for profile in ("tuned", "tuned-dual")
    }
    router = (profiles / "tuned" / "zenoh_router.json5").read_text(encoding="utf-8")
    rendered[profiles / "tuned-dual" / "zenoh_router.json5"] = dual_router_text(router)
    return rendered


def dual_router_text(tuned: str) -> str:
    """The tuned router file with the TCP send buffer set for every link.

    ``tuned`` sets it on the endpoint. Zenoh does not reopen a lost link whose
    endpoint has such a setting, see ``tuned-dual/endpoints.yaml``.
    """
    anchor = "      // // Configure optional TCP link specific parameters\n"
    if tuned.count(anchor) != 1:
        raise ValueError("the router file has no single place for the TCP settings")
    return tuned.replace(anchor, "      tcp: { so_sndbuf: 32768 },\n" + anchor)


def main(**options: object) -> int:
    repo_root = Path(str(options.get("repo_root", REPO_ROOT)))
    for path, text in render_files(repo_root).items():
        changed = not path.is_file() or path.read_text(encoding="utf-8") != text
        if changed:
            path.write_text(text, encoding="utf-8")
        print(f"{'RENDERED' if changed else 'UNCHANGED'}: {path.relative_to(repo_root)}")

    baseline_path = repo_root / "configs" / "profiles" / "baseline" / "zenoh_session.json5"
    if not baseline_path.is_file():
        raise FileNotFoundError(f"baseline session config not found: {baseline_path}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
