"""`docs/architecture.md` agrees with the files it describes."""

from __future__ import annotations

import re
from pathlib import Path

import pytest
import yaml

ROOT = Path(__file__).resolve().parents[2]
DOC = ROOT / "docs" / "architecture.md"
SLOW_RADIO = {"real_time", "interactive_high", "interactive_low", "data_high", "data"}


def _rows(text: str, heading: str) -> list[list[str]]:
    """The cells of the first table under a heading, without its two head lines."""
    section = re.split(r"^#{2,3} ", text.split(f"### {heading}\n", 1)[1], flags=re.MULTILINE)[0]
    lines = [line for line in section.splitlines() if line.startswith("|")][2:]
    return [[cell.strip() for cell in line.strip("|").split("|")] for line in lines]


def _topics() -> list[dict]:
    return yaml.safe_load((ROOT / "configs/topics.yaml").read_text(encoding="utf-8"))["topics"]


def _radio(topic: dict, qos: dict) -> str:
    if set(topic["sub"]) == {topic["pub"]}:
        return "–"
    settings = qos["overrides"].get(topic["name"]) or qos["classes"][topic["class"]]
    return "radio900" if settings["zenoh_priority"] in SLOW_RADIO else "radio24"


def wrong_topics(text: str) -> list[str]:
    """Topics whose row is missing or wrong, and rows for topics that do not exist."""
    qos = yaml.safe_load(
        (ROOT / "configs/profiles/tuned-dual/qos_profiles.yaml").read_text(encoding="utf-8")
    )
    wanted = {
        f"`{topic['name']}`": [
            f"`{topic['type'].split('/')[-1]}`",
            topic["class"],
            f"{topic['pub']} → {', '.join(topic['sub'])}",
            _radio(topic, qos),
        ]
        for topic in _topics()
    }
    found = {row[0]: row[1:5] for row in _rows(text, "All topics")}
    return sorted(name for name in wanted | found if wanted.get(name) != found.get(name))


def test_every_topic_is_described_as_it_is() -> None:
    assert wrong_topics(DOC.read_text(encoding="utf-8")) == []


@pytest.mark.parametrize("topic", [topic["name"] for topic in _topics()])
def test_a_missing_topic_is_noticed(topic: str) -> None:
    lines = DOC.read_text(encoding="utf-8").splitlines(keepends=True)
    without = "".join(line for line in lines if not line.startswith(f"| `{topic}` |"))
    assert wrong_topics(without) == [f"`{topic}`"]


def test_every_message_is_described() -> None:
    messages = {
        f"`{path.stem}`" for path in (ROOT / "ros_ws/src/rover_link_msgs/msg").glob("*.msg")
    }
    assert {row[0] for row in _rows(DOC.read_text(encoding="utf-8"), "All messages")} == messages


def test_every_overlay_is_described() -> None:
    text = DOC.read_text(encoding="utf-8")
    overlays = {f"docker/{path.name}" for path in (ROOT / "docker").glob("compose*.yaml")}
    assert {name for name in overlays if name not in text} == set()
