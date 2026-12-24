"""The governor learns about the link from its two topics and nothing else.

``test_governor_has_no_ground_truth`` in ``test_abr.py`` searches the modules
for the emulator's names. These tests make sure that search sees every module,
extend it to the shipped configuration, and check where the pure modules could
get information from at all.
"""

from __future__ import annotations

import ast
import re
from pathlib import Path

import pytest

PACKAGE = Path(__file__).resolve().parents[1]
MODULES = sorted((PACKAGE / "link_governor").rglob("*.py"))
# The node talks to ROS; every other module only computes.
DECISION_MODULES = [path for path in MODULES if path.name != "governor_node.py"]
CONFIGS = sorted((PACKAGE / "config").rglob("*"))
FORBIDDEN = ("RL_COND", "NETEM", "condition.json")

# What the decision modules may import: nothing that reads the environment,
# starts a process or opens a connection. ``rover_link_common.paths`` locates the
# profile's budget.yaml.
ALLOWED_IMPORTS = {
    "__future__",
    "collections",
    "collections.abc",
    "dataclasses",
    "math",
    "typing",
    "yaml",
    "rover_link_common.budget",
    "rover_link_common.classes",
    "rover_link_common.paths",
    "rover_link_msgs.msg",
}


def _imports(path: Path) -> set[str]:
    names: set[str] = set()
    for node in ast.walk(ast.parse(path.read_text(encoding="utf-8"))):
        if isinstance(node, ast.Import):
            names.update(alias.name for alias in node.names)
        elif isinstance(node, ast.ImportFrom):
            names.add(node.module or "")
    return names


def test_the_search_covers_every_module():
    names = {path.name for path in MODULES}
    assert {
        "abr.py",
        "capacity.py",
        "congestion.py",
        "failover.py",
        "governor.py",
        "governor_node.py",
        "settings.py",
    } <= names


@pytest.mark.parametrize("path", MODULES + CONFIGS, ids=lambda path: path.name)
def test_no_file_names_the_emulator(path):
    text = path.read_text(encoding="utf-8")
    for token in FORBIDDEN:
        assert token not in text, f"{path} mentions {token}"


@pytest.mark.parametrize("path", MODULES, ids=lambda path: path.name)
def test_the_profile_is_the_only_environment_variable(path):
    text = path.read_text(encoding="utf-8")
    assert set(re.findall(r"\bRL_\w+", text)) <= {"RL_PROFILE"}


@pytest.mark.parametrize("path", DECISION_MODULES, ids=lambda path: path.name)
def test_decision_modules_have_no_other_source(path):
    outside = {name for name in _imports(path) if not name.startswith("link_governor")}
    assert outside <= ALLOWED_IMPORTS
    # Only the capacity settings are read from a file, the profile's budget.yaml.
    if path.name != "capacity.py":
        assert not re.search(r"\bopen\(|\bread_text\(", path.read_text(encoding="utf-8"))
