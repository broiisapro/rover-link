"""Tests for the tuned Zenoh session renderer (FR-1.3/FR-1.4)."""

from __future__ import annotations

import hashlib
import json
import re
import shutil
from pathlib import Path

import pytest
import yaml
from rover_link_harness import render_zenoh

REPO_ROOT = Path(__file__).resolve().parents[2]
STOCK_VERSION = "0.2.13"
STOCK_SHA256 = {
    "zenoh_router.json5": "90bbf30c39f71dea03edced999ebe990dde4f182c08f1cbf4aca085c3f04d62e",
    "zenoh_session.json5": "23a4e30012675a42a0fcceb7bafb906328f162565d731dcae85e0202c5b1f48b",
}


def _inputs() -> tuple[dict, list[dict]]:
    return render_zenoh.load_inputs(REPO_ROOT)


def _entries_by_expression() -> dict[str, dict]:
    qos, topics = _inputs()
    return {
        expression: entry["config"]
        for entry in render_zenoh.publication_entries(qos, topics)
        for expression in entry["key_exprs"]
    }


def _block_bounds(text: str) -> tuple[int, int]:
    lines = text.splitlines()
    bounds = render_zenoh._marker_block_bounds(lines)
    assert bounds is not None, "rendered block markers are missing"
    return bounds


def test_publication_entries_cover_classes_and_overrides():
    entries = _entries_by_expression()

    assert entries["*/rl/estop/cmd/**"] == {
        "congestion_control": "block",
        "priority": "real_time",
        "express": True,
    }
    assert entries["*/rl/teleop/cmd/**"] == {
        "congestion_control": "drop",
        "priority": "interactive_high",
        "express": True,
    }
    assert entries["*/rl/rover/state/**"] == {
        "congestion_control": "drop",
        "priority": "data_high",
    }
    assert entries["*/rl/science/sample/**"] == {
        "congestion_control": "block",
        "priority": "data",
    }
    assert entries["*/rl/video/frames/**"] == {
        "congestion_control": "drop",
        "priority": "data_low",
    }
    # Thumbnails go ahead of full video and behind telemetry.
    assert entries["*/rl/video/thumb_stream/**"] == {
        "congestion_control": "drop",
        "priority": "data",
    }
    assert entries["*/rl/link/quality/rover/**"] == {
        "congestion_control": "drop",
        "priority": "interactive_low",
    }

    # The heartbeat override gets its own entry and never inherits from the
    # e-stop class entry: both are real_time/block/express, but the override
    # entry proves the override was not shadowed by the class entry.
    assert entries["*/rl/estop/heartbeat/**"] == {
        "congestion_control": "block",
        "priority": "real_time",
        "express": True,
    }
    qos, topics = _inputs()
    keys = [
        expression
        for entry in render_zenoh.publication_entries(qos, topics)
        for expression in entry["key_exprs"]
    ]
    assert len(keys) == len(set(keys)), "a topic key expression appears in two entries"


def test_override_changes_the_rendered_entry():
    qos, topics = _inputs()
    tuned = dict(qos)
    tuned["overrides"] = {
        "/rl/estop/heartbeat": {
            **qos["overrides"]["/rl/estop/heartbeat"],
            "zenoh_priority": "interactive_low",
            "congestion_control": "drop",
        }
    }
    entries = {
        expression: entry["config"]
        for entry in render_zenoh.publication_entries(tuned, topics)
        for expression in entry["key_exprs"]
    }
    assert entries["*/rl/estop/heartbeat/**"] == {
        "congestion_control": "drop",
        "priority": "interactive_low",
        "express": True,
    }


def test_render_is_deterministic_and_idempotent():
    qos, topics = _inputs()
    template = render_zenoh.TUNED_SESSION_PATH.read_text(encoding="utf-8")
    first = render_zenoh.render_session_text(template, qos, topics)
    second = render_zenoh.render_session_text(first, qos, topics)
    assert first == second
    assert first == render_zenoh.render_session_text(template, qos, topics)


def test_committed_tuned_session_matches_the_render():
    qos, topics = _inputs()
    committed = render_zenoh.TUNED_SESSION_PATH.read_text(encoding="utf-8")
    assert committed == render_zenoh.render_session_text(committed, qos, topics)


def test_rendered_block_is_the_only_qos_override():
    qos, topics = _inputs()
    committed = render_zenoh.TUNED_SESSION_PATH.read_text(encoding="utf-8")
    begin, end = _block_bounds(committed)
    block = "\n".join(committed.splitlines()[begin : end + 1])
    assert block.count("qos: {") == 1
    assert block.count("publication: [") == 1
    assert "real_time" in block and "data_low" in block

    generated = render_zenoh.render_block(render_zenoh.publication_entries(qos, topics))
    assert generated == block


@pytest.mark.parametrize("name", sorted(STOCK_SHA256))
def test_baseline_is_the_untouched_stock_copy(name):
    baseline = render_zenoh.BASELINE_SESSION_PATH.with_name(name).read_bytes()
    assert hashlib.sha256(baseline).hexdigest() == STOCK_SHA256[name]
    text = baseline.decode("utf-8")
    assert render_zenoh.BEGIN_MARKER not in text
    assert render_zenoh.END_MARKER not in text


def test_image_pins_the_zenoh_version_of_the_stock_copy():
    packages = (REPO_ROOT / "docker" / "apt-packages.txt").read_text(encoding="utf-8").split()
    zenoh = {name for name in packages if "zenoh" in name}
    assert zenoh == {
        f"ros-jazzy-rmw-zenoh-cpp={STOCK_VERSION}-*",
        f"ros-jazzy-zenoh-cpp-vendor={STOCK_VERSION}-*",
    }


def test_main_renders_tuned_only(tmp_path):
    root = tmp_path / "repo"
    for profile in ("baseline", "tuned"):
        target = root / "configs" / "profiles" / profile
        target.mkdir(parents=True)
        shutil.copy2(
            REPO_ROOT / "configs" / "profiles" / profile / "zenoh_session.json5",
            target / "zenoh_session.json5",
        )
    shutil.copy2(render_zenoh.QOS_PATH, root / "configs/profiles/tuned/qos_profiles.yaml")
    shutil.copy2(render_zenoh.TOPICS_PATH, root / "configs/topics.yaml")

    baseline_before = (root / "configs/profiles/baseline/zenoh_session.json5").read_bytes()
    tuned_path = root / "configs/profiles/tuned/zenoh_session.json5"
    tuned_path.write_bytes(baseline_before)
    tuned_before = tuned_path.read_text()
    assert render_zenoh.main(repo_root=root) == 0
    assert (root / "configs/profiles/baseline/zenoh_session.json5").read_bytes() == baseline_before
    tuned_after = tuned_path.read_text()
    assert tuned_after != tuned_before
    assert render_zenoh.main(repo_root=root) == 0
    assert tuned_path.read_text() == tuned_after


def test_rendered_block_is_valid_json():
    qos, topics = _inputs()
    block = render_zenoh.render_block(render_zenoh.publication_entries(qos, topics))
    start = block.index("qos: {") + len("qos: ")
    end = block.rindex("},") + 1
    payload = block[start:end]
    quoted = re.sub(r"(?m)^(\s*)([A-Za-z_][A-Za-z0-9_]*):", r'\1"\2":', payload)
    quoted = re.sub(r"([{,]\s*)([A-Za-z_][A-Za-z0-9_]*):", r'\1"\2":', quoted)
    quoted = re.sub(r",(\s*[}\]])", r"\1", quoted)
    parsed = json.loads(quoted)
    # One entry per class and one per overridden topic.
    assert len(parsed["publication"]) == len(qos["classes"]) + len(qos["overrides"])


def test_tuned_base_router_connects_tcp_before_udp():
    """Only a router with exit_on_failure waits for one link before the next."""
    router = (REPO_ROOT / "configs/profiles/tuned/zenoh_router.json5").read_text(encoding="utf-8")
    connect = router[router.index("\n  connect: {") : router.index("\n  listen: {")]
    assert re.search(r"^\s+exit_on_failure: \{ router: true,", connect, re.MULTILINE)
    assert re.search(r"^\s+timeout_ms: \{ router: -1,", connect, re.MULTILINE)

    endpoints = (REPO_ROOT / "configs/profiles/tuned/endpoints.yaml").read_text(encoding="utf-8")
    links = yaml.safe_load(endpoints)["base_router_connect"]
    assert [link.split("/")[0] for link in links] == ["tcp", "udp"]
