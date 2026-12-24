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
    # The resume order keeps the priority of its class.
    assert entries["*/rl/autonomy/resume/**"] == {
        "congestion_control": "block",
        "priority": "real_time",
        "express": True,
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


def test_main_renders_the_tuned_profiles_only(tmp_path):
    root = tmp_path / "repo"
    for profile in ("baseline", "tuned"):
        target = root / "configs" / "profiles" / profile
        target.mkdir(parents=True)
        shutil.copy2(
            REPO_ROOT / "configs" / "profiles" / profile / "zenoh_session.json5",
            target / "zenoh_session.json5",
        )
    dual = root / "configs/profiles/tuned-dual"
    dual.mkdir()
    for file in ("tuned/qos_profiles.yaml", "tuned-dual/qos_profiles.yaml"):
        shutil.copy2(REPO_ROOT / "configs/profiles" / file, root / "configs/profiles" / file)
    router = root / "configs/profiles/tuned/zenoh_router.json5"
    shutil.copy2(REPO_ROOT / "configs/profiles/tuned/zenoh_router.json5", router)
    shutil.copy2(render_zenoh.TOPICS_PATH, root / "configs/topics.yaml")

    baseline_before = (root / "configs/profiles/baseline/zenoh_session.json5").read_bytes()
    tuned_path = root / "configs/profiles/tuned/zenoh_session.json5"
    tuned_path.write_bytes(baseline_before)
    tuned_before = tuned_path.read_text()
    assert render_zenoh.main(repo_root=root) == 0
    assert (root / "configs/profiles/baseline/zenoh_session.json5").read_bytes() == baseline_before
    tuned_after = tuned_path.read_text()
    assert tuned_after != tuned_before
    dual_after = (dual / "zenoh_session.json5").read_text()
    assert dual_after != tuned_after
    changed = set((dual / "zenoh_router.json5").read_text().splitlines()) - set(
        router.read_text().splitlines()
    )
    assert changed == {"      tcp: { so_sndbuf: 32768 },"}
    assert render_zenoh.main(repo_root=root) == 0
    assert tuned_path.read_text() == tuned_after
    assert (dual / "zenoh_session.json5").read_text() == dual_after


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


def test_committed_files_match_the_render():
    for path, text in render_zenoh.render_files(REPO_ROOT).items():
        assert path.read_text(encoding="utf-8") == text, f"run make configs: {path}"


PRIORITIES = {
    "real_time": 1,
    "interactive_high": 2,
    "interactive_low": 3,
    "data_high": 4,
    "data": 5,
    "data_low": 6,
    "background": 7,
}
CLASS_RADIO = {
    "estop": "radio900",
    "teleop": "radio900",
    "telemetry": "radio900",
    "link": "radio900",
    "video_thumb": "radio900",
    "science": "radio24",
    "video": "radio24",
}


def _dual_links() -> list[tuple[bool, range, str]]:
    """Reliable or not, priorities and radio of every link of the base router."""
    text = (REPO_ROOT / "configs/profiles/tuned-dual/endpoints.yaml").read_text(encoding="utf-8")
    links = []
    for endpoint in yaml.safe_load(text)["base_router_connect"]:
        match = re.fullmatch(
            r"(tcp|udp)/rover-(radio\d+):7447\?prio=(\d)-(\d);rel=([01])", endpoint
        )
        assert match, endpoint
        protocol, radio, first, last, reliable = match.groups()
        assert (protocol == "tcp") == (reliable == "1"), endpoint
        links.append((protocol == "tcp", range(int(first), int(last) + 1), radio))
    return links


def test_every_topic_has_exactly_one_radio_and_it_is_the_right_one():
    """Zenoh sends a message over the link with its reliability and priority."""
    qos, topics = render_zenoh.load_inputs(REPO_ROOT, "tuned-dual")
    links = _dual_links()
    for topic in topics:
        fields = {**qos["classes"][topic["class"]], **qos["overrides"].get(topic["name"], {})}
        reliable = fields["reliability"] == "reliable"
        priority = PRIORITIES[fields["zenoh_priority"]]
        used = [radio for r, prios, radio in links if r == reliable and priority in prios]
        assert used == [topic.get("radio") or CLASS_RADIO[topic["class"]]], topic["name"]


def test_radio900_over_tcp_connects_first():
    assert _dual_links()[0] == (True, range(1, 6), "radio900")


def test_only_the_estop_side_may_block():
    """A blocked message on one radio stops the traffic on the other one too."""
    qos, topics = render_zenoh.load_inputs(REPO_ROOT, "tuned-dual")
    for topic in topics:
        fields = {**qos["classes"][topic["class"]], **qos["overrides"].get(topic["name"], {})}
        radio = topic.get("radio") or CLASS_RADIO[topic["class"]]
        if radio == "radio24":
            assert fields["congestion_control"] == "drop", topic["name"]


def test_queries_travel_over_radio900():
    """They have the default priority. A late node asks for a pressed e-stop with one."""
    default = PRIORITIES["data"]
    assert {radio for _, prios, radio in _dual_links() if default in prios} == {"radio900"}


def test_two_radios_change_only_science_video_and_a_probe():
    tuned, _ = render_zenoh.load_inputs(REPO_ROOT, "tuned")
    dual, _ = render_zenoh.load_inputs(REPO_ROOT, "tuned-dual")
    assert dual["classes"].pop("video") == {
        **tuned["classes"].pop("video"),
        "zenoh_priority": "background",
    }
    assert dual["classes"].pop("science") == {
        **tuned["classes"].pop("science"),
        "zenoh_priority": "data_low",
        "congestion_control": "drop",
    }
    assert dual["overrides"].pop("/rl/link/probe_radio24") == {
        **tuned["classes"]["link"],
        "zenoh_priority": "data_low",
    }
    assert dual == tuned
