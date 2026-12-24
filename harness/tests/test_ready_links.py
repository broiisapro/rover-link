"""What the readiness check waits for: messages, and UDP links in a router's log."""

from __future__ import annotations

import importlib.util
import sys
from pathlib import Path
from types import ModuleType

import pytest
import yaml

READY = Path(__file__).resolve().parents[2] / "docker" / "ready.py"
OLD, NEW, PEER = "b65d8f58", "77aa01cc", "31431f4e"


@pytest.fixture
def ready(monkeypatch) -> ModuleType:
    """The script itself, without the ROS packages this machine does not have."""
    names = ["rclpy", "rover_link_common", "rover_link_common.paths", "rover_link_common.qos"]
    for name in names:
        monkeypatch.setitem(sys.modules, name, ModuleType(name))
    sys.modules["rover_link_common"].topics = None
    sys.modules["rover_link_common.paths"].config_dir = None
    sys.modules["rover_link_common.qos"].profile_for = None
    spec = importlib.util.spec_from_file_location("ready", READY)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


# Wording and colours as in a log of Zenoh 1.10.1.
def _up(host: str, port: int = 40000, own: str = OLD, accepted: bool = False) -> str:
    ends = f"accepted from {PEER} to {own}" if accepted else f"opened from {own} to {PEER}"
    return (
        f"\x1b[2m2026-12-24T11:02:29.94Z\x1b[0m \x1b[34mDEBUG\x1b[0m New transport link {ends}: "
        f"TransportLinkUnicast {{ link: Link {{ src: udp/10.0.0.9:{port}, dst: udp/{host}:7447, "
        "mtu: 9216, is_reliable: false }"
    )


def _lost(host: str, port: int = 40000) -> str:
    return (
        f"DEBUG rx-1 zenoh_transport::unicast::universal::link: RX task failed: "
        f"udp/10.0.0.9:{port} => udp/{host}:7447:TransportLinkUnicastConfig {{ direction: Outbound"
    )


CLOSED = f"DEBUG zenoh_transport: [{OLD}] Closing transport with peer: {PEER}"
TCP = _up("10.0.1.2").replace("udp/", "tcp/")


@pytest.mark.parametrize(
    ("lines", "expected"),
    [
        ([], 0),
        ([TCP], 0),
        ([_up("10.0.1.2")], 1),
        ([_up("10.0.1.2", accepted=True)], 1),
        ([_up("10.0.1.2"), _up("10.0.2.2", 40001)], 2),
        # One radio twice is one radio.
        ([_up("10.0.1.2"), _up("10.0.1.2", 40001)], 1),
        ([_up("10.0.1.2"), _up("10.0.2.2", 40001), _lost("10.0.2.2", 40001)], 1),
        ([_up("10.0.1.2"), _lost("10.0.1.2"), _up("10.0.1.2", 40001)], 1),
        ([_up("10.0.1.2"), CLOSED], 0),
        ([_up("10.0.1.2"), CLOSED, _up("10.0.1.2", 40001)], 1),
        # The router was started again: first only a local node, then one link.
        ([_up("10.0.1.2"), _up("10.0.2.2", 40001), TCP.replace(OLD, NEW)], 0),
        ([_up("10.0.1.2"), _up("10.0.2.2", 40001), _up("10.0.1.2", 40002, own=NEW)], 1),
    ],
)
def test_only_links_that_are_up_now_count(ready, tmp_path, lines, expected) -> None:
    log = tmp_path / "zenohd.log"
    log.write_text("\n".join(lines) + "\n", encoding="utf-8")
    assert ready.udp_links_up(log) == expected


def test_no_log_yet_means_no_links(ready, tmp_path) -> None:
    assert ready.udp_links_up(tmp_path / "zenohd.log") == 0


FRAMES, SHARDS, STATE = "/rl/video/frames", "/rl/video/shard", "/rl/rover/state"


@pytest.mark.parametrize(
    ("seen", "missing"),
    [
        ({FRAMES, STATE}, set()),
        ({SHARDS, STATE}, set()),  # error correction is on
        ({STATE}, {FRAMES}),  # no video at all
        ({SHARDS}, {STATE}),
        (set(), {FRAMES, STATE}),
    ],
)
def test_video_may_arrive_as_frames_or_as_shards(ready, seen, missing) -> None:
    assert ready.still_missing({FRAMES, STATE}, seen) == missing


def test_the_stand_ins_are_in_the_topic_table(ready) -> None:
    table = yaml.safe_load((READY.parents[1] / "configs/topics.yaml").read_text(encoding="utf-8"))
    topics = {topic["name"]: topic for topic in table["topics"]}
    for name, instead in ready.INSTEAD.items():
        assert topics[name]["sub"] == topics[instead]["sub"]
        # Otherwise the check would wait for both, and only one is ever sent.
        assert topics[instead]["wait_ready"] is False
