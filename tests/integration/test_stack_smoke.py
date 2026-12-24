"""Stack smoke tests: topology, readiness and the radio-only path."""

from __future__ import annotations

import re
import time

import pytest

REQUIRED_TOPICS = {"/rl/rover/state", "/rl/video/frames", "/rl/link/quality/rover"}


def _is_loopback(peer: str) -> bool:
    host = peer.rsplit(":", 1)[0].strip("[]")
    return host.startswith("127.") or host in ("::1", "::ffff:127.0.0.1")


@pytest.mark.docker
def test_rover_topics_visible_from_base(stack):
    deadline = time.monotonic() + 15.0
    listed: set[str] = set()
    while time.monotonic() < deadline:
        result = stack.exec("base", "ros2", "topic", "list", "--no-daemon", timeout=30.0)
        if result.returncode == 0:
            listed = set(result.stdout.split())
            if REQUIRED_TOPICS <= listed:
                return
        time.sleep(1.0)
    pytest.fail(
        f"missing topics after 15 s: {sorted(REQUIRED_TOPICS - listed)}; got: {sorted(listed)}"
    )


@pytest.mark.docker
def test_ready_both_sides(stack):
    for side in ("rover", "base"):
        result = stack.exec(side, "/opt/rl/ready.sh", timeout=90.0)
        assert result.returncode == 0, f"{side} is not ready:\n{result.stdout}\n{result.stderr}"
        assert re.search(r"^READY:", result.stdout, re.MULTILINE), result.stdout


@pytest.mark.docker
def test_only_router_link_crosses_radio(stack):
    result = stack.exec("rover", "ss", "-tunpH", timeout=30.0)
    assert result.returncode == 0, result.stderr

    offenders = []
    router_links = 0
    for line in result.stdout.splitlines():
        fields = line.split()
        if len(fields) < 6 or fields[1] not in ("ESTAB", "UNCONN"):
            continue
        peer = fields[5]
        if _is_loopback(peer) or peer.endswith(":*") or peer == "*:*":
            continue
        if "rmw_zenohd" not in line:
            offenders.append(line)
        else:
            router_links += 1
    assert not offenders, f"sockets other than the router cross the radio: {offenders}"
    assert router_links >= 1, "no router socket crosses the radio; check the ss parsing"


@pytest.mark.docker
def test_rover_only_on_radio(stack):
    networks = stack.inspect("rover")["NetworkSettings"]["Networks"]
    assert len(networks) == 1, f"rover must join exactly one network, got {sorted(networks)}"
    name = next(iter(networks))
    assert name == f"{stack.env['COMPOSE_PROJECT_NAME']}_radio", name
    network = stack.network_inspect(name)
    assert network["Internal"] is True, f"radio network is not internal: {network['Name']}"


@pytest.mark.docker
def test_no_ground_truth_env(stack):
    for service in ("rover", "base"):
        for entry in stack.inspect(service)["Config"]["Env"]:
            key = entry.split("=", 1)[0]
            assert not key.startswith("RL_COND_"), f"{service} has ground truth env {key}"
            assert "NETEM" not in key, f"{service} has ground truth env {key}"
