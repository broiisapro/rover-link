"""Tuned transport topology and no-bypass checks.

The tuned profile opens a reliable TCP link and a best-effort UDP link between
the two routers; the baseline profile keeps the stock single TCP link. Every
test runs the real two-container stack and always tears it down.
"""

from __future__ import annotations

import ipaddress
import json
import os
import random
import re
import subprocess
import time
import uuid
from dataclasses import dataclass
from pathlib import Path

import pytest
from rover_link_harness.compose import Compose

REPO_ROOT = Path(__file__).resolve().parents[2]
COMPOSE_BASE = [
    "docker",
    "compose",
    "--project-directory",
    str(REPO_ROOT),
    "-f",
    str(REPO_ROOT / "docker" / "compose.yaml"),
]
ANSI = re.compile(r"\x1b\[[0-9;]*m")
ROUTER_LOG = "zenohd.log"
VIDEO_RX = "video_rx.jsonl"
REQUIRED_TOPICS = {"/rl/rover/state", "/rl/video/frames", "/rl/link/quality/rover"}


def _is_loopback(peer: str) -> bool:
    host = peer.rsplit(":", 1)[0].strip("[]")
    return host.startswith("127.") or host in ("::1", "::ffff:127.0.0.1")


def _records(path: Path) -> list[dict]:
    if not path.is_file():
        return []
    lines = [line for line in path.read_text().splitlines() if line.strip()]
    records = []
    for index, line in enumerate(lines):
        try:
            records.append(json.loads(line))
        except json.JSONDecodeError:
            # Reading a live stream can catch the producer's write in progress.
            if index == len(lines) - 1:
                break
            raise
    return records


def _router_log(stack, side: str) -> str:
    path = stack.run_dir / side / ROUTER_LOG
    if not path.is_file():
        return ""
    return ANSI.sub("", path.read_text(encoding="utf-8", errors="replace"))


def _udp_datagrams(stack, side: str) -> int:
    result = stack.exec(side, "nstat", "-az", "UdpOutDatagrams", timeout=30.0)
    assert result.returncode == 0, result.stderr
    for line in result.stdout.splitlines():
        fields = line.split()
        if len(fields) >= 2 and fields[0] == "UdpOutDatagrams":
            return int(fields[1])
    raise AssertionError(f"no UdpOutDatagrams counter in:\n{result.stdout}")


def _udp_router_sockets(stack, side: str = "rover") -> tuple[list[str], str]:
    result = stack.exec(side, "ss", "-uanp", timeout=30.0)
    assert result.returncode == 0, result.stderr
    lines = [
        line
        for line in result.stdout.splitlines()
        if ":7447" in line and "rmw_zenohd" in line and line.startswith("UNCONN")
    ]
    return lines, result.stdout


def _wait_for_udp_router_socket(stack, side: str = "rover", timeout_s: float = 30.0) -> list[str]:
    """Wait until the router's best-effort UDP socket exists.

    The router binds it during startup; ``ss`` can be sampled before it
    appears even though the TCP listener is already up.
    """
    deadline = time.monotonic() + timeout_s
    output = ""
    while True:
        lines, output = _udp_router_sockets(stack, side)
        if lines:
            return lines
        if time.monotonic() >= deadline:
            raise AssertionError(f"no UDP socket owned by rmw_zenohd on :7447:\n{output}")
        time.sleep(0.5)


def _radio_tcp_links(stack, side: str = "rover") -> tuple[list[str], str]:
    result = stack.exec(side, "ss", "-tanp", timeout=30.0)
    assert result.returncode == 0, result.stderr
    lines = [
        line
        for line in result.stdout.splitlines()
        if ":7447" in line and "rmw_zenohd" in line and "172." in line
    ]
    return lines, result.stdout


def _wait_for_radio_tcp_link(stack, side: str = "rover", timeout_s: float = 30.0) -> list[str]:
    deadline = time.monotonic() + timeout_s
    output = ""
    while True:
        lines, output = _radio_tcp_links(stack, side)
        if lines:
            return lines
        if time.monotonic() >= deadline:
            raise AssertionError(f"no radio TCP link owned by rmw_zenohd:\n{output}")
        time.sleep(0.5)


def _router_log_has_links(stack, side: str) -> tuple[bool, str]:
    log = _router_log(stack, side)
    accepted = [line for line in log.splitlines() if "link accepted" in line]
    udp = [line for line in accepted if "src: udp/" in line and "is_reliable: false" in line]
    tcp = [line for line in accepted if "src: tcp/" in line and "is_reliable: true" in line]
    return bool(udp and tcp), log


def _wait_for_router_links(stack, side: str = "rover", timeout_s: float = 30.0) -> str:
    """Wait until the router log records one accepted UDP and one TCP link."""
    deadline = time.monotonic() + timeout_s
    log = ""
    while True:
        ok, log = _router_log_has_links(stack, side)
        if ok:
            return log
        if time.monotonic() >= deadline:
            raise AssertionError(f"router log has no accepted UDP+TCP link pair:\n{log}")
        time.sleep(0.5)


@dataclass
class ProfileStack:
    profile: str
    env: dict[str, str]
    run_dir: Path

    def compose(self, *args: str, timeout: float = 120.0) -> subprocess.CompletedProcess:
        return subprocess.run(
            COMPOSE_BASE + list(args),
            env=self.env,
            capture_output=True,
            text=True,
            timeout=timeout,
        )

    def exec(self, service: str, *cmd: str, timeout: float = 120.0) -> subprocess.CompletedProcess:
        return self.compose("exec", "-T", service, *cmd, timeout=timeout)

    def container_id(self, service: str) -> str:
        result = self.compose("ps", "-q", service, timeout=30.0)
        assert result.returncode == 0, result.stderr
        ids = result.stdout.strip().splitlines()
        assert ids, f"no container for service {service!r}"
        return ids[0]

    def inspect(self, service: str) -> dict:
        result = subprocess.run(
            ["docker", "inspect", self.container_id(service)],
            capture_output=True,
            text=True,
            timeout=60.0,
        )
        assert result.returncode == 0, result.stderr
        return json.loads(result.stdout)[0]

    def network_inspect(self, name: str) -> dict:
        result = subprocess.run(
            ["docker", "network", "inspect", name],
            capture_output=True,
            text=True,
            timeout=60.0,
        )
        assert result.returncode == 0, result.stderr
        return json.loads(result.stdout)[0]

    def wait_for_router(self, side: str, timeout_s: float = 40.0) -> None:
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline:
            result = self.exec(side, "ss", "-tln", timeout=30.0)
            if result.returncode == 0 and ":7447" in result.stdout:
                return
            time.sleep(0.2)
        raise AssertionError(f"router did not listen on {side} within {timeout_s:.0f} s")

    def wait_for_ready(self) -> None:
        for side in ("rover", "base"):
            self.wait_for_router(side)
            for _attempt in range(3):
                result = self.exec(side, "/opt/rl/ready.sh", timeout=120.0)
                # Zenoh 1.8 sometimes raises while closing the probe session
                # after printing READY; the topics are ready, so accept that.
                if result.returncode == 0 or re.search(r"^READY:", result.stdout, re.MULTILINE):
                    break
                time.sleep(1.0)
            else:
                raise AssertionError(f"{side} is not ready:\n{result.stdout}\n{result.stderr}")


@pytest.fixture(scope="module", params=["baseline", "tuned"])
def profile_stack(request) -> ProfileStack:
    profile = request.param
    image = os.environ.get("RL_IMAGE", "rover-link:dev")
    present = subprocess.run(["docker", "image", "inspect", image], capture_output=True, text=True)
    if present.returncode != 0:
        pytest.fail(f"image {image!r} not found; build it first (make image) or set RL_IMAGE")

    project = f"rl-it-top-{random.randrange(0, 1 << 32):08x}"
    run_name = f"it-top-{uuid.uuid4().hex[:8]}"
    run_dir = REPO_ROOT / "runs" / run_name
    run_dir.mkdir(parents=True, exist_ok=True)
    env = dict(os.environ)
    env.update(
        COMPOSE_PROJECT_NAME=project,
        RL_IMAGE=image,
        RL_PROFILE=profile,
        RL_RUN_DIR=f"/runs/{run_name}",
        RL_RERUN_MODE="off",
    )
    up = subprocess.run(
        COMPOSE_BASE + ["up", "-d"],
        env=env,
        capture_output=True,
        text=True,
        timeout=600.0,
    )
    if up.returncode != 0:
        subprocess.run(
            COMPOSE_BASE + ["down", "-v", "--remove-orphans"],
            env=env,
            capture_output=True,
            timeout=300.0,
        )
        pytest.fail(f"compose up failed:\n{up.stdout}\n{up.stderr}")

    stack = ProfileStack(profile=profile, env=env, run_dir=run_dir)
    try:
        stack.wait_for_ready()
        yield stack
    finally:
        subprocess.run(
            COMPOSE_BASE + ["down", "-v", "--remove-orphans"],
            env=env,
            capture_output=True,
            timeout=300.0,
        )


@pytest.mark.docker
@pytest.mark.parametrize("profile", ["baseline", "tuned"])
def test_base_can_start_before_the_rover(profile):
    """Compose starts both at once, so either can be first by a moment.

    A tuned base router that connects TCP and UDP side by side exits when it
    looks up ``rover`` before that name exists. It has to connect TCP first.
    """
    run_name = f"it-order-{uuid.uuid4().hex[:8]}"
    run_dir = REPO_ROOT / "runs" / run_name
    run_dir.mkdir(parents=True, exist_ok=True)
    env = dict(os.environ)
    env.update(
        COMPOSE_PROJECT_NAME=f"rl-it-order-{random.randrange(0, 1 << 32):08x}",
        RL_PROFILE=profile,
        RL_RUN_DIR=f"/runs/{run_name}",
        RL_RERUN_MODE="off",
    )
    stack = ProfileStack(profile=profile, env=env, run_dir=run_dir)
    try:
        for side in ("base", "rover"):
            up = stack.compose("up", "-d", "--no-deps", side, timeout=300.0)
            assert up.returncode == 0, up.stderr
            time.sleep(3.0)
        try:
            stack.wait_for_ready()
        except AssertionError as error:
            logs = stack.compose("logs", "--no-color", "--tail", "20", "base").stdout
            raise AssertionError(f"{error}\nbase container:\n{logs}") from error
        opened = [
            "udp" if "src: udp/" in line else "tcp"
            for line in _router_log(stack, "base").splitlines()
            if "New transport link opened" in line
        ]
        assert opened == (["tcp", "udp"] if profile == "tuned" else ["tcp"])
    finally:
        stack.compose("down", "-v", "--remove-orphans", timeout=300.0)


@pytest.mark.docker
def test_rover_topics_visible_from_base(profile_stack):
    deadline = time.monotonic() + 15.0
    listed: set[str] = set()
    while time.monotonic() < deadline:
        result = profile_stack.exec("base", "ros2", "topic", "list", "--no-daemon", timeout=30.0)
        if result.returncode == 0:
            listed = set(result.stdout.split())
            if REQUIRED_TOPICS <= listed:
                return
        time.sleep(1.0)
    pytest.fail(
        f"{profile_stack.profile}: missing topics after 15 s: "
        f"{sorted(REQUIRED_TOPICS - listed)}; got: {sorted(listed)}"
    )


@pytest.mark.docker
def test_only_router_link_crosses_radio(profile_stack):
    result = profile_stack.exec("rover", "ss", "-tunpH", timeout=30.0)
    assert result.returncode == 0, result.stderr

    networks = profile_stack.inspect("rover")["NetworkSettings"]["Networks"]
    radio_name = f"{profile_stack.env['COMPOSE_PROJECT_NAME']}_radio"
    assert set(networks) == {radio_name}, (
        f"{profile_stack.profile}: rover must be attached only to {radio_name}, "
        f"got {sorted(networks)}"
    )
    radio = profile_stack.network_inspect(radio_name)
    assert radio["Internal"] is True, f"radio network is not internal: {radio['Name']}"
    subnet = ipaddress.ip_network(radio["IPAM"]["Config"][0]["Subnet"])

    offenders = []
    router_links = 0
    for line in result.stdout.splitlines():
        fields = line.split()
        if len(fields) < 6 or fields[1] not in ("ESTAB", "UNCONN"):
            continue
        peer = fields[5]
        if _is_loopback(peer) or peer.endswith(":*") or peer == "*:*":
            continue
        host = peer.rsplit(":", 1)[0].strip("[]").removeprefix("::ffff:")
        try:
            in_radio = ipaddress.ip_address(host) in subnet
        except ValueError:
            in_radio = False
        if "rmw_zenohd" not in line or not in_radio:
            offenders.append((line, str(subnet)))
        else:
            router_links += 1
    assert not offenders, (
        f"{profile_stack.profile}: sockets other than the router on the radio subnet: {offenders}"
    )
    assert router_links >= 1, "no router socket crosses the radio; check the ss parsing"

    udp = profile_stack.exec("rover", "ss", "-uanp", timeout=30.0)
    assert udp.returncode == 0, udp.stderr
    udp_router = [
        line
        for line in udp.stdout.splitlines()
        if ":7447" in line and "rmw_zenohd" in line and line.startswith("UNCONN")
    ]
    if profile_stack.profile == "tuned":
        udp_router = _wait_for_udp_router_socket(profile_stack)
        assert udp_router, f"tuned profile has no best-effort UDP socket:\n{udp.stdout}"
    else:
        assert not udp_router, f"baseline profile must stay TCP-only:\n{udp.stdout}"


@pytest.mark.docker
def test_ready_waits_for_the_udp_link(profile_stack):
    """Every topic arrives over TCP alone, so readiness has to look at the link.

    Pointing the check at a folder without a router log is the same to it as a
    router that has not brought the link up yet.
    """
    no_log = ("-e", "RL_RUN_DIR=/runs/no-such-run")
    for side in ("rover", "base"):
        result = profile_stack.compose(
            "exec", "-T", *no_log, side, "/opt/rl/ready.sh", "--timeout", "15"
        )
        if profile_stack.profile == "tuned":
            assert result.returncode == 1, result.stdout
            assert "NOT READY: missing: UDP router link (0/1)" in result.stdout, result.stdout
        else:
            # Baseline is TCP only, so there is nothing more to wait for.
            assert result.returncode == 0, f"{result.stdout}\n{result.stderr}"


@pytest.mark.docker
def test_tuned_uses_udp_for_best_effort(stack):
    _wait_for_ready(stack)

    sockets = _wait_for_udp_router_socket(stack, timeout_s=30.0)
    assert sockets, "no UDP socket owned by rmw_zenohd on :7447"

    _wait_for_radio_tcp_link(stack, timeout_s=30.0)

    log = _wait_for_router_links(stack, "rover", timeout_s=30.0)
    assert "Zenoh can be reached at: udp/" in log, "rover log has no UDP locator"
    assert "Zenoh can be reached at: tcp/" in log, "rover log has no TCP locator"
    accepted = [line for line in log.splitlines() if "link accepted" in line]
    udp_links = [line for line in accepted if "src: udp/" in line and "is_reliable: false" in line]
    tcp_links = [line for line in accepted if "src: tcp/" in line and "is_reliable: true" in line]
    assert udp_links, f"router log has no accepted best-effort UDP link:\n{log}"
    assert tcp_links, f"router log has no accepted reliable TCP link:\n{log}"

    def _base_udp_link() -> bool:
        base_log = _router_log(stack, "base")
        return any(
            "src: udp/" in line and "is_reliable: false" in line for line in base_log.splitlines()
        )

    deadline = time.monotonic() + 30.0
    while not _base_udp_link():
        if time.monotonic() >= deadline:
            raise AssertionError(f"base log has no opened UDP link:\n{_router_log(stack, 'base')}")
        time.sleep(0.5)

    video_rx = stack.run_dir / "base" / VIDEO_RX
    before_frames = len(_records(video_rx))
    before_udp = _udp_datagrams(stack, "rover")
    after_frames = before_frames
    after_udp = before_udp
    started = time.monotonic()
    deadline = started + 30.0
    while time.monotonic() < deadline:
        time.sleep(2.0)
        after_frames = len(_records(video_rx))
        after_udp = _udp_datagrams(stack, "rover")
        if after_frames > before_frames and after_udp > before_udp:
            break

    assert after_frames > before_frames, "video frames did not keep flowing"
    assert after_udp > before_udp, (
        f"rover UDP datagram counter did not increase while video flowed: "
        f"{before_udp} -> {after_udp}"
    )
    print(
        f"udp proof: {after_frames - before_frames} video frames, "
        f"{after_udp - before_udp} UdpOutDatagrams in {time.monotonic() - started:.1f} s"
    )


def _wait_for_router(stack, side: str, timeout_s: float = 30.0) -> None:
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        result = stack.exec(side, "ss", "-tln", timeout=30.0)
        if result.returncode == 0 and ":7447" in result.stdout:
            return
        time.sleep(0.2)
    raise AssertionError(f"router did not listen on {side} within {timeout_s:.0f} s")


def _wait_for_ready(stack) -> None:
    for side in ("rover", "base"):
        _wait_for_router(stack, side)
        for _attempt in range(3):
            result = stack.exec(side, "/opt/rl/ready.sh", timeout=90.0)
            if result.returncode == 0 or re.search(r"^READY:", result.stdout, re.MULTILINE):
                break
            time.sleep(1.0)
        else:
            raise AssertionError(f"{side} is not ready:\n{result.stdout}\n{result.stderr}")


# A router that lost track of the other side is restarted, and all comes back.
# Zenoh gets into that state only once in many outages, so these tests write the
# router's error lines into its log instead of waiting for it.
LOST_TRACK = "ERROR rx-1 ThreadId(08) zenoh::net::protocol::network: Cannot find link 0"
RECEIVED_LOGS = (
    "rover/teleop_rx.jsonl",
    "rover/heartbeat_rx.jsonl",
    "base/telemetry_rx.jsonl",
    "base/video_rx.jsonl",
)


@pytest.fixture(scope="module")
def recovery_stack():
    run_name = f"it-recovery-{uuid.uuid4().hex[:8]}"
    (REPO_ROOT / "runs" / run_name).mkdir(parents=True)
    env = dict(os.environ)
    env.update(
        COMPOSE_PROJECT_NAME=f"rl-it-recovery-{random.randrange(0, 1 << 32):08x}",
        RL_RUN_DIR=f"/runs/{run_name}",
        RL_RERUN_MODE="off",
    )
    stack = Compose(repo_root=REPO_ROOT, env=env)
    try:
        stack.up(profile="tuned", run_dir=env["RL_RUN_DIR"])
        yield stack
    finally:
        stack.down()


def _shell(stack: Compose, side: str, script: str) -> str:
    result = stack.exec_in(side, ["bash", "-c", script])
    assert result.returncode == 0, f"{side}: {script}: {result.stdout}{result.stderr}"
    return result.stdout


def _router_pid(stack: Compose, side: str) -> str:
    return _shell(stack, side, "grep -lx rmw_zenohd /proc/[0-9]*/comm || true").strip()


def _write_errors(stack: Compose, side: str, count: int) -> None:
    log = f"{stack.env['RL_RUN_DIR']}/{side}/zenohd.log"
    _shell(stack, side, f"for _ in $(seq {count}); do echo '{LOST_TRACK}' >> {log}; done")


def _restarts(stack: Compose, side: str) -> int:
    path = f"{stack.env['RL_RUN_DIR']}/{side}/zenoh_events.jsonl"
    lines = _shell(stack, side, f"cat {path}").splitlines()
    return sum(json.loads(line)["event"] == "router_restarted" for line in lines)


def _sizes(stack: Compose) -> dict[str, int]:
    files = [f"{stack.env['RL_RUN_DIR']}/{name}" for name in RECEIVED_LOGS]
    output = _shell(stack, "base", f"stat -c '%n %s' {' '.join(files)}")
    return {name: int(size) for name, size in (line.split() for line in output.splitlines())}


@pytest.mark.docker
def test_a_short_burst_does_not_restart_the_router(recovery_stack):
    stack = recovery_stack
    before = _router_pid(stack, "rover")
    _write_errors(stack, "rover", 15)
    time.sleep(3)
    assert before
    assert _router_pid(stack, "rover") == before
    assert _restarts(stack, "rover") == 0


@pytest.mark.docker
@pytest.mark.parametrize("side", ["rover", "base"])
def test_a_router_that_lost_track_is_restarted_and_everything_flows(recovery_stack, side):
    stack = recovery_stack
    before = _router_pid(stack, side)
    _write_errors(stack, side, 60)
    deadline = time.monotonic() + 15
    while _router_pid(stack, side) in ("", before):
        assert time.monotonic() < deadline, "the router was not restarted"
        time.sleep(0.5)
    assert _restarts(stack, side) == 1

    for ready_side in ("rover", "base"):
        ready = stack.exec_in(ready_side, ["/opt/rl/ready.sh", "--timeout", "30"])
        assert ready.returncode == 0, f"{ready_side}: {ready.stdout}{ready.stderr}"
    # The readiness check subscribes anew. The nodes that were running all along
    # have to get their messages again as well.
    start = _sizes(stack)
    time.sleep(5)
    end = _sizes(stack)
    assert [name for name in start if end[name] <= start[name]] == []


@pytest.mark.docker
def test_a_router_that_dies_is_recorded(recovery_stack):
    """Leaves the stack without a link, so it has to stay the last test on it."""
    stack = recovery_stack
    path = f"{stack.env['RL_RUN_DIR']}/base/zenoh_events.jsonl"
    pid = _router_pid(stack, "base").split("/")[2]
    _shell(stack, "base", f"kill -9 {pid}")
    deadline = time.monotonic() + 10
    while True:
        events = [json.loads(line) for line in _shell(stack, "base", f"cat {path}").splitlines()]
        ends = [event for event in events if event["event"] == "router_exited"]
        if ends or time.monotonic() >= deadline:
            break
        time.sleep(0.5)
    assert len(ends) == 1
    assert ends[0]["code"] != 0
