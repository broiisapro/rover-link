"""Tuned transport topology (FR-1.4).

The tuned profile opens a reliable TCP link and a best-effort UDP link between
the two routers. This module checks the live stack: both links exist in the
rover's socket table and router log, video traffic keeps flowing, and the UDP
datagram counters increase while it does.
"""

from __future__ import annotations

import json
import re
import time
from pathlib import Path

import pytest

ANSI = re.compile(r"\x1b\[[0-9;]*m")
ROUTER_LOG = "zenohd.log"
VIDEO_RX = "video_rx.jsonl"


def _records(path: Path) -> list[dict]:
    if not path.is_file():
        return []
    return [json.loads(line) for line in path.read_text().splitlines() if line.strip()]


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
        result = stack.exec(side, "/opt/rl/ready.sh", timeout=90.0)
        assert result.returncode == 0, f"{side} is not ready:\n{result.stdout}\n{result.stderr}"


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


@pytest.mark.docker
def test_tuned_uses_udp_for_best_effort(stack):
    _wait_for_ready(stack)

    sockets = stack.exec("rover", "ss", "-uanp", timeout=30.0)
    assert sockets.returncode == 0, sockets.stderr
    udp_router = [
        line
        for line in sockets.stdout.splitlines()
        if ":7447" in line and "rmw_zenohd" in line and line.startswith("UNCONN")
    ]
    assert udp_router, f"no UDP socket owned by rmw_zenohd on :7447:\n{sockets.stdout}"

    tcp_sockets = stack.exec("rover", "ss", "-tanp", timeout=30.0)
    assert tcp_sockets.returncode == 0, tcp_sockets.stderr
    tcp_router = [
        line
        for line in tcp_sockets.stdout.splitlines()
        if ":7447" in line and "rmw_zenohd" in line and "172." in line
    ]
    assert tcp_router, f"no radio TCP link owned by rmw_zenohd:\n{tcp_sockets.stdout}"

    log = _router_log(stack, "rover")
    assert "Zenoh can be reached at: udp/" in log, "rover log has no UDP locator"
    assert "Zenoh can be reached at: tcp/" in log, "rover log has no TCP locator"
    accepted = [line for line in log.splitlines() if "link accepted" in line]
    udp_links = [line for line in accepted if "src: udp/" in line and "is_reliable: false" in line]
    tcp_links = [line for line in accepted if "src: tcp/" in line and "is_reliable: true" in line]
    assert udp_links, f"router log has no accepted best-effort UDP link:\n{log}"
    assert tcp_links, f"router log has no accepted reliable TCP link:\n{log}"
    base_log = _router_log(stack, "base")
    assert any(
        "src: udp/" in line and "is_reliable: false" in line for line in base_log.splitlines()
    ), "base log has no opened UDP link"

    video_rx = stack.run_dir / "base" / VIDEO_RX
    before_frames = len(_records(video_rx))
    before_udp = _udp_datagrams(stack, "rover")
    time.sleep(6.0)
    after_frames = len(_records(video_rx))
    after_udp = _udp_datagrams(stack, "rover")

    assert after_frames > before_frames, "video frames did not keep flowing"
    assert after_udp > before_udp, (
        f"rover UDP datagram counter did not increase while video flowed: "
        f"{before_udp} -> {after_udp}"
    )
    print(
        f"udp proof: {after_frames - before_frames} video frames, "
        f"{after_udp - before_udp} UdpOutDatagrams in 6 s"
    )
