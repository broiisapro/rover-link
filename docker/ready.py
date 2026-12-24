#!/usr/bin/env python3
"""Readiness check: wait until every topic this side subscribes to has
delivered at least one message, except those marked `wait_ready: false` in the
topic table, which a healthy stack may stay silent on. On a profile whose
routers also use UDP, wait for that link too. Prints READY: n/n topics or
NOT READY: missing: <topics> and exits 0 or 1.
"""

from __future__ import annotations

import argparse
import os
import re
import sys
import threading
import time
from pathlib import Path

import rclpy
import yaml
from rover_link_common import topics
from rover_link_common.paths import config_dir
from rover_link_common.qos import profile_for

ANSI = re.compile(r"\x1b\[[0-9;]*m")
UDP_LINK = re.compile(r"New transport link (?:opened|accepted) .*\bsrc: udp/")


def udp_links_wanted(profile: str) -> int:
    """How many UDP links the base router opens to the rover on this profile."""
    path = config_dir() / "profiles" / profile / "endpoints.yaml"
    endpoints = yaml.safe_load(path.read_text(encoding="utf-8"))
    return sum(str(url).startswith("udp/") for url in endpoints["base_router_connect"])


def udp_links_up(router_log: Path) -> int:
    """How many UDP links this side's router has logged since it started."""
    try:
        text = router_log.read_text(encoding="utf-8", errors="replace")
    except FileNotFoundError:
        return 0
    return sum(bool(UDP_LINK.search(line)) for line in ANSI.sub("", text).splitlines())


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(prog="ready.sh")
    parser.add_argument("--timeout", type=float, default=30.0)
    args = parser.parse_args(argv if argv is not None else sys.argv[1:])

    side = os.environ.get("RL_SIDE", "")
    profile = os.environ.get("RL_PROFILE", "")
    if side not in ("rover", "base"):
        print(f"NOT READY: RL_SIDE must be 'rover' or 'base' (got {side!r})", flush=True)
        return 1
    if not profile:
        print("NOT READY: RL_PROFILE is not set", flush=True)
        return 1

    specs = [spec for spec in topics.load() if side in spec.sub and spec.wait_ready]
    if not specs:
        print("NOT READY: no topics for this side", flush=True)
        return 1

    # Messages cross without the UDP link too: the routers fall back to TCP. A
    # measurement that starts like that describes a different link, and nothing
    # in its results says so.
    links_wanted = udp_links_wanted(profile)
    router_log = Path(os.environ.get("RL_RUN_DIR", "")) / side / "zenohd.log"

    rclpy.init()
    node = rclpy.create_node("ready_check")
    seen: set[str] = set()
    lock = threading.Lock()

    def make_callback(name: str):
        def callback(_msg) -> None:
            with lock:
                seen.add(name)

        return callback

    subscriptions = []
    for spec in specs:
        subscriptions.append(
            node.create_subscription(
                topics.msg_class(spec),
                spec.name,
                make_callback(spec.name),
                profile_for(spec.cls, profile, spec.name),
            )
        )

    ready = False
    deadline = time.monotonic() + args.timeout
    try:
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.2)
            with lock:
                all_seen = len(seen) == len(specs)
            if all_seen and udp_links_up(router_log) >= links_wanted:
                ready = True
                break
    finally:
        node.destroy_node()
        rclpy.try_shutdown()

    if ready:
        print(f"READY: {len(seen)}/{len(specs)} topics", flush=True)
        return 0
    missing = sorted({spec.name for spec in specs} - seen)
    links = udp_links_up(router_log)
    if links < links_wanted:
        missing.append(f"UDP router link ({links}/{links_wanted})")
    print(f"NOT READY: missing: {', '.join(missing)}", flush=True)
    return 1


if __name__ == "__main__":
    sys.exit(main())
