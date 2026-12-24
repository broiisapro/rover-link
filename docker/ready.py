#!/usr/bin/env python3
"""Readiness check: wait until every topic this side subscribes to has
delivered at least one message, except those marked `wait_ready: false` in the
topic table, which a healthy stack may stay silent on. Video may arrive as whole
frames or, with error correction, as shards. On a profile whose routers also use
UDP, wait for that link too. Prints READY: n/n topics or NOT READY: missing:
<topics> and exits 0 or 1.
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

# Topics whose messages can come on another topic instead, depending on a setting.
INSTEAD = {"/rl/video/frames": "/rl/video/shard"}

ANSI = re.compile(r"\x1b\[[0-9;]*m")
# How the router logs, at debug level, that a link opens and that it ends.
LINK_UP = re.compile(
    r"New transport link (?:opened from (?P<self1>\w+) to (?P<peer1>\w+)"
    r"|accepted from (?P<peer2>\w+) to (?P<self2>\w+))"
    r":.*?\bsrc: (?P<src>\w+/\S+), dst: (?P<dst>\w+/\S+),"
)
LINK_LOST = re.compile(r"[RT]X task failed: (?P<src>udp/\S+) => (?P<dst>udp/.+?:\d+):")
SESSION_LOST = re.compile(r"\[(?P<self>\w+)\] Closing transport with peer: (?P<peer>\w+)")


def still_missing(wanted: set[str], seen: set[str]) -> set[str]:
    """The topics that delivered nothing, neither themselves nor on their stand-in."""
    return {name for name in wanted if name not in seen and INSTEAD.get(name) not in seen}


def udp_links_wanted(profile: str) -> int:
    """How many UDP links the base router opens to the rover on this profile."""
    path = config_dir() / "profiles" / profile / "endpoints.yaml"
    endpoints = yaml.safe_load(path.read_text(encoding="utf-8"))
    return sum(str(url).startswith("udp/") for url in endpoints["base_router_connect"])


def udp_links_up(router_log: Path) -> int:
    """How many addresses of the other side this router now has a UDP link to.

    Each radio has its own address, so one radio's link counts once even if it
    was opened twice. A router that was started again has a new ID, and the links
    of the old one are gone.
    """
    try:
        text = router_log.read_text(encoding="utf-8", errors="replace")
    except FileNotFoundError:
        return 0
    newest = None
    links: dict[tuple[str, str], tuple[str, str]] = {}
    for line in ANSI.sub("", text).splitlines():
        if match := LINK_UP.search(line):
            newest = match["self1"] or match["self2"]
            peer = match["peer1"] or match["peer2"]
            links[match["src"], match["dst"]] = (newest, peer)
        elif match := LINK_LOST.search(line):
            links.pop((match["src"], match["dst"]), None)
        elif match := SESSION_LOST.search(line):
            gone = (match["self"], match["peer"])
            links = {link: ends for link, ends in links.items() if ends != gone}
    alive = [dst for (_, dst), (own, _) in links.items() if own == newest]
    return len({dst.rpartition(":")[0] for dst in alive if dst.startswith("udp/")})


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

    wanted = {spec.name for spec in specs}
    stand_ins = [
        spec
        for name, spec in topics.by_name().items()
        if name in {INSTEAD.get(topic) for topic in wanted}
    ]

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
    for spec in [*specs, *stand_ins]:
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
                all_seen = not still_missing(wanted, seen)
            if all_seen and udp_links_up(router_log) >= links_wanted:
                ready = True
                break
    finally:
        node.destroy_node()
        rclpy.try_shutdown()

    if ready:
        print(f"READY: {len(wanted)}/{len(wanted)} topics", flush=True)
        return 0
    missing = sorted(still_missing(wanted, seen))
    links = udp_links_up(router_log)
    if links < links_wanted:
        missing.append(f"UDP router link ({links}/{links_wanted})")
    print(f"NOT READY: missing: {', '.join(missing)}", flush=True)
    return 1


if __name__ == "__main__":
    sys.exit(main())
