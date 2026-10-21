#!/usr/bin/env python3
"""Readiness check: wait until every topic this side subscribes to has
delivered at least one message. Prints READY: n/n topics or
NOT READY: missing: <topics> and exits 0 or 1.
"""

from __future__ import annotations

import argparse
import os
import sys
import threading
import time

import rclpy
from rover_link_common import topics
from rover_link_common.qos import profile_for

# Event-driven topics carry a message only when something happens: the
# keyframe request is sent on a frame gap (and once at stream start), so a
# healthy stack can legitimately publish nothing while this probe listens.
# Readiness must not wait for them; the video stack tests cover the request
# path itself.
EVENT_DRIVEN = frozenset({"/rl/video/keyframe_request"})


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

    specs = [spec for spec in topics.load() if side in spec.sub and spec.name not in EVENT_DRIVEN]
    if not specs:
        print("NOT READY: no topics for this side", flush=True)
        return 1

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
                if len(seen) == len(specs):
                    ready = True
                    break
    finally:
        node.destroy_node()
        rclpy.try_shutdown()

    if ready:
        print(f"READY: {len(seen)}/{len(specs)} topics", flush=True)
        return 0
    missing = sorted({spec.name for spec in specs} - seen)
    print(f"NOT READY: missing: {', '.join(missing)}", flush=True)
    return 1


if __name__ == "__main__":
    sys.exit(main())
