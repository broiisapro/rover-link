"""Bytes the rover's router sends to the base over TCP, around an outage."""

import os, random, re, sys, time, uuid
from pathlib import Path

from rover_link_harness.compose import Compose

ROOT = Path.cwd()
variant, outage = sys.argv[1], float(sys.argv[2])
name = f"announce-{uuid.uuid4().hex[:6]}"
(ROOT / "runs" / name).mkdir(parents=True)
env = {
    **os.environ,
    "COMPOSE_PROJECT_NAME": f"rl-announce-{random.randrange(1 << 32):08x}",
    "RL_RUN_DIR": f"/runs/{name}",
    "RL_RERUN_MODE": "off",
}
files = []
if variant == "nav2":
    files = ["docker/compose.nav.yaml"]
    env["RL_EXTRA_LAUNCH"] = "nav2_bringup navigation_launch.py"
stack = Compose(repo_root=ROOT, env=env, compose_files=files)


def sent():
    """{peer port: bytes} of the connections that do not stay inside the rover."""
    out = stack.exec_in("rover", ["ss", "-tinHO", "sport", "=", ":7447"]).stdout
    found = {}
    for line in out.splitlines():
        ends = re.findall(r"(?:::ffff:)?(\d+\.\d+\.\d+\.\d+)\]?:(\d+)", line)
        count = re.search(r"bytes_sent:(\d+)", line)
        if len(ends) == 2 and count and ends[0][0] != ends[1][0]:
            found[ends[1][1]] = int(count[1])
    return found


def watch(label, seconds):
    start = time.monotonic()
    first = last = sent()
    rows = []
    while time.monotonic() - start < seconds:
        time.sleep(1)
        now = sent()
        delta = sum(v - last.get(k, 0) for k, v in now.items())
        rows.append(delta)
        last = now
    total = sum(rows)
    print(f"{variant} {outage:.0f}s | {label}: {total} B in {seconds} s; per step {rows}; links {list(first)} -> {list(last)}", flush=True)
    return total


def tc(*args):
    for side in ("rover", "base"):
        dev = stack.exec_in(side, ["sh", "-c", "ip -o -4 route show default | awk '{print $5}'"]).stdout.strip() or "eth0"
        done = stack.exec_in(side, ["tc", "qdisc", args[0], "dev", dev, "root", *args[1:]])
        assert done.returncode == 0, done.stderr


try:
    stack.up(profile="tuned", run_dir=env["RL_RUN_DIR"])
    time.sleep(45)
    print(f"{variant} {outage:.0f}s | since the start: {sent()}", flush=True)
    topics = stack.exec_in("rover", ["ros2", "topic", "list"]).stdout.split()
    nodes = stack.exec_in("rover", ["ros2", "node", "list"]).stdout.split()
    print(f"{variant} {outage:.0f}s | {len(nodes)} nodes, {len(topics)} topics", flush=True)
    watch("before", 20)
    tc("add", "netem", "loss", "100%")
    time.sleep(outage)
    tc("del")
    watch("after", 40)
    watch("later", 20)
finally:
    stack.down()
