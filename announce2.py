"""Everything the rover sends to the base over its radio, around an outage."""

import json
import os
import random
import re
import sys
import time
import uuid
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


def say(text):
    print(f"{variant} {outage:.0f}s | {text}", flush=True)


def sent():
    """All bytes the rover's radio interface has sent so far."""
    path = "/sys/class/net/eth0/statistics/tx_bytes"
    return int(stack.exec_in("rover", ["cat", path]).stdout)


def watch(label, seconds):
    start = time.monotonic()
    last, rows = sent(), []
    while time.monotonic() - start < seconds:
        time.sleep(1)
        now = sent()
        rows.append(now - last)
        last = now
    say(f"{label}: {sum(rows)} B; per step {rows}")


def tc(*args):
    for side in ("rover", "base"):
        done = stack.exec_in(side, ["tc", "qdisc", args[0], "dev", "eth0", "root", *args[1:]])
        assert done.returncode == 0, done.stderr


try:
    stack.up(profile="tuned", run_dir=env["RL_RUN_DIR"])
    say(f"at ready: {sent()} B")
    # Without video the rest is small enough to see.
    assert stack.exec_in("rover", ["pkill", "-f", "encoder_node"]).returncode == 0
    time.sleep(45)
    watch("before", 20)
    tc("add", "netem", "loss", "100%")
    time.sleep(outage)
    tc("del")
    watch("after", 40)
    watch("later", 20)
    for side in ("rover", "base"):
        events = (ROOT / "runs" / name / side / "zenoh_events.jsonl").read_text().split()
        say(f"{side} events: {events}")
    text = (ROOT / "runs" / name / "base/zenohd.log").read_text(errors="replace")
    for line in re.sub(r"\x1b\[[0-9;]*m", "", text).splitlines():
        wanted = ("New transport link opened", "Closing transport", "task failed")
        if any(word in line for word in wanted) and "127.0.0.1" not in line and "[::1]" not in line:
            say(f"log: {line[:330]}")
    lines = (ROOT / "runs" / name / "base/science_rx.jsonl").read_text().splitlines()[:-1]
    records = [json.loads(line) for line in lines]
    say(f"last science record: {records[-1]}")
    seqs = [next(value for key, value in record.items() if "seq" in key) for record in records]
    gaps = [(a, b) for a, b in zip(seqs, seqs[1:], strict=False) if b != a + 1]
    say(f"science received {len(seqs)}, gaps {gaps}")
finally:
    stack.down()
