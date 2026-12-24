"""After an outage of 35 to 45 s: when do heartbeats and telemetry flow again?"""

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
name = f"silence-{uuid.uuid4().hex[:6]}"
run = ROOT / "runs" / name
run.mkdir(parents=True)
env = {
    **os.environ,
    "COMPOSE_PROJECT_NAME": f"rl-silence-{random.randrange(1 << 32):08x}",
    "RL_RUN_DIR": f"/runs/{name}",
    "RL_RERUN_MODE": "off",
}
files = []
if variant != "as-it-is":
    overlay = ROOT / f"{name}.yaml"
    value = json.dumps(f"(rx: (worker_threads: {int(variant)}))")
    lines = f"    environment:\n      ZENOH_RUNTIME: {value}\n"
    overlay.write_text(f"services:\n  rover:\n{lines}  base:\n{lines}")
    files = [overlay]


class Overlaid(Compose):
    def command(self, *args):
        first = super().command()
        return [*first, *(part for file in files for part in ("-f", str(file))), *args]


stack = Overlaid(repo_root=ROOT, env=env)


def say(text):
    print(f"{variant} {outage:.0f}s | {text}", flush=True)


def tc(*args):
    for side in ("rover", "base"):
        done = stack.exec_in(side, ["tc", "qdisc", args[0], "dev", "eth0", "root", *args[1:]])
        assert done.returncode == 0, done.stderr


LOOK = r"""
pid=$(grep -lx rmw_zenohd /proc/[0-9]*/comm | head -1 | cut -d/ -f3)
for t in /proc/$pid/task/*; do c=$(cat $t/comm); case $c in rx-*|tx-*) echo "T $c $(cat $t/wchan)";; esac; done
ss -tinHO sport = :7447 or dport = :7447 | grep -v 127.0.0.1 | grep -oE 'backoff:[0-9]+|rto:[0-9]+|unacked:[0-9]+|notsent:[0-9]+' | tr '\n' ' '
"""


def gaps(path, cut, end):
    times = [cut]
    for line in path.read_text().splitlines():
        try:
            t = json.loads(line)["t_recv_ns"]
        except (json.JSONDecodeError, KeyError):
            continue
        if cut <= t <= end:
            times.append(t)
    times.append(end)
    return [
        f"{(a - cut) / 1e9:.1f} to {(b - cut) / 1e9:.1f}"
        for a, b in zip(times, times[1:], strict=False)
        if b - a > 7e8
    ]


try:
    stack.up(profile="tuned", run_dir=env["RL_RUN_DIR"])
    time.sleep(20)
    cut = time.time_ns()
    tc("add", "netem", "loss", "100%")
    time.sleep(outage)
    tc("del")
    back = (time.time_ns() - cut) / 1e9
    for _ in range(12):
        for side in ("rover", "base"):
            seen = " ".join(stack.exec_in(side, ["bash", "-c", LOOK]).stdout.split("\n"))
            say(f"{(time.time_ns() - cut) / 1e9:.1f} {side}: {re.sub(' +', ' ', seen)}")
        time.sleep(1)
    time.sleep(12)
    end = time.time_ns()
    say(
        f"RESULT back at {back:.1f}; rover hears nothing: {gaps(run / 'rover/heartbeat_rx.jsonl', cut, end)}; "
        f"base hears nothing: {gaps(run / 'base/telemetry_rx.jsonl', cut, end)}; "
        f"science gaps: {gaps(run / 'base/science_rx.jsonl', cut, end)[:6]}"
    )
finally:
    stack.down()
