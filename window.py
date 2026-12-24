"""Bring the link back at the moment one side gives up. Does everything flow again?

window.py <variant> <rounds>
both    both directions cut at once, back when the first side gives up
rover   what the rover sends is cut 20 s earlier
base    what the base sends is cut 20 s earlier
long    both cut at once, back after 95 s
"""

import json
import os
import random
import subprocess
import sys
import time
import uuid
from pathlib import Path

from rover_link_harness.compose import Compose

ROOT = Path.cwd()
variant, rounds = sys.argv[1], int(sys.argv[2])
setting = sys.argv[3]
FILES = {
    "base": ("telemetry_rx.jsonl", "science_rx.jsonl"),
    "rover": ("heartbeat_rx.jsonl", "teleop_rx.jsonl"),
}
bad = 0
(ROOT / "threads").mkdir(exist_ok=True)


def events(run, side, since):
    found = []
    for line in (run / side / "zenoh_events.jsonl").read_text().splitlines():
        record = json.loads(line)
        if record["t_ns"] >= since:
            found.append((record["event"], (record["t_ns"] - since) / 1e9))
    return found


def one(number):
    name = f"window-{variant}-{number}-{uuid.uuid4().hex[:6]}"
    run = ROOT / "runs" / name
    run.mkdir(parents=True)
    env = {
        **os.environ,
        "COMPOSE_PROJECT_NAME": f"rl-window-{random.randrange(1 << 32):08x}",
        "RL_RUN_DIR": f"/runs/{name}",
        "RL_RERUN_MODE": "off",
    }
    overlay = ROOT / f"{name}.yaml"
    rx = "    environment:\n      ZENOH_RUNTIME: '(rx: (worker_threads: 8))'\n"
    overlay.write_text(f"services:\n  rover:\n{rx}  base:\n{rx}" if setting == "rx8" else "services: {}\n")

    class Overlaid(Compose):
        def command(self, *args):
            return [*super().command(), "-f", str(overlay), *args]

    stack = Overlaid(repo_root=ROOT, env=env)
    peer = {"rover": "base", "base": "rover"}
    devices = {}

    def tc(side, *args):
        done = stack.exec_in(side, ["tc", "qdisc", args[0], "dev", devices[side], "root", *args[1:]])
        assert done.returncode == 0, done.stderr

    def sizes():
        return {f"{s}/{f}": (run / s / f).stat().st_size for s in FILES for f in FILES[s]}

    try:
        stack.up(profile="tuned", run_dir=env["RL_RUN_DIR"])
        time.sleep(8)
        for side in peer:
            find = f"ip -o route get $(getent ahostsv4 {peer[side]} | head -1 | cut -d' ' -f1) | grep -oP 'dev \\K\\S+'"
            devices[side] = stack.exec_in(side, ["bash", "-c", find]).stdout.strip()
        order = ["base", "rover"] if variant == "base" else ["rover", "base"]
        cut = time.time_ns()
        tc(order[0], "add", "netem", "loss", "100%")
        if variant in ("rover", "base"):
            time.sleep(20)
        tc(order[1], "add", "netem", "loss", "100%")
        if variant == "long":
            time.sleep(95)
        else:
            while not any(e == "session_lost" for s in FILES for e, _ in events(run, s, cut)):
                assert time.time_ns() - cut < 150e9, "nobody gave up"
                time.sleep(0.05)
        for side in order:
            tc(side, "del")
        back = (time.time_ns() - cut) / 1e9
        time.sleep(45)
        before = sizes()
        time.sleep(5)
        after = sizes()
        stuck = [k for k in before if after[k] <= before[k]]
        rate = {k: after[k] - before[k] for k in before}
        print(f"RESULT {variant} {number} {'STUCK ' + ' '.join(stuck) if stuck else 'ok'}", flush=True)
        print(f"  back {back:.1f} bytes in 5 s {rate}", flush=True)
        print(f"  cut on {devices}", flush=True)
        if stuck:
            for side in FILES:
                box = stack.run_compose("ps", "-q", side).stdout.strip()
                done = subprocess.run(
                    ["docker", "run", "--rm", f"--pid=container:{box}", "--cap-add", "SYS_PTRACE", "--entrypoint", "bash", "gdb",
                     "-c", "gdb -batch -p $(grep -lx rmw_zenohd /proc/[0-9]*/comm | head -1 | cut -d/ -f3) -ex 'thread apply all bt 45' 2>&1"],
                    capture_output=True, text=True)
                (ROOT / "threads" / f"{name}-{side}.txt").write_text(done.stdout + done.stderr)
            waited = time.monotonic()
            while time.monotonic() - waited < 150:
                now = sizes()
                if all(now[k] > after[k] for k in now):
                    print(f"  flows again {time.monotonic() - waited:.0f} s later", flush=True)
                    break
                time.sleep(1)
            else:
                print("  still stuck 150 s later", flush=True)
        for side in FILES:
            print(f"  {side}: {[(e, round(t, 1)) for e, t in events(run, side, cut)]}", flush=True)
        return bool(stuck)
    finally:
        stack.down()


for number in range(rounds):
    bad += one(number)
print(f"TOTAL {setting} {variant}: {bad} of {rounds} stuck")
