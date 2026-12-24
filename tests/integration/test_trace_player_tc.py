"""What the player's ten changes a second do to the packets already in the queue.

A container without a network plays a schedule on a dummy interface while a
sender numbers its packets. They are captured after the queue, so each packet is
either received, counted as dropped, or it was lost by the change itself and
shows up as ``vanished``. netem's count includes the drops of the queue behind it.

Lateness is printed and not judged here: how late a step is applied depends on
how busy the machine is.
"""

from __future__ import annotations

import json
import math
import os
import subprocess
from pathlib import Path

import pytest

REPO_ROOT = Path(__file__).resolve().parents[2]
PLAYER = REPO_ROOT / "docker" / "trace_player"
STEPS = 200

# Runs in the container, with nothing but the standard library.
PROBE = r"""
import json, select, socket, struct, subprocess, sys, threading, time

# Linux constants that Python's socket module doesn't have.
SO_SNDBUFFORCE, SO_RCVBUFFORCE, SOL_PACKET, PACKET_STATISTICS = 32, 33, 263, 6

job = json.load(open("/w/job.json"))
SIZE, FRAME = job["size"], job["size"] + 42
def sh(*argv):
    return subprocess.run(argv, check=True, capture_output=True, text=True).stdout
# No IPv6, or the interface sends packets of its own into the counters.
for argv in (
    "ip link add d0 type dummy", "ip link set d0 addrgenmode none",
    "ip addr add 10.9.0.1/24 dev d0", "ip link set d0 up",
    "ip neigh add 10.9.0.2 lladdr 02:00:00:00:00:02 dev d0",
):
    sh(*argv.split())

tap = socket.socket(socket.AF_PACKET, socket.SOCK_RAW, socket.htons(3))
tap.setsockopt(socket.SOL_SOCKET, SO_RCVBUFFORCE, 1 << 24)
tap.bind(("d0", 0))
arrived, quiet = [], threading.Event()
def capture():
    while not quiet.is_set():
        if select.select([tap], [], [], 0.05)[0]:
            frame = tap.recv(2048)
            if len(frame) == FRAME and frame[23] == 17:
                arrived.append(struct.unpack("!I", frame[42:46])[0])
listener = threading.Thread(target=capture); listener.start()

zero = time.time_ns() + 1_500_000_000
json.dump({"t_zero_ns": zero}, open("/tmp/start.json", "w"))
player = subprocess.Popen([sys.executable, "/player/rl_trace_player.py", "/w/schedule.jsonl",
    "--start-file", "/tmp/start.json", "--log", "/tmp/log", "--interface", "d0"],
    stderr=subprocess.PIPE, text=True)
time.sleep(max(0, (zero - time.time_ns()) / 1e9))

out = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
out.setsockopt(socket.SOL_SOCKET, SO_SNDBUFFORCE, 1 << 24)
total = round(job["seconds"] * job["per_second"])
began = time.monotonic()
for number in range(total):
    wait = began + number / job["per_second"] - time.monotonic()
    if wait > 0:
        time.sleep(wait)
    out.sendto(struct.pack("!I", number) + b"x" * (SIZE - 4), ("10.9.0.2", 9))
sending_s = time.monotonic() - began

def counters():
    return {q["kind"]: q for q in json.loads(sh("tc", "-s", "-j", "qdisc", "show", "dev", "d0"))}
deadline = time.monotonic() + 20
while counters()["netem"]["qlen"] and time.monotonic() < deadline:
    time.sleep(0.1)
time.sleep(0.3)
shown = counters()
player.terminate()
errors = player.communicate(timeout=20)[1]
quiet.set(); listener.join()
*lines, summary = [json.loads(line) for line in open("/tmp/log")]
_, missed = struct.unpack("II", tap.getsockopt(SOL_PACKET, PACKET_STATISTICS, 8))
print(json.dumps({
    "sent": total, "sending_s": sending_s, "received": len(arrived), "distinct": len(set(arrived)),
    "drops": shown["netem"]["drops"], "queue_drops": shown["bfifo"]["drops"],
    "left": shown["netem"]["qlen"], "capture_missed": missed,
    "out_of_order": sum(b < a for a, b in zip(arrived, arrived[1:])),
    "kinds": sorted(shown), "exit": player.returncode, "errors": errors, "summary": summary,
}))
"""


def schedule(kind: str) -> list[dict]:
    """20 s in steps of 100 ms; the delay stays the same unless ``kind`` says so."""
    steps = []
    for number in range(STEPS):
        step = {"t_ms": number * 100, "delay_ms": 100, "loss_pct": 0, "rate_kbit": 1000}
        if kind != "steady":
            step["rate_kbit"] = round(2100 + 1900 * math.sin(number / 4))
        if kind == "loss":
            step["loss_pct"] = 100 if 100 <= number < 120 else 10 * (number % 3)
        if kind == "delay":
            step["delay_ms"] = 50 + 50 * (number % 2)
        steps.append(step)
    return steps


def play(folder: Path, kind: str, *, per_second: int, size: int) -> dict:
    image = os.environ.get("RL_IMAGE", "rover-link:dev")
    job = {"per_second": per_second, "size": size, "seconds": STEPS / 10}
    (folder / "job.json").write_text(json.dumps(job))
    (folder / "probe.py").write_text(PROBE)
    lines = (json.dumps(step) + "\n" for step in schedule(kind))
    (folder / "schedule.jsonl").write_text("".join(lines))
    command = ["docker", "run", "--rm", "--network", "none", "--cap-add", "NET_ADMIN"]
    command += ["-v", f"{folder}:/w:ro", "-v", f"{PLAYER}:/player:ro"]
    command += ["--entrypoint", "python3", image, "-I", "/w/probe.py"]
    result = subprocess.run(command, capture_output=True, text=True, timeout=180)
    assert result.returncode == 0, result.stderr
    seen = json.loads(result.stdout)
    seen["vanished"] = seen["sent"] - seen["received"] - seen["drops"] - seen["left"]
    print(f"\n{kind}, {per_second} packets/s of {size} bytes: {json.dumps(seen)}")

    # Without these the counters say nothing.
    assert seen["kinds"] == ["bfifo", "htb", "netem"]
    assert (seen["capture_missed"], seen["left"], seen["errors"]) == (0, 0, "")
    assert seen["received"] == seen["distinct"]
    # Slower sending would mean fewer packets in the queue at a change.
    assert seen["sending_s"] < STEPS / 10 * 1.1
    summary = seen["summary"]
    assert (summary["steps_applied"], summary["failed"], seen["exit"]) == (STEPS, 0, 0)
    return seen


@pytest.mark.docker
@pytest.mark.parametrize("kind", ["steady", "rate"])
def test_changing_the_rate_loses_and_reorders_nothing(tmp_path, kind):
    # 114 kbit/s on a link of at least 200: some ten packets wait at every change,
    # and none may be dropped. The link that never changes is the comparison.
    seen = play(tmp_path, kind, per_second=100, size=100)
    assert (seen["vanished"], seen["out_of_order"]) == (0, 0)
    assert seen["drops"] == 0


@pytest.mark.docker
def test_a_full_queue_drops_only_what_it_counts(tmp_path):
    # 2.5 Mbit/s: the queue is full at the low rates and is made smaller while full.
    seen = play(tmp_path, "rate", per_second=250, size=1200)
    assert (seen["vanished"], seen["out_of_order"]) == (0, 0)
    assert seen["drops"] == seen["queue_drops"] > 0


@pytest.mark.docker
def test_loss_that_changes_hits_only_new_packets(tmp_path):
    seen = play(tmp_path, "loss", per_second=100, size=100)
    assert (seen["vanished"], seen["out_of_order"], seen["queue_drops"]) == (0, 0, 0)
    # Ten packets a step. The margin is five times the spread of the random part,
    # and 100 ms of late steps at both ends of the outage.
    shares = [step["loss_pct"] / 100 for step in schedule("loss")]
    expected = sum(10 * share for share in shares)
    spread = math.sqrt(sum(10 * share * (1 - share) for share in shares))
    assert abs(seen["drops"] - expected) < 5 * spread + 20


@pytest.mark.docker
def test_a_shorter_delay_lets_new_packets_overtake(tmp_path):
    """A limit of netem: it sends by due time, so 50 ms less delay is an overtaking.

    No schedule made by the harness changes the delay. This also shows that the
    capture would have seen a changed order in the tests above.
    """
    seen = play(tmp_path, "delay", per_second=100, size=100)
    assert (seen["vanished"], seen["drops"]) == (0, 0)
    assert seen["out_of_order"] > 0
