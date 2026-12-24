"""Each radio's health on a running stack with two radios.

The verdicts are judged by the time stamps in ``radio_health.jsonl``, against a
stamp taken inside the container right after ``tc``. How fast this test polls
does not matter.
"""

from __future__ import annotations

import json
import os
import random
import time
import uuid
from pathlib import Path

import pytest
from rover_link_harness.compose import Compose

pytestmark = pytest.mark.docker

REPO_ROOT = Path(__file__).resolve().parents[2]
# 600 ms without an answer, a report every 200 ms, and the way back.
DOWN_WITHIN_S = 1.0
# Three answers in a row, 100 ms apart, and the next report.
UP_WITHIN_S = 2.0
OUTAGE_S = 5.0
# The router gives up a silent link after 60 s.
LINK_DROPPED_S = 85.0


class DualStack:
    def __init__(self, stack: Compose, run_dir: Path) -> None:
        self.stack = stack
        self.log = run_dir / "rover" / "radio_health.jsonl"

    def health(self, radio: str, since_ns: int = 0) -> list[dict]:
        rows = []
        for line in self.log.read_text().splitlines() if self.log.is_file() else []:
            try:
                row = json.loads(line)
            except json.JSONDecodeError:
                continue  # the line being written
            if row["radio"] == radio and row["t_ns"] >= since_ns:
                rows.append(row)
        return rows

    def wait_for(self, radio: str, up: bool, since_ns: int, timeout_s: float) -> int:
        """The time stamp of the first report since ``since_ns`` with this verdict."""
        deadline = time.monotonic() + timeout_s
        while True:
            rows = self.health(radio, since_ns)
            found = next((row["t_ns"] for row in rows if row["up"] is up), None)
            if found is not None:
                return found
            assert time.monotonic() < deadline, (
                f"{radio} did not turn {'up' if up else 'down'} in {timeout_s:.0f} s: {rows[-3:]}"
            )
            time.sleep(0.2)

    def tc(self, *argv: str, side: str = "rover") -> int:
        """Run tc and return the container's time right after it."""
        done = self.stack.exec_in(side, ["sh", "-c", f"tc {' '.join(argv)} && date +%s%N"])
        assert done.returncode == 0, done.stderr
        return int(done.stdout.split()[-1])


@pytest.fixture(scope="module")
def dual():
    run_name = f"it-radiohealth-{uuid.uuid4().hex[:8]}"
    run_dir = REPO_ROOT / "runs" / run_name
    run_dir.mkdir(parents=True)
    env = dict(os.environ)
    env.update(
        COMPOSE_PROJECT_NAME=f"rl-it-radiohealth-{random.randrange(0, 1 << 32):08x}",
        RL_RUN_DIR=f"/runs/{run_name}",
        RL_RERUN_MODE="off",
    )
    stack = Compose(repo_root=REPO_ROOT, env=env)
    try:
        # Starts only if the profile's budget and link settings load, and
        # returns once every topic both sides wait for has arrived.
        stack.up(profile="tuned-dual", run_dir=env["RL_RUN_DIR"])
        yield DualStack(stack, run_dir)
    finally:
        stack.down()


def test_a_blackout_takes_down_only_its_radio(dual):
    for radio in ("radio900", "radio24"):
        dual.wait_for(radio, up=True, since_ns=0, timeout_s=30.0)
    interface = dual.stack.radio_interfaces("rover")["radio24"]

    dark_ns = dual.tc("qdisc", "add", "dev", interface, "root", "netem", "loss", "100%")
    down_ns = dual.wait_for("radio24", up=False, since_ns=dark_ns, timeout_s=15.0)
    assert (down_ns - dark_ns) / 1e9 <= DOWN_WITHIN_S

    time.sleep(OUTAGE_S)
    light_ns = dual.tc("qdisc", "del", "dev", interface, "root")
    outage = dual.health("radio24", since_ns=down_ns)
    assert not any(row["up"] for row in outage if row["t_ns"] < light_ns)
    up_ns = dual.wait_for("radio24", up=True, since_ns=light_ns, timeout_s=15.0)
    assert (up_ns - light_ns) / 1e9 <= UP_WITHIN_S

    control = [row for row in dual.health("radio900", since_ns=dark_ns) if row["t_ns"] <= up_ns]
    assert len(control) > 20
    assert all(row["up"] for row in control), "the outage reached the control radio"


def test_a_radio_without_a_link_stays_down(dual):
    """After 60 s the router drops the dead link and uses the other radio.

    The probes of the dead radio are then answered again, which must not count.
    This is the last test in the file: the link may not come back afterwards.
    """
    dual.wait_for("radio24", up=True, since_ns=time.time_ns(), timeout_s=30.0)
    interfaces = {side: dual.stack.radio_interfaces(side)["radio24"] for side in ("rover", "base")}
    for side, interface in interfaces.items():
        dark_ns = dual.tc(
            "qdisc", "add", "dev", interface, "root", "netem", "loss", "100%", side=side
        )
    dual.wait_for("radio24", up=False, since_ns=dark_ns, timeout_s=15.0)
    time.sleep(LINK_DROPPED_S)
    rows = dual.health("radio24", since_ns=dark_ns + int(DOWN_WITHIN_S * 1e9))
    assert (rows[-1]["t_ns"] - dark_ns) / 1e9 > LINK_DROPPED_S - 5.0
    wrong = [round((row["t_ns"] - dark_ns) / 1e9, 1) for row in rows if row["up"]]
    assert not wrong, f"radio24 read as up without a link, {wrong[:5]} s into the outage"
    control = dual.health("radio900", since_ns=dark_ns)
    assert all(row["up"] for row in control[-20:])
