"""What a dead radio24 looks like after Zenoh has dropped its link."""

from __future__ import annotations

import json
import time

import pytest
from test_radio_health import dual  # noqa: F401

pytestmark = pytest.mark.docker


def _counters(stack, names):
    row = []
    for side in ("rover", "base"):
        for radio, interface in sorted(names[side].items()):
            for way in ("rx", "tx"):
                path = f"/sys/class/net/{interface}/statistics/{way}_bytes"
                row.append((side, radio, way, int(stack.exec_in(side, ["cat", path]).stdout)))
    return row


@pytest.mark.parametrize("dark_s", [20, 95])
def test_radio24_goes_and_comes_back(dual, dark_s):  # noqa: F811
    for radio in ("radio900", "radio24"):
        dual.wait_for(radio, up=True, since_ns=0, timeout_s=30.0)
    names = {side: dual.stack.radio_interfaces(side) for side in ("rover", "base")}
    print("INTERFACES", names)
    start = time.time_ns()

    def watch(seconds, label):
        before, t0 = _counters(dual.stack, names), time.monotonic()
        end = t0 + seconds
        while time.monotonic() < end:
            time.sleep(5)
            now, t1 = _counters(dual.stack, names), time.monotonic()
            rates = [
                f"{side}/{radio}/{way}={(new - old) * 8 / 1000 / (t1 - t0):.0f}"
                for (side, radio, way, new), (_, _, _, old) in zip(now, before, strict=True)
            ]
            last = {r: (dual.health(r) or [None])[-1] for r in ("radio24", "radio900")}
            health = {
                r: (h["up"], round(h["rtt_ms"], 1), round(h["loss_pct"])) for r, h in last.items()
            }
            print(f"{label} {(time.time_ns() - start) / 1e9:5.0f}s", health, *rates, flush=True)
            before, t0 = now, t1

    watch(15, "clean")
    for side in ("rover", "base"):
        done = dual.stack.exec_in(
            side,
            ["tc", "qdisc", "add", "dev", names[side]["radio24"], "root", "netem", "loss", "100%"],
        )
        assert done.returncode == 0, done.stderr
    watch(dark_s, "dark")
    for side in ("rover", "base"):
        dual.stack.exec_in(side, ["tc", "qdisc", "del", "dev", names[side]["radio24"], "root"])
    lit = (time.time_ns() - start) / 1e9
    watch(60, "light")
    mode = dual.log.parent / "video_mode.jsonl"
    print("MODES", mode.read_text() if mode.is_file() else None)
    rows = [r for r in dual.health("radio24") if r["t_ns"] > start]
    changes = [
        (round((b["t_ns"] - start) / 1e9, 1), b["up"])
        for a, b in zip(rows, rows[1:], strict=False)
        if a["up"] is not b["up"]
    ]
    print("CHANGES radio24", changes, "cut ended", round(lit, 1))
    modes = [json.loads(line) for line in mode.read_text().splitlines()]
    print("MODES AT", [(round((m["t_ns"] - start) / 1e9, 1), m["mode"]) for m in modes])
    assert modes[-1]["mode"] == "full"
