"""Trace player behaviour with a fake tc and a fake clock.

The player is a single file that runs inside a container, so it is loaded by
path here. ``FakeTc`` follows the parts of iproute2 6.1.0 the player relies
on: ``change`` keeps an omitted rate but resets an omitted limit, and the JSON
output uses seconds, bytes per second and fractions. Two tests at the end run
the real script against stub commands.
"""

from __future__ import annotations

import ast
import importlib.util
import io
import json
import os
import re
import signal
import subprocess
import sys
import time
from pathlib import Path

import numpy as np
import pytest
from rover_link_harness.impair.netem import default_limit

SCRIPT = Path(__file__).resolve().parents[2] / "docker" / "trace_player" / "rl_trace_player.py"
MS = 1_000_000
T_ZERO = 1_790_000_000_000_000_000
GE = {"p": 0.01, "r": 0.1, "h": 0.3, "k": 0.999}


def _load():
    spec = importlib.util.spec_from_file_location("rl_trace_player", SCRIPT)
    module = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = module
    spec.loader.exec_module(module)
    return module


rl_trace_player = _load()


def entry(t_ms, delay_ms=50, rate_kbit=1000, **loss):
    return {"t_ms": t_ms, "delay_ms": delay_ms, "rate_kbit": rate_kbit, **(loss or {"loss_pct": 1})}


class FakeClock:
    """Wall clock that moves only when the player sleeps or a command runs."""

    def __init__(self, now_ns: int) -> None:
        self.now = now_ns
        self.sleeps: list[float] = []
        self.stop_at: int | None = None
        self.on_stop = None

    def now_ns(self) -> int:
        return self.now

    def sleep(self, seconds: float) -> None:
        self.sleeps.append(seconds)
        assert len(self.sleeps) < 200_000, "the player never stopped"
        self.advance(round(seconds * 1e9))

    def advance(self, ns: int) -> None:
        self.now += ns
        if self.stop_at is not None and self.now >= self.stop_at:
            self.on_stop()


def _tc_percent(text: str) -> float:
    return float(text.removesuffix("%")) / 100


def _class_rate(kbit: int) -> str:
    """The way tc prints it: the largest unit that loses nothing."""
    for unit in ("Kbit", "Mbit", "Gbit"):
        if kbit % 1000 or unit == "Gbit":
            return f"{kbit}{unit}"
        kbit //= 1000
    raise AssertionError


class FakeTc:
    """Stands in for tc, ip and getent, keeping one interface's qdiscs.

    ``options`` are netem's, plus ``rate`` (kbit/s, of the htb class) and ``queue``
    (bytes, of the bfifo below it). ``changes`` counts the changes of netem.
    """

    def __init__(self, clock: FakeClock) -> None:
        self.clock = clock
        self.calls: list[tuple[int, list[str]]] = []
        self.options: dict | None = None
        self.change_cost_ms: list[float] = []
        self.show_cost_ms = 0.0
        self.fail_changes: set[int] = set()
        self.fail_add = False
        self.fail_below: str | None = None
        self.on_change = None
        self.corrupt = None
        self.changes = 0

    def verbs(self) -> list[str]:
        return [call[2] if call[1] == "qdisc" else call[0] for _, call in self.calls]

    def commands(self, verb: str, kind: str = "netem") -> list[list[str]]:
        return [c for _, c in self.calls if c[0] == "tc" and verb in c and kind in c]

    def __call__(self, argv):
        argv = list(argv)
        self.calls.append((self.clock.now, argv))
        if argv[0] == "getent":
            assert argv == ["getent", "hosts", "base"]
            return self._done(argv, "172.24.0.2      base\n")
        if argv[0] == "ip":
            assert argv == ["ip", "-o", "route", "get", "172.24.0.2"]
            return self._done(argv, "172.24.0.2 dev eth1 src 172.24.0.3 uid 0 \n    cache\n")
        if argv[:2] == ["tc", "-j"]:
            assert argv == ["tc", "-j", "qdisc", "show", "dev", "eth1"]
            self.clock.advance(round(self.show_cost_ms * MS))
            return self._done(argv, self._show())
        if argv == ["tc", "class", "show", "dev", "eth1"]:
            self.clock.advance(round(self.show_cost_ms * MS))
            return self._done(argv, self._show_classes())
        assert argv[3:5] == ["dev", "eth1"]
        if argv[5:] == ["root"]:
            assert argv[1:3] == ["qdisc", "del"]
            return self._del(argv)
        if argv[5:9] == ["root", "handle", "1:", "netem"]:
            assert argv[1] == "qdisc"
            return getattr(self, f"_{argv[2]}")(argv)
        return self._below(argv)

    def _below(self, argv):
        """The shaper, its class and the queue: each needs the one above it."""
        kind, verb, words = argv[1], argv[2], " ".join(argv[5:])
        exists = self.options is not None
        if (kind, verb, words) == ("qdisc", "add", "parent 1:1 handle 10: htb default 1"):
            key, value = "htb", True
        elif kind == "class":
            found = re.fullmatch(
                r"parent 10: classid 10:1 htb rate (\d+)kbit burst 1600 cburst 1600", words
            )
            exists = exists and "htb" in self.options
            key, value = "rate", int(found[1])
        else:
            found = re.fullmatch(r"parent 10:1 handle 20: bfifo limit (\d+)", words)
            exists = exists and "rate" in self.options
            key, value = "queue", int(found[1])
        if not exists or (verb == "change" and key not in self.options):
            return self._done(argv, code=2, stderr="Error: Failed to find specified qdisc.\n")
        if key == self.fail_below:
            return self._done(argv, code=2, stderr="Error: Specified qdisc kind is unknown.\n")
        self.options[key] = value
        return self._done(argv)

    def _done(self, argv, stdout="", code=0, stderr=""):
        return subprocess.CompletedProcess(argv, code, stdout=stdout, stderr=stderr)

    def _del(self, argv):
        if self.options is None:
            return self._done(
                argv, code=2, stderr="Error: Cannot delete qdisc with handle of zero.\n"
            )
        self.options = None
        return self._done(argv)

    def _add(self, argv):
        if self.fail_add:
            return self._done(argv, code=2, stderr="RTNETLINK answers: Operation not permitted\n")
        self.options = {}
        self._set(argv)
        return self._done(argv)

    def _change(self, argv):
        index = self.changes
        self.changes += 1
        if index < len(self.change_cost_ms):
            self.clock.advance(round(self.change_cost_ms[index] * MS))
        if self.on_change:
            self.on_change(index)
        if index in self.fail_changes:
            return self._done(argv, code=2, stderr="RTNETLINK answers:\n Invalid argument\n")
        if self.options is None:
            return self._done(argv, code=2, stderr="RTNETLINK answers: No such file or directory\n")
        self._set(argv)
        return self._done(argv)

    def _set(self, argv):
        words = argv[9:]
        options = {"limit": 1000, "delay": {"delay": 0, "jitter": 0, "correlation": 0}}
        options |= {k: v for k, v in self.options.items() if k in ("htb", "rate", "queue")}
        while words:
            clause = words.pop(0)
            if clause == "delay":
                options["delay"]["delay"] = float(words.pop(0).removesuffix("ms")) / 1000
            elif clause == "limit":
                options["limit"] = int(words.pop(0))
            elif clause == "loss" and words[0] == "gemodel":
                values = [_tc_percent(word) for word in words[1:5]]
                words = words[5:]
                options["loss-gemodel"] = dict(zip(("p", "r", "1-h", "1-k"), values, strict=True))
            elif clause == "loss":
                fraction = _tc_percent(words.pop(0))
                if fraction:
                    options["loss-random"] = {"loss": fraction, "correlation": 0}
            else:
                raise AssertionError(f"unexpected clause {clause}")
        self.options = options

    def _show(self):
        if self.options is None:
            return '[{"kind":"noqueue","handle":"0:","root":true,"refcnt":2,"options":{}}]'
        shown = self._shown()
        kinds = [("netem", {k: v for k, v in shown.items() if k not in ("htb", "rate", "queue")})]
        kinds += [("htb", {"default": "0x1"})] if "htb" in shown else []
        kinds += [("bfifo", {"limit": shown["queue"]})] if "queue" in shown else []
        return json.dumps([{"kind": kind, "options": options} for kind, options in kinds])

    def _shown(self) -> dict:
        shown = json.loads(json.dumps(self.options))
        if self.corrupt:
            self.corrupt(shown)
        return shown

    def _show_classes(self) -> str:
        shown = self._shown() if self.options is not None else {}
        lines = ["class netem 1:1 parent 1: leaf 10: "] if shown else []
        if "rate" in shown:
            rate = _class_rate(shown["rate"])
            lines.append(
                f"class htb 10:1 root leaf 20: prio 0 rate {rate} ceil {rate} "
                "burst 1600b cburst 1600b "
            )
        return "".join(line + "\n" for line in lines)


class Rig:
    """One player wired to the fakes, started ``lead_ms`` before step 0."""

    def __init__(self, tmp_path: Path, entries, *, lead_ms: float = 1000, start=True, **target):
        schedule = tmp_path / "schedule.jsonl"
        schedule.write_text("".join(json.dumps(e) + "\n" for e in entries))
        self.start_file = tmp_path / "start.json"
        if start:
            self.start_file.write_text(json.dumps({"t_zero_ns": T_ZERO}))
        self.clock = FakeClock(T_ZERO - round(lead_ms * MS))
        self.tc = FakeTc(self.clock)
        self.log = io.StringIO()
        self.player = rl_trace_player.Player(
            rl_trace_player.load_schedule(schedule),
            start_file=self.start_file,
            run=self.tc,
            clock=self.clock,
            **(target or {"interface": "eth1"}),
        )
        self.clock.on_stop = self.player.stop
        self.stop_after(entries[-1]["t_ms"] + 5000)

    def stop_after(self, t_ms: float) -> None:
        self.clock.stop_at = T_ZERO + round(t_ms * MS)

    def play(self) -> int:
        return self.player.run(self.log)

    def lines(self) -> list[dict]:
        text = self.log.getvalue()
        assert text.endswith("\n")
        return [json.loads(line) for line in text.splitlines()]

    @property
    def steps(self) -> list[dict]:
        return self.lines()[:-1]

    @property
    def summary(self) -> dict:
        last = self.lines()[-1]
        assert last["summary"] is True
        return last


# --- timing and validity ---------------------------------------------------


def test_player_timing(tmp_path):
    delays = [1.5, 12.0, 0.25, 80.0, 3.0]
    rig = Rig(tmp_path, [entry(i * 200) for i in range(5)])
    rig.tc.change_cost_ms = delays
    rig.tc.show_cost_ms = 7
    assert rig.play() == 0

    assert [s["late_ms"] for s in rig.steps] == delays
    assert [s["due_ns"] for s in rig.steps] == [T_ZERO + i * 200 * MS for i in range(5)]
    assert [s["applied_ns"] - s["due_ns"] for s in rig.steps] == [round(d * MS) for d in delays]
    assert rig.summary == {
        "summary": True,
        "steps_total": 5,
        "steps_applied": 5,
        "late_over_50ms": 1,
        "overdue": 0,
        "late_p95_ms": pytest.approx(np.percentile(delays, 95)),
        "failed": 0,
        "player_ok": False,
    }


@pytest.mark.parametrize(
    ("steps", "late", "late_ms", "over", "valid"),
    [
        (100, 2, 51, 2, True),  # exactly 2 %
        (100, 3, 51, 3, False),
        (99, 2, 51, 2, False),  # just above 2 %
        (10, 10, 50, 0, True),  # exactly 50 ms is not over
        (10, 1, 50.000001, 1, False),
    ],
)
def test_validity_limits(tmp_path, steps, late, late_ms, over, valid):
    rig = Rig(tmp_path, [entry(i * 200) for i in range(steps)])
    rig.tc.change_cost_ms = [late_ms] * late
    rig.play()
    assert rig.summary["steps_applied"] == steps
    assert rig.summary["late_over_50ms"] == over
    assert rig.summary["player_ok"] is valid


@pytest.mark.parametrize("count", [1, 2, 7, 20])
def test_percentile_matches_numpy(count):
    values = [float((i * 37) % 23) for i in range(count)]
    assert rl_trace_player.percentile(values, 95) == pytest.approx(np.percentile(values, 95))


def test_sleeps_are_short_and_follow_a_clock_step(tmp_path):
    rig = Rig(tmp_path, [entry(0), entry(10_000)])
    sleep = rig.clock.sleep

    def jumping_sleep(seconds):
        sleep(seconds)
        if len(rig.clock.sleeps) == 100:
            rig.clock.advance(4000 * MS)

    rig.clock.sleep = jumping_sleep
    rig.play()
    assert max(rig.clock.sleeps) <= 0.05
    assert [s["late_ms"] for s in rig.steps] == [0, 0]


# --- what is sent ----------------------------------------------------------


def test_every_step_sends_what_differs(tmp_path):
    entries = [
        entry(0, 50, 1000, loss_pct=1.5),
        entry(100, 20.5, 8000, ge_params=GE),
        entry(200, 0, 250, loss_pct=0),
    ]
    rig = Rig(tmp_path, entries)
    rig.play()
    netem = "tc qdisc change dev eth1 root handle 1: netem"
    shaper = "tc class change dev eth1 parent 10: classid 10:1 htb"
    queue = "tc qdisc change dev eth1 parent 10:1 handle 20: bfifo"
    assert [" ".join(call) for _, call in rig.tc.calls if "change" in call] == [
        f"{netem} delay 50ms loss 1.5% limit 10000",
        f"{netem} delay 20.5ms loss gemodel 1% 10% 70% 0.1% limit 10000",
        f"{shaper} rate 8000kbit burst 1600 cburst 1600",
        f"{queue} limit 101438",
        f"{netem} delay 0ms loss 0% limit 10000",
        f"{shaper} rate 250kbit burst 1600 cburst 1600",
        f"{queue} limit 15140",
    ]
    assert rig.summary["player_ok"] is True


def test_an_outage_is_sent_as_total_loss(tmp_path):
    rig = Rig(tmp_path, [entry(0, loss_pct=100), entry(100, loss_pct=99.9)])
    rig.play()
    sent = [c[c.index("loss") + 1] for c in rig.tc.commands("add") + rig.tc.commands("change")]
    assert sent == ["100%", "100%", "99.9%"]


def test_rate_unit_is_only_ever_kbit(tmp_path):
    rig = Rig(tmp_path, [entry(i * 100, rate_kbit=r) for i, r in enumerate((1, 999, 50_000))])
    rig.play()
    calls = rig.tc.commands("add", "class") + rig.tc.commands("change", "class")
    rates = [c[c.index("rate") + 1] for c in calls]
    assert rates == ["1kbit", "999kbit", "50000kbit"]


def test_ge_is_sent_as_percentages(tmp_path):
    tiny = {"p": 0.00001, "r": 1, "h": 0, "k": 1}
    rig = Rig(tmp_path, [entry(0, ge_params=GE), entry(100, ge_params=tiny)])
    rig.play()
    calls = rig.tc.commands("add") + rig.tc.commands("change")
    sent = [c[c.index("gemodel") + 1 :][:4] for c in calls]
    assert sent == [["1%", "10%", "70%", "0.1%"], ["0.001%", "100%", "100%", "0%"]]


def test_unchanged_bursty_loss_is_not_sent_again(tmp_path):
    """Each change ends the burst, so repeating one makes the link better than asked."""
    same = [entry(100 * n, ge_params=GE) for n in range(4)]
    slower = entry(400, 66, ge_params=GE)
    rig = Rig(tmp_path, [*same, slower, {**slower, "t_ms": 500}])
    assert rig.play() == 0
    assert [at for at, call in rig.tc.calls if "change" in call] == [T_ZERO + 400 * MS]
    # The steps are still read back, counted and judged like any other.
    assert len(rig.steps) == rig.summary["steps_applied"] == 6
    assert all(step["ok"] and step["applied"] for step in rig.steps)
    assert rig.summary["player_ok"]


def test_a_new_rate_does_not_end_a_burst(tmp_path):
    rig = Rig(tmp_path, [entry(0, 50, 1000, ge_params=GE), entry(100, 50, 2000, ge_params=GE)])
    assert rig.play() == 0
    assert rig.tc.commands("change") == []
    assert [step["applied"]["rate_kbit"] for step in rig.steps] == [1000, 2000]


def test_plain_loss_is_sent_at_every_step(tmp_path):
    rig = Rig(tmp_path, [entry(0), entry(100), entry(200)])
    rig.play()
    assert len(rig.tc.commands("change")) == 3


def test_bursty_loss_is_sent_again_after_a_failure(tmp_path):
    same = [entry(100 * n, ge_params=GE) for n in range(4)]
    rig = Rig(tmp_path, [entry(0), *same[1:]])
    rig.tc.fail_changes = {1}
    assert rig.play() == 1
    assert len(rig.tc.commands("change")) == 3
    assert [step["ok"] for step in rig.steps] == [True, False, True, True]

    rig = Rig(tmp_path, same[:2])
    rig.tc.fail_add = True
    rig.play()
    assert len(rig.tc.commands("change")) == 2


def test_queue_matches_the_harness():
    """The harness counts full packets, and a full packet is 1514 bytes on the wire."""
    rates = [*range(1, 3000, 7), 1200, 1201, 12_000, 12_001, 50_000, 1_000_000]
    assert [rl_trace_player.queue_bytes(r) for r in rates] == [
        1514 * default_limit(r) for r in rates
    ]


# --- start and warm-up -----------------------------------------------------


def test_warm_up_runs_under_step_zero(tmp_path):
    rig = Rig(tmp_path, [entry(0, 33), entry(100, 66)], lead_ms=2000)
    rig.tc.options = {"rate": {"rate": 1}}
    rig.play()

    assert [" ".join(call) for _, call in rig.tc.calls[:5]] == [
        "tc qdisc del dev eth1 root",
        "tc qdisc add dev eth1 root handle 1: netem delay 33ms loss 1% limit 10000",
        "tc qdisc add dev eth1 parent 1:1 handle 10: htb default 1",
        "tc class add dev eth1 parent 10: classid 10:1 htb rate 1000kbit burst 1600 cburst 1600",
        "tc qdisc add dev eth1 parent 10:1 handle 20: bfifo limit 15140",
    ]
    (added_at, add), (changed_at, change) = rig.tc.calls[1], rig.tc.calls[5]
    assert added_at == T_ZERO - 2000 * MS
    assert changed_at == T_ZERO
    assert change[2] == "change" and add[3:] == change[3:]
    assert "33ms" in add
    assert [s["step"] for s in rig.steps] == [0, 1]


def test_missing_root_qdisc_is_fine(tmp_path):
    rig = Rig(tmp_path, [entry(0)])
    assert rig.tc.options is None
    assert rig.play() == 0
    assert rig.summary["player_ok"] is True


def test_interface_is_looked_up_from_the_peer(tmp_path):
    rig = Rig(tmp_path, [entry(0)], peer="base")
    assert rig.play() == 0
    assert rig.tc.verbs()[:4] == ["getent", "ip", "del", "add"]


def test_unknown_peer_stops_before_any_tc_call(tmp_path, capsys):
    rig = Rig(tmp_path, [entry(0)], peer="base")
    rig.player._run = lambda argv: subprocess.CompletedProcess(argv, 2, stdout="", stderr="")
    assert rig.play() == 1
    assert "base" in capsys.readouterr().err
    assert rig.tc.calls == []
    assert rig.summary["player_ok"] is False


def test_half_written_start_file_is_read_again(tmp_path):
    rig = Rig(tmp_path, [entry(0)], lead_ms=2000, start=False)
    sleep = rig.clock.sleep
    contents = {4: "", 8: '{"t_zero_ns": 17', 12: json.dumps({"t_zero_ns": T_ZERO})}

    def writing_sleep(seconds):
        sleep(seconds)
        text = contents.get(len(rig.clock.sleeps))
        if text is not None:
            assert rig.tc.calls == []
            rig.start_file.write_text(text)

    rig.clock.sleep = writing_sleep
    rig.play()
    assert rig.clock.sleeps[:12] == [0.05] * 12
    assert rig.tc.calls[0][0] == T_ZERO - 1400 * MS
    assert rig.steps[0]["late_ms"] == 0


@pytest.mark.parametrize("content", ["{}", "[]", '{"t_zero_ns": 1.5}', '{"t_zero_ns": true}'])
def test_wrong_start_file_is_an_error(tmp_path, capsys, content):
    rig = Rig(tmp_path, [entry(0)], start=False)
    rig.start_file.write_text(content)
    assert rig.play() == 1
    assert "t_zero_ns" in capsys.readouterr().err
    assert rig.tc.calls == []


# --- late steps ------------------------------------------------------------


def test_late_steps_are_applied_at_once_and_in_order(tmp_path):
    rig = Rig(tmp_path, [entry(i * 100, delay_ms=10 + i) for i in range(6)])
    rig.tc.change_cost_ms = [1, 350, 1, 1]
    seen = []
    rig.tc.on_change = lambda index: seen.append((index, len(rig.clock.sleeps)))
    rig.play()

    assert [s["step"] for s in rig.steps] == list(range(6))
    assert [s["requested"]["delay_ms"] for s in rig.steps] == [10, 11, 12, 13, 14, 15]
    assert [s["late_ms"] for s in rig.steps] == [1, 350, 251, 152, 52, 0]
    slept = dict(seen)
    assert slept[1] == slept[2] == slept[3] == slept[4] < slept[5]


@pytest.mark.parametrize(("change_ms", "read"), [(89, True), (91, False)])
def test_readback_leaves_room_before_the_next_step(tmp_path, change_ms, read):
    rig = Rig(tmp_path, [entry(0), entry(100)])
    rig.tc.change_cost_ms = [change_ms]
    rig.tc.show_cost_ms = 3
    rig.play()
    assert (rig.steps[0]["applied"] is not None) is read
    assert rig.steps[1]["late_ms"] == 0


def test_readback_is_skipped_when_the_next_step_is_due(tmp_path):
    rig = Rig(tmp_path, [entry(i * 100) for i in range(4)])
    rig.tc.change_cost_ms = [1, 120, 1, 1]
    rig.tc.show_cost_ms = 30
    rig.play()
    skipped = rig.steps[1]
    assert (skipped["applied"], skipped["ok"], skipped["error"]) == (None, True, None)
    assert [s["applied"] is None for s in rig.steps] == [False, True, False, False]
    assert [s["late_ms"] for s in rig.steps] == [1, 120, 21, 1]
    assert rig.summary["failed"] == 0


# --- stopping --------------------------------------------------------------


def test_stop_while_waiting_for_the_start_file(tmp_path):
    rig = Rig(tmp_path, [entry(0)], lead_ms=1000, start=False)
    rig.stop_after(-700)
    assert rig.play() == 0
    assert rig.tc.calls == []
    assert rig.lines() == [
        {
            "summary": True,
            "steps_total": 1,
            "steps_applied": 0,
            "late_over_50ms": 0,
            "overdue": 0,
            "late_p95_ms": None,
            "failed": 0,
            "player_ok": False,
        }
    ]


def test_stop_in_the_middle_does_not_count_later_steps(tmp_path):
    rig = Rig(tmp_path, [entry(0), entry(1000), entry(9000)])
    rig.stop_after(1500)
    assert rig.play() == 0
    assert [s["step"] for s in rig.steps] == [0, 1]
    assert (rig.summary["steps_total"], rig.summary["steps_applied"]) == (3, 2)
    assert rig.summary["player_ok"] is True
    assert rig.tc.verbs()[-1] == "del"
    assert rig.tc.options is None
    assert rig.clock.now <= T_ZERO + 1550 * MS


def test_steps_overdue_at_the_stop_count_as_late(tmp_path):
    """A player that was behind must not look punctual because it was stopped."""
    rig = Rig(tmp_path, [entry(i * 100) for i in range(200)])
    rig.tc.change_cost_ms = [0] * 100 + [4960]
    rig.tc.on_change = lambda index: index == 100 and rig.player.stop()
    rig.play()
    # At 14.96 s, steps 101 to 149 are due; all of them by more than 50 ms.
    assert (rig.summary["steps_applied"], rig.summary["overdue"]) == (101, 49)
    assert rig.summary["late_over_50ms"] == 50
    assert rig.summary["player_ok"] is False


def test_a_step_that_just_came_due_at_the_stop_is_not_late(tmp_path):
    rig = Rig(tmp_path, [entry(0), entry(100), entry(200)])
    rig.tc.change_cost_ms = [0, 150]
    rig.tc.on_change = lambda index: index == 1 and rig.player.stop()
    rig.play()
    assert rig.summary["overdue"] == 0


def test_the_late_share_is_of_the_steps_that_came_due(tmp_path):
    rig = Rig(tmp_path, [entry(i * 200) for i in range(400)])
    rig.tc.change_cost_ms = [51] * 3
    rig.stop_after(100 * 200 - 100)
    rig.play()
    assert (rig.summary["steps_applied"], rig.summary["late_over_50ms"]) == (100, 3)
    assert rig.summary["player_ok"] is False


def test_stop_during_a_change_still_logs_that_step(tmp_path):
    rig = Rig(tmp_path, [entry(0), entry(100), entry(200)])
    rig.tc.on_change = lambda index: index == 1 and rig.player.stop()
    assert rig.play() == 0
    assert [s["step"] for s in rig.steps] == [0, 1]
    assert rig.steps[1]["ok"] is True


def test_last_step_is_held_until_stopped(tmp_path):
    rig = Rig(tmp_path, [entry(0), entry(100)])
    rig.stop_after(60_000)
    assert rig.play() == 0
    removed_at, last = rig.tc.calls[-1]
    assert last == ["tc", "qdisc", "del", "dev", "eth1", "root"]
    assert T_ZERO + 60_000 * MS <= removed_at <= T_ZERO + 60_050 * MS


def test_qdisc_is_removed_when_the_log_cannot_be_written(tmp_path):
    rig = Rig(tmp_path, [entry(0)])

    def full(_text):
        raise OSError("No space left on device")

    rig.log.write = full
    with pytest.raises(OSError, match="No space"):
        rig.play()
    assert rig.tc.verbs()[-1] == "del"
    assert rig.tc.options is None


# --- log contents ----------------------------------------------------------


def test_log_uses_schedule_units(tmp_path):
    rig = Rig(tmp_path, [entry(0, 50, 1000, loss_pct=2.5), entry(100, 20.5, 8000, ge_params=GE)])
    rig.play()
    first, second = rig.steps
    assert list(first) == [
        "step",
        "t_ms",
        "due_ns",
        "applied_ns",
        "late_ms",
        "requested",
        "applied",
        "ok",
        "error",
    ]
    assert first["requested"] == {
        "delay_ms": 50,
        "rate_kbit": 1000,
        "loss_pct": 2.5,
        "queue_bytes": 15140,
    }
    assert first["applied"] == first["requested"]
    assert second["requested"] == {
        "delay_ms": 20.5,
        "rate_kbit": 8000,
        "ge_params": GE,
        "queue_bytes": 101438,
    }
    assert second["applied"] == second["requested"]
    assert (second["t_ms"], second["ok"], second["error"]) == (100, True, None)


def test_applied_is_what_tc_says_not_what_was_asked(tmp_path):
    rig = Rig(tmp_path, [entry(0, 50)])
    rig.tc.corrupt = lambda options: options["delay"].update(delay=0.0503)
    rig.play()
    step = rig.steps[0]
    assert (step["requested"]["delay_ms"], step["applied"]["delay_ms"]) == (50, 50.3)


def test_every_line_is_flushed(tmp_path):
    rig = Rig(tmp_path, [entry(0), entry(100)])
    pending = []
    write = rig.log.write
    rig.log.write = lambda text: (pending.append(text), write(text))[1]
    rig.log.flush = pending.clear
    rig.tc.on_change = lambda _index: pending and pytest.fail("unflushed log line")
    rig.play()
    assert pending == []


@pytest.mark.parametrize(
    ("loss", "corrupt", "ok"),
    [
        ({"loss_pct": 5}, lambda o: o["delay"].update(delay=0.0505), True),
        ({"loss_pct": 5}, lambda o: o["delay"].update(delay=0.0507), False),
        ({"loss_pct": 5}, lambda o: o["loss-random"].update(loss=0.0509), True),
        ({"loss_pct": 5}, lambda o: o["loss-random"].update(loss=0.0512), False),
        ({"loss_pct": 5}, lambda o: o.pop("loss-random"), False),
        ({"loss_pct": 5}, lambda o: o.update(rate=1001), False),
        ({"loss_pct": 5}, lambda o: o.pop("queue"), False),
        ({"loss_pct": 5}, lambda o: o.update(queue=15141), False),
        ({"ge_params": GE}, lambda o: o["loss-gemodel"].update(p=0.0109), True),
        ({"ge_params": GE}, lambda o: o["loss-gemodel"].update(p=0.0112), False),
        ({"ge_params": GE}, lambda o: o["loss-gemodel"].update({"1-h": 0.3}), False),
        ({"ge_params": GE}, lambda o: o["loss-gemodel"].update({"1-k": 0.999}), False),
        ({"ge_params": GE}, lambda o: o.pop("loss-gemodel"), False),
    ],
)
def test_readback_tolerances(tmp_path, loss, corrupt, ok):
    rig = Rig(tmp_path, [entry(0, **loss)])
    rig.tc.corrupt = corrupt
    rig.play()
    step = rig.steps[0]
    assert step["ok"] is ok
    assert step["applied"] is not None
    assert (step["error"] is None) is ok
    assert rig.summary["failed"] == (0 if ok else 1)
    assert rig.summary["player_ok"] is ok


# --- failing tc ------------------------------------------------------------


def test_failing_tc_is_logged_and_the_player_carries_on(tmp_path):
    rig = Rig(tmp_path, [entry(i * 100) for i in range(4)])
    rig.tc.fail_changes = {1}
    assert rig.play() == 1
    assert [s["ok"] for s in rig.steps] == [True, False, True, True]
    assert rig.steps[1]["applied"] is None
    assert "RTNETLINK answers: Invalid argument" in rig.steps[1]["error"]
    assert (rig.summary["steps_applied"], rig.summary["failed"]) == (3, 1)
    assert rig.summary["player_ok"] is False


def test_unreadable_readback_is_a_failure(tmp_path):
    rig = Rig(tmp_path, [entry(0), entry(100)])
    rig.tc._show = lambda: "not json"
    assert rig.play() == 1
    assert [(s["ok"], s["applied"]) for s in rig.steps] == [(False, None)] * 2
    assert "readback" in rig.steps[0]["error"]


def test_failed_warm_up_marks_step_zero_failed(tmp_path):
    rig = Rig(tmp_path, [entry(0), entry(100)])
    rig.tc.fail_add = True
    rig.tc.options = None
    assert rig.play() == 1
    assert "Operation not permitted" in rig.steps[0]["error"]
    assert len(rig.steps) == 2
    assert rig.summary["steps_applied"] == 0
    assert rig.summary["player_ok"] is False


@pytest.mark.parametrize("part", ["htb", "rate", "queue"])
def test_a_link_without_its_rate_is_a_failure(tmp_path, part):
    """A kernel without htb, for example: netem alone would be a faster link."""
    rig = Rig(tmp_path, [entry(0), entry(100)])
    rig.tc.fail_below = part
    assert rig.play() == 1
    assert "kind is unknown" in rig.steps[0]["error"]
    assert rig.summary["failed"] == 2
    assert rig.tc.options is None


def test_everything_is_sent_again_after_a_wrong_readback(tmp_path):
    rig = Rig(tmp_path, [entry(0), entry(100), entry(200)])
    rig.tc.corrupt = lambda o: o.update(rate=999) if rig.tc.changes == 1 else None
    assert rig.play() == 1
    assert [step["ok"] for step in rig.steps] == [False, True, True]
    assert len(rig.tc.commands("change", "class")) == 1
    assert len(rig.tc.commands("change", "bfifo")) == 1


@pytest.mark.parametrize(
    ("text", "kbit"),
    [("1Kbit", 1), ("1234Kbit", 1234), ("1Mbit", 1000), ("12Mbit", 12000), ("1Gbit", 1000000)],
)
def test_rates_are_read_the_way_tc_prints_them(text, kbit):
    qdiscs = json.dumps([{"kind": "netem", "options": {}}])
    line = f"class htb 10:1 root leaf 20: prio 0 rate {text} ceil 9Kbit burst 1600b cburst 1600b"
    found = rl_trace_player.parse_readback(qdiscs, f"class netem 1:1 parent 1: leaf 10: \n{line}\n")
    assert found["rate_kbit"] == kbit


def test_a_missing_class_is_not_read_as_a_rate():
    qdiscs = json.dumps([{"kind": "netem", "options": {}}])
    with pytest.raises(ValueError, match="no htb class"):
        rl_trace_player.parse_readback(qdiscs, "class netem 1:1 parent 1: leaf 10: \n")


def test_a_qdisc_whose_add_timed_out_is_removed(tmp_path):
    """tc can be cut off after the kernel has done what it asked for."""
    rig = Rig(tmp_path, [entry(0)])
    add = rig.tc._add
    rig.tc._add = lambda argv: subprocess.CompletedProcess(add(argv).args, 124, "", "no answer")
    assert rig.play() == 1
    assert "no answer" in rig.steps[0]["error"]
    assert rig.tc.options is None


def test_a_qdisc_left_behind_is_a_failure(tmp_path, capsys):
    rig = Rig(tmp_path, [entry(0)])

    def refuse(argv):
        rig.tc._del = lambda argv: subprocess.CompletedProcess(argv, 2, "", "Device is busy")
        return FakeTc._del(rig.tc, argv)

    rig.tc._del = refuse
    assert rig.play() == 1
    assert "qdisc not removed: Device is busy" in capsys.readouterr().err


def test_failing_readback_command_is_a_failure(tmp_path):
    """Even when it printed something that looks right."""
    rig = Rig(tmp_path, [entry(0)])
    done = rig.tc._done

    def failing(argv, stdout="", code=0, stderr=""):
        return done(argv, stdout, 1 if argv[1] == "-j" else code, stderr)

    rig.tc._done = failing
    assert rig.play() == 1
    assert (rig.steps[0]["ok"], rig.steps[0]["applied"]) == (False, None)


def test_a_command_that_hangs_is_a_failed_call(monkeypatch):
    monkeypatch.setattr(rl_trace_player, "COMMAND_TIMEOUT_S", 0.2)
    result = rl_trace_player.run_command(["sleep", "20"])
    assert result.returncode != 0
    assert "no answer in 0.2 s" in result.stderr


def test_missing_command_is_a_failed_call_not_a_crash():
    result = rl_trace_player.run_command(["rl-no-such-command"])
    assert result.returncode != 0
    assert "rl-no-such-command" in result.stderr


# --- bad input -------------------------------------------------------------


@pytest.fixture
def restore_signals():
    saved = {s: signal.getsignal(s) for s in (signal.SIGTERM, signal.SIGINT)}
    yield
    for number, handler in saved.items():
        signal.signal(number, handler)


def _without(key):
    return {k: v for k, v in entry(0).items() if k != key}


@pytest.mark.parametrize(
    "lines",
    [
        [],
        ["not json"],
        ["[]"],
        [_without("t_ms")],
        [_without("delay_ms")],
        [_without("rate_kbit")],
        [_without("loss_pct")],
        [{**entry(0), "ge_params": GE}],
        [{**entry(0), "jitter_ms": 3}],
        [entry(5)],
        [entry(0), entry(0)],
        [entry(0), entry(200), entry(100)],
        [entry(0.0)],
        [entry(True)],
        [entry(0, delay_ms=-1)],
        [entry(0, delay_ms="5")],
        ['{"t_ms": 0, "delay_ms": NaN, "rate_kbit": 5, "loss_pct": 0}'],
        ['{"t_ms": 0, "delay_ms": 1e999, "rate_kbit": 5, "loss_pct": 0}'],
        [entry(0, rate_kbit=0)],
        [entry(0, rate_kbit=1.5)],
        [entry(0, rate_kbit=10**400)],
        [entry(0, delay_ms=10**400)],
        ['{"t_ms": ' + "1" * 5000 + "}"],
        [entry(0, rate_kbit=True)],
        [entry(0, loss_pct=100.1)],
        [entry(0, loss_pct=-0.1)],
        [entry(0, loss_pct=None)],
        [entry(0, ge_params={"p": 0.1, "r": 0.1, "h": 0.1})],
        [entry(0, ge_params={**GE, "x": 0.1})],
        [entry(0, ge_params={**GE, "p": 1.1})],
        [entry(0, ge_params=[0.1, 0.1, 0.1, 0.1])],
        [entry(0), entry(100, rate_kbit=-5)],
    ],
)
def test_bad_schedule_is_rejected_before_any_command(tmp_path, capsys, restore_signals, lines):
    schedule = tmp_path / "schedule.jsonl"
    texts = [line if isinstance(line, str) else json.dumps(line) for line in lines]
    schedule.write_text("".join(text + "\n" for text in texts))
    log = tmp_path / "player_log.jsonl"
    clock = FakeClock(T_ZERO)
    tc = FakeTc(clock)
    argv = [str(schedule), "--start-file", str(tmp_path / "start.json"), "--log", str(log)]
    code = rl_trace_player.main([*argv, "--interface", "eth1"], run=tc, clock=clock)

    assert code != 0
    assert tc.calls == []
    assert not log.exists()
    error = capsys.readouterr().err
    assert len(error.splitlines()) == 1
    assert str(schedule) in error
    if lines:
        assert f"line {len(lines)}" in error


def test_a_stop_while_the_schedule_loads_is_not_lost(tmp_path, monkeypatch, restore_signals):
    schedule = tmp_path / "schedule.jsonl"
    schedule.write_text(json.dumps(entry(0)) + "\n")
    load = rl_trace_player.load_schedule

    def interrupted(path):
        os.kill(os.getpid(), signal.SIGTERM)
        return load(path)

    monkeypatch.setattr(rl_trace_player, "load_schedule", interrupted)
    signal.signal(signal.SIGTERM, signal.SIG_IGN)  # what process 1 in a container has
    clock = FakeClock(T_ZERO)
    argv = [str(schedule), "--start-file", str(tmp_path / "never"), "--log", str(tmp_path / "log")]
    assert rl_trace_player.main([*argv, "--interface", "eth1"], run=pytest.fail, clock=clock) == 0
    assert clock.sleeps == []


def test_missing_schedule_is_one_clear_line(tmp_path, capsys, restore_signals):
    argv = [str(tmp_path / "none.jsonl"), "--start-file", "s", "--log", "l", "--peer", "base"]
    assert rl_trace_player.main(argv, run=pytest.fail, clock=FakeClock(0)) != 0
    assert len(capsys.readouterr().err.splitlines()) == 1


# --- the script itself -----------------------------------------------------


def test_imports_only_the_standard_library():
    names = set()
    for node in ast.walk(ast.parse(SCRIPT.read_text())):
        if isinstance(node, ast.Import):
            names.update(alias.name.split(".")[0] for alias in node.names)
        elif isinstance(node, ast.ImportFrom):
            assert node.level == 0
            names.add(node.module.split(".")[0])
    assert names
    assert names <= sys.stdlib_module_names


def test_help():
    result = subprocess.run(
        [sys.executable, str(SCRIPT), "--help"], capture_output=True, text=True, timeout=20
    )
    assert result.returncode == 0
    for word in ("SCHEDULE", "--start-file", "--log", "--peer", "--interface"):
        assert word in result.stdout


SHOWN = [
    {
        "kind": "netem",
        "root": True,
        "options": {
            "limit": 10_000,
            "delay": {"delay": 0.05, "jitter": 0, "correlation": 0},
            "loss-random": {"loss": 0.01, "correlation": 0},
        },
    },
    {"kind": "htb", "handle": "10:", "parent": "1:1", "options": {"default": "0x1"}},
    {"kind": "bfifo", "handle": "20:", "parent": "10:1", "options": {"limit": 15140}},
]
SHOWN_CLASSES = "class htb 10:1 root leaf 20: prio 0 rate 1Mbit ceil 1Mbit burst 1600b cburst 1600b"


class RealRun:
    """The real script with stub tc, ip and getent first on PATH."""

    def __init__(self, tmp_path: Path) -> None:
        self.calls_file = tmp_path / "calls"
        self.calls_file.touch()
        (tmp_path / "shown.json").write_text(json.dumps(SHOWN))
        stubs = tmp_path / "bin"
        stubs.mkdir()
        scripts = {
            "tc": 'case "$*" in\n'
            f'  "-j "*) cat "{tmp_path}/shown.json" ;;\n'
            f'  *" change "*) sleep 0.3; echo "changed" >> "{self.calls_file}" ;;\n'
            f'  "class show "*) echo "{SHOWN_CLASSES}" ;;\n'
            "esac\n",
            "ip": 'echo "172.24.0.2 dev eth7 src 172.24.0.3 uid 0"\n',
            "getent": 'echo "172.24.0.2      base"\n',
        }
        for name, body in scripts.items():
            stub = stubs / name
            record = f'echo "{name} $*" >> "{self.calls_file}"\n'
            stub.write_text(f"#!/bin/sh\n{record}{body}")
            stub.chmod(0o755)
        self.schedule = tmp_path / "schedule.jsonl"
        self.schedule.write_text(json.dumps(entry(0)) + "\n" + json.dumps(entry(60_000)) + "\n")
        self.start_file = tmp_path / "start.json"
        self.log = tmp_path / "player_log.jsonl"
        options = ["--start-file", self.start_file, "--log", self.log, "--peer", "base"]
        self.process = subprocess.Popen(
            [sys.executable, str(SCRIPT), str(self.schedule), *map(str, options)],
            env={**os.environ, "PATH": f"{stubs}:/usr/bin:/bin"},
            stderr=subprocess.PIPE,
            text=True,
            start_new_session=True,
        )

    def calls(self) -> list[str]:
        return self.calls_file.read_text().splitlines()

    def wait_until(self, condition) -> None:
        deadline = time.monotonic() + 20
        while not condition():
            assert self.process.poll() is None, self.process.stderr.read()
            assert time.monotonic() < deadline, self.calls()
            time.sleep(0.01)

    def finish(self) -> list[dict]:
        _, stderr = self.process.communicate(timeout=20)
        assert (self.process.returncode, stderr) == (0, "")
        text = self.log.read_text()
        assert text.endswith("\n")
        return [json.loads(line) for line in text.splitlines()]


@pytest.fixture
def real_run(tmp_path):
    run = RealRun(tmp_path)
    yield run
    if run.process.poll() is None:
        run.process.kill()
        run.process.wait()
    run.process.stderr.close()


def test_sigterm_while_waiting_for_the_start_file(real_run):
    real_run.wait_until(real_run.log.exists)
    real_run.process.send_signal(signal.SIGTERM)
    lines = real_run.finish()
    assert [line["steps_applied"] for line in lines] == [0]
    assert real_run.calls() == []


def test_interrupt_during_a_running_tc_call(real_run):
    """Ctrl-C reaches the whole process group, and tc must still finish."""
    temporary = real_run.start_file.with_suffix(".tmp")
    temporary.write_text(json.dumps({"t_zero_ns": time.time_ns() + 200 * MS}))
    temporary.rename(real_run.start_file)
    real_run.wait_until(lambda: any(" change " in call for call in real_run.calls()))
    os.killpg(real_run.process.pid, signal.SIGINT)
    step, summary = real_run.finish()

    assert (step["step"], step["ok"], step["error"]) == (0, True, None)
    assert step["late_ms"] >= 300
    assert (summary["steps_total"], summary["steps_applied"]) == (2, 1)
    clauses = "dev eth7 root handle 1: netem delay 50ms loss 1% limit 10000"
    assert real_run.calls() == [
        "getent hosts base",
        "ip -o route get 172.24.0.2",
        "tc qdisc del dev eth7 root",
        f"tc qdisc add {clauses}",
        "tc qdisc add dev eth7 parent 1:1 handle 10: htb default 1",
        "tc class add dev eth7 parent 10: classid 10:1 htb rate 1000kbit burst 1600 cburst 1600",
        "tc qdisc add dev eth7 parent 10:1 handle 20: bfifo limit 15140",
        f"tc qdisc change {clauses}",
        "changed",
        "tc -j qdisc show dev eth7",
        "tc class show dev eth7",
        "tc qdisc del dev eth7 root",
    ]
