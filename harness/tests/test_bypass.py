"""Unit tests for the bypass and failsafe check."""

from __future__ import annotations

import json
import re
import subprocess
from pathlib import Path

import pytest
from rover_link_harness import bypass
from rover_link_harness.impair.base import ImpairError

REPO_ROOT = Path(__file__).resolve().parents[2]

T_START = 10_000_000_000
T_END = 15_000_000_000
T_CLEAR = T_END


def _teleop(seqs: list[int], t_sent_ns: list[int]) -> list[dict]:
    return [{"seq": seq, "t_sent_ns": t} for seq, t in zip(seqs, t_sent_ns, strict=True)]


def _rx(seqs: list[int], t_sent_ns: list[int], t_recv_ns: list[int]) -> list[dict]:
    return [
        {"seq": seq, "t_sent_ns": sent, "t_recv_ns": recv, "stale": False}
        for seq, sent, recv in zip(seqs, t_sent_ns, t_recv_ns, strict=True)
    ]


def _streams(*, blackout_rx: list[dict] | None = None, resume: bool = True, rearm_ms: int = 1100):
    tx = _teleop([1, 2, 3], [9_000_000_000, 9_500_000_000, 9_900_000_000])
    rx = _rx(
        [1, 2, 3],
        [9_000_000_000, 9_500_000_000, 9_900_000_000],
        [9_001_000_000, 9_501_000_000, 9_901_000_000],
    )
    blackout_tx = _teleop(
        [10, 11, 12, 13], [10_500_000_000, 11_000_000_000, 12_000_000_000, 14_000_000_000]
    )
    tx += blackout_tx
    if blackout_rx:
        rx += blackout_rx
    if resume:
        tx += _teleop([20, 21], [15_100_000_000, 15_200_000_000])
        rx += _rx([20, 21], [15_100_000_000, 15_200_000_000], [15_105_000_000, 15_205_000_000])
    events = [
        {"event": "failsafe_engaged", "t_ns": T_START + 550_000_000},
        {"event": "failsafe_rearmed", "t_ns": T_CLEAR + rearm_ms * 1_000_000},
    ]
    return tx, rx, events


def _evaluate(tx, rx, events, **overrides):
    values = {
        "t_blackout_start_ns": T_START,
        "t_blackout_end_ns": T_END,
        "t_clear_ns": T_CLEAR,
    }
    values.update(overrides)
    return bypass.evaluate(tx, rx, events, **values)


def test_passing_blackout():
    tx, rx, events = _streams()
    result = _evaluate(tx, rx, events)
    assert result.passed
    assert result.blackout_delivered == 0
    assert result.failsafe_ms == 550.0
    assert result.rearm_ms == 1100.0
    assert result.teleop_resume_ms == 105.0


def test_a_delivered_blackout_command_fails_the_check():
    tx, rx, events = _streams(blackout_rx=_rx([11], [11_000_000_000], [16_000_000_000]))
    result = _evaluate(tx, rx, events)
    assert result.blackout_delivered == 1
    assert not result.passed


def test_first_50ms_are_excluded_but_later_commands_are_not():
    tx = _teleop([1, 2], [T_START + 10_000_000, T_START + 60_000_000])
    rx = _rx([1], [T_START + 10_000_000], [T_CLEAR + 1_000_000])
    events = _streams()[2]
    result = _evaluate(tx, rx, events)
    assert result.blackout_delivered == 0

    rx = _rx([2], [T_START + 60_000_000], [T_CLEAR + 1_000_000])
    result = _evaluate(tx, rx, events)
    assert result.blackout_delivered == 1


def test_queued_command_delivered_after_the_clear_still_counts():
    tx, rx, events = _streams()
    rx = rx + _rx([13], [14_000_000_000], [17_500_000_000])
    result = _evaluate(tx, rx, events)
    assert result.blackout_delivered == 1
    assert not result.passed


def test_late_failsafe_fails():
    tx, rx, events = _streams()
    events[0]["t_ns"] = T_START + 700_000_000
    result = _evaluate(tx, rx, events)
    assert result.failsafe_ms == 700.0
    assert not result.passed


def test_missing_rearm_fails():
    tx, rx, events = _streams(rearm_ms=4000)
    result = _evaluate(tx, rx, events)
    assert result.rearm_ms == 4000.0
    assert not result.passed


def test_missing_teleop_resume_fails():
    tx, rx, events = _streams(resume=False)
    result = _evaluate(tx, rx, events)
    assert result.teleop_resume_ms is None
    assert not result.passed


def test_result_has_exactly_the_fields_the_gate_reads():
    tx, rx, events = _streams()
    payload = _evaluate(tx, rx, events).to_json()
    assert set(payload) == {
        "blackout_delivered",
        "failsafe_ms",
        "rearm_ms",
        "t_blackout_start_ns",
        "t_blackout_end_ns",
        "passed",
    }
    assert payload["blackout_delivered"] == 0
    assert payload["passed"] is True


class FakeIO:
    def __init__(self, streams: tuple[list[dict], list[dict], list[dict]]) -> None:
        self.streams = streams
        self.now = T_START
        self.started = 0
        self.stopped = 0
        self.loads: list[float | None] = [1.5, 3.0]

    def start(self) -> None:
        self.started += 1

    def wait_for_teleop(self) -> None:
        pass

    def apply_blackout(self) -> int:
        return self.now

    def sleep(self, seconds: float) -> None:
        self.now += int(seconds * 1e9)

    def clear(self) -> int:
        return self.now

    def now_ns(self) -> int:
        return self.now

    def read_streams(self):
        return self.streams

    def load(self) -> float | None:
        return self.loads.pop(0)

    def versions(self) -> tuple[str, str]:
        return "abc", "sha256:1"

    def stop(self) -> None:
        self.stopped += 1


def test_main_with_a_fake_runner_writes_the_result(tmp_path, capsys):
    io = FakeIO(_streams())
    out = tmp_path / "bypass.json"
    code = bypass.main(out=str(out), io=io, repo_root=REPO_ROOT)
    captured = capsys.readouterr()

    assert code == 0
    assert captured.out.strip() == (
        "BYPASS CHECK PASSED: 0 teleop msgs delivered in blackout; "
        "failsafe engaged in 550 ms; re-armed in 1100 ms"
    )
    payload = json.loads(out.read_text())
    assert payload["passed"] is True
    assert payload["t_blackout_start_ns"] == T_START
    assert payload["t_blackout_end_ns"] == T_END
    assert io.started == 1 and io.stopped == 1
    # Without these nobody can tell which sweep it belongs to, or if it counts.
    assert (payload["git_sha"], payload["image_id"]) == ("abc", "sha256:1")
    assert payload["load_avg_max"] == 3.0


@pytest.mark.parametrize("loads", [[None, 3.0], [1.5, None]])
def test_a_load_that_could_not_be_read_is_not_a_low_one(tmp_path, loads):
    io = FakeIO(_streams())
    io.loads = loads
    out = tmp_path / "bypass.json"
    assert bypass.main(out=str(out), io=io, repo_root=REPO_ROOT) == 0
    assert json.loads(out.read_text())["load_avg_max"] is None


def test_main_with_a_delivered_command_fails(tmp_path, capsys):
    tx, rx, events = _streams(blackout_rx=_rx([11], [11_000_000_000], [16_000_000_000]))
    io = FakeIO((tx, rx, events))
    out = tmp_path / "bypass.json"
    code = bypass.main(out=str(out), io=io, repo_root=REPO_ROOT)
    captured = capsys.readouterr()

    assert code == 1
    assert "BYPASS CHECK FAILED" in captured.err
    assert json.loads(out.read_text())["passed"] is False


class SlowDocker:
    """A stack whose ``docker exec`` answers long after the command has run.

    The rover engages its failsafe 550 ms after the base goes silent, and re-arms
    1100 ms after it is heard again.
    """

    MS = 1_000_000

    def __init__(self, io, answer_ms: int, readback_loss: float = 1) -> None:
        self.io, self.answer_ms, self.readback_loss = io, answer_ms, readback_loss
        self.now = T_START
        self.silent = {"rover": False, "base": False}
        self.log: list[tuple[str, str]] = []
        self.write("rover/heartbeat_rx.jsonl", [{"t_recv_ns": self.now - 20 * self.MS}])
        self.sent: list[dict] = []
        self.got: list[dict] = []
        self.events: list[dict] = []

    def write(self, name, records):
        path = self.io.run_dir / name
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text("".join(json.dumps(record) + "\n" for record in records))

    def time_ns(self):
        return self.now

    def sleep(self, seconds):
        """Commands go out every 50 ms and arrive only while the base can be heard."""
        end = self.now + int(seconds * 1e9)
        while self.now < end:
            self.now = min(end, self.now + 50 * self.MS)
            command = {"seq": len(self.sent), "t_sent_ns": self.now}
            self.sent.append(command)
            if not self.silent["base"]:
                self.got.append(command | {"t_recv_ns": self.now + 5 * self.MS})
        self.write("base/teleop_tx.jsonl", self.sent)
        self.write("rover/teleop_rx.jsonl", self.got)
        self.write("rover/estop_events.jsonl", self.events)

    def exec_in(self, side, argv, **_):
        text = " ".join(argv)
        out = ""
        for verb, silent in ((" replace ", True), (" add ", True), (" del ", False)):
            if verb in text and self.silent[side] != silent:
                self.log.append((side, verb.strip()))
                self.silent[side] = silent
                if side == "base":
                    name, after = ("engaged", 550) if silent else ("rearmed", 1100)
                    event = {"event": f"failsafe_{name}", "t_ns": self.now + after * self.MS}
                    self.events.append(event)
        if "date" in text:
            out = f"{self.now}\n"
        if " show " in text:
            options = {"loss-random": {"loss": self.readback_loss, "correlation": 0}}
            out = json.dumps([{"kind": "netem", "root": True, "options": options}])
        self.sleep(self.answer_ms / 1000)
        return subprocess.CompletedProcess(argv, 0, stdout=out, stderr="")


def slow_check(tmp_path, monkeypatch, **options):
    io = bypass.ComposeBypassIO(repo_root=tmp_path, run_id="slow")
    docker = SlowDocker(io, **options)
    io._clock = docker
    io.backend._interfaces = {"rover": "eth0", "base": "eth0"}
    monkeypatch.setattr(io.compose, "exec_in", docker.exec_in)
    monkeypatch.setattr(io.backend, "_exec_in", docker.exec_in)
    for step in ("start", "wait_for_teleop", "stop", "load"):
        monkeypatch.setattr(io, step, lambda: None)
    monkeypatch.setattr(io, "versions", lambda: ("abc", "sha256:1"))
    return docker, lambda: bypass.run_check(io, tmp_path / "bypass.json")


@pytest.mark.parametrize("answer_ms", [10, 200, 1500])
def test_a_slow_docker_does_not_change_the_result(tmp_path, monkeypatch, answer_ms):
    """The times come from the container, as the events do, not from when it answered.

    Before, 200 ms per call made the failsafe look faster than it is, and at 1.5 s
    it engaged "before" the blackout and the check said never.
    """
    docker, check = slow_check(tmp_path, monkeypatch, answer_ms=answer_ms)
    result = check()
    assert result.failsafe_ms == 550
    assert result.rearm_ms == 1100
    assert result.blackout_delivered == 0
    assert result.passed
    # The base first: its silence is what starts the watchdog.
    assert docker.log[0] == ("base", "replace")


def test_a_blackout_that_was_not_applied_is_an_error(tmp_path, monkeypatch):
    _, check = slow_check(tmp_path, monkeypatch, answer_ms=10, readback_loss=0.5)
    with pytest.raises((bypass.BypassError, ImpairError), match="readback does not match"):
        check()


@pytest.mark.parametrize(
    ("asked", "problem"),
    [
        ("heartbeat_node:\n  ros__parameters:\n    heartbeat_hz: 20.0\n", None),
        (
            "heartbeat_node:\n  ros__parameters:\n    heartbeat_hz: 25.0\n",
            "is 20.0, asked for 25.0",
        ),
        ("heartbeat_node:\n  ros__parameters:\n    hartbeat_hz: 20.0\n", "no setting hartbeat_hz"),
        ("heartbeat_hz: 20.0\n", "is not a file with settings for named nodes"),
        ("/**:\n  ros__parameters:\n    x: 1\n", "is not a file with settings for named nodes"),
        (None, "No such file"),
    ],
)
def test_changed_settings_are_read_back_before_the_blackout(tmp_path, monkeypatch, asked, problem):
    """A misspelt one would check the defaults, and pass."""
    env = {"RL_PARAMS_OVERRIDE": "/runs/x/hz20.yaml"}
    io = bypass.ComposeBypassIO(repo_root=tmp_path, env=env, run_id="settings")
    io.backend._interfaces = {"rover": "eth0", "base": "eth0"}

    def exec_in(side, command, **_):
        if command[0] == "cat":
            assert command[1] == "/runs/x/hz20.yaml"
            if asked is None:
                return subprocess.CompletedProcess(command, 1, "", "cat: No such file")
            return subprocess.CompletedProcess(command, 0, asked, "")
        assert command[:3] == ["ros2", "param", "dump"]
        dump = "/heartbeat_node:\n  ros__parameters:\n    heartbeat_hz: 20.0\n"
        return subprocess.CompletedProcess(command, 0, dump, "")

    monkeypatch.setattr(io.compose, "up", lambda **_: None)
    monkeypatch.setattr(io.compose, "exec_in", exec_in)
    if problem is None:
        io.start()
    else:
        with pytest.raises(bypass.BypassError, match=re.escape(problem)):
            io.start()


def test_bypass_matrix_is_the_check_source_of_truth():
    duration_s, params = bypass.load_bypass_condition(REPO_ROOT)
    assert duration_s == 5.0
    assert params.loss_pct == 100.0
    assert params.loss_model == "bernoulli"
    assert params.delay_ms == 0
    assert params.rate_kbit is None
