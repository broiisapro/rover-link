"""Unit tests for the bypass and failsafe check (FR-1.22)."""

from __future__ import annotations

import json
from pathlib import Path

from rover_link_harness import bypass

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


def test_result_schema_is_exactly_k28():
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


def test_main_with_a_delivered_command_fails(tmp_path, capsys):
    tx, rx, events = _streams(blackout_rx=_rx([11], [11_000_000_000], [16_000_000_000]))
    io = FakeIO((tx, rx, events))
    out = tmp_path / "bypass.json"
    code = bypass.main(out=str(out), io=io, repo_root=REPO_ROOT)
    captured = capsys.readouterr()

    assert code == 1
    assert "BYPASS CHECK FAILED" in captured.err
    assert json.loads(out.read_text())["passed"] is False


def test_bypass_matrix_is_the_check_source_of_truth():
    duration_s, params = bypass.load_bypass_condition(REPO_ROOT)
    assert duration_s == 5.0
    assert params.loss_pct == 100.0
    assert params.loss_model == "bernoulli"
    assert params.delay_ms == 0
    assert params.rate_kbit is None
