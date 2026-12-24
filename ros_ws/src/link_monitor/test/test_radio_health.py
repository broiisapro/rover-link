"""Health of one radio from its own probes, on a fake clock."""

from __future__ import annotations

import math
import sys
import threading

import pytest
from link_monitor.radio_health import RadioProbe, RadioSettings

MS = 1_000_000
RTT_MS = 20


class Radio:
    """Sends a probe every 100 ms and answers those that get through."""

    def __init__(self, probe: RadioProbe | None = None) -> None:
        self.probe = probe or RadioProbe("radio24")
        self.now_ms = 1_000_000
        self.answers: list[tuple[int, int, int]] = []

    def run(self, duration_ms: int, passes=lambda seq: True) -> list[tuple[int, bool]]:
        """Advance in 10 ms steps; returns (ms since the start, up) at 5 Hz."""
        start_ms = self.now_ms
        seen = []
        while self.now_ms < start_ms + duration_ms:
            while self.answers and self.answers[0][0] <= self.now_ms:
                _, seq, t_sent_ns = self.answers.pop(0)
                self.probe.on_reply(seq, t_sent_ns, self.now_ms * MS)
            if self.now_ms % 100 == 0:
                seq, t_sent_ns = self.probe.next_probe(self.now_ms * MS)
                if passes(seq):
                    self.answers.append((self.now_ms + RTT_MS, seq, t_sent_ns))
            if self.now_ms % 200 == 0:
                seen.append((self.now_ms - start_ms, self.probe.health(self.now_ms * MS).up))
            self.now_ms += 10
        return seen


def _first(seen: list[tuple[int, bool]], up: bool) -> int:
    return next(ms for ms, state in seen if state is up)


def test_a_radio_is_up_once_three_probes_in_a_row_are_answered():
    radio = Radio()
    seen = radio.run(1000)
    assert seen[0] == (0, False)
    # Answers arrive 20, 120 and 220 ms in; the next look is at 400 ms.
    assert _first(seen, True) == 400


def test_a_silent_radio_is_down_within_a_second():
    radio = Radio()
    radio.run(5000)
    seen = radio.run(5000, passes=lambda seq: False)
    assert 600 <= _first(seen, False) <= 1000
    assert not any(up for ms, up in seen if ms > 1000)


def test_a_radio_that_answers_again_is_up_within_a_second():
    radio = Radio()
    radio.run(5000)
    radio.run(5000, passes=lambda seq: False)
    seen = radio.run(3000)
    assert _first(seen, True) <= 600
    assert all(up for ms, up in seen if ms >= 600)


def test_single_answers_do_not_bring_a_radio_back():
    """Two in a row at most: the link is not usable yet."""
    radio = Radio()
    radio.run(5000)
    radio.run(2000, passes=lambda seq: False)
    assert not any(up for _, up in radio.run(20_000, passes=lambda seq: seq % 3 != 0))


def test_steady_loss_is_reported_and_does_not_take_the_radio_down():
    radio = Radio()
    radio.run(5000)
    seen = radio.run(20_000, passes=lambda seq: seq % 5 != 0)
    assert all(up for _, up in seen)
    health = radio.probe.health(radio.now_ms * MS)
    assert health.loss_pct == pytest.approx(20.0, abs=4.0)
    assert health.rtt_ms == pytest.approx(RTT_MS)


def test_four_lost_probes_in_a_row_are_not_an_outage():
    """Half a second of silence is a bad moment, not yet a dead radio."""
    radio = Radio()
    radio.run(5000)
    seen = radio.run(20_000, passes=lambda seq: seq % 10 >= 4)
    assert all(up for _, up in seen)


def test_an_outage_shows_in_every_field():
    radio = Radio()
    radio.run(5000)
    last_reply_ns = radio.probe.health(radio.now_ms * MS).last_reply_ns
    radio.run(5000, passes=lambda seq: False)
    health = radio.probe.health(radio.now_ms * MS)
    assert health.up is False
    assert health.loss_pct == 100.0
    assert math.isnan(health.rtt_ms)
    assert health.rx_kbps == 0.0
    # The answer to the last probe before the outage.
    assert 0 <= health.last_reply_ns - last_reply_ns <= 100 * MS


def test_a_clock_set_back_does_not_keep_a_dead_radio_up():
    radio = Radio()
    radio.run(5000)
    assert radio.probe.health(radio.now_ms * MS).up
    assert not radio.probe.health((radio.now_ms - 10_000) * MS).up


def test_bytes_can_be_counted_while_the_health_is_computed():
    """The node does the two on different threads."""
    probe = RadioProbe("radio24")
    stop = threading.Event()
    clock = [0]
    failures = []

    def count():
        while not stop.is_set():
            probe.add_rx_bytes(100, clock[0])

    interval = sys.getswitchinterval()
    sys.setswitchinterval(1e-6)
    counter = threading.Thread(target=count)
    counter.start()
    try:
        # A second per step, so that old entries leave the window all the time.
        for _ in range(300):
            clock[0] += 1000 * MS
            probe.health(clock[0])
    except RuntimeError as exc:
        failures.append(exc)
    finally:
        stop.set()
        counter.join()
        sys.setswitchinterval(interval)
    assert failures == []


def test_the_outage_time_is_a_setting():
    radio = Radio(RadioProbe("radio24", outage_ms=2000))
    radio.run(5000)
    assert 2000 <= _first(radio.run(5000, passes=lambda seq: False), False) <= 2400


def test_repeated_and_late_answers_count_once():
    probe = RadioProbe("radio900")
    seq, t_sent_ns = probe.next_probe(0)
    for ms in (10, 20, 30, 40):
        probe.on_reply(seq, t_sent_ns, ms * MS)
    assert probe.health(50 * MS).up is False
    # An answer nobody asked for is not evidence either.
    probe.on_reply(99, 0, 60 * MS)
    assert probe.health(70 * MS).last_reply_ns == 10 * MS


def test_received_bytes_become_a_rate():
    probe = RadioProbe("radio900")
    for tenth in range(30):
        probe.add_rx_bytes(1250, tenth * 100 * MS)
    assert probe.health(3000 * MS).rx_kbps == pytest.approx(100.0)


def test_record_has_the_fields_of_the_log_schema():
    record = RadioProbe("radio900").health(5).record()
    assert list(record) == [
        "t_ns",
        "radio",
        "up",
        "loss_pct",
        "rtt_ms",
        "rx_kbps",
        "last_reply_ns",
    ]
    assert record["radio"] == "radio900"
    assert record["last_reply_ns"] == 0


@pytest.mark.parametrize("value", [0, -1, True, 600.0, "600"])
def test_a_bad_outage_time_is_refused(value):
    with pytest.raises(ValueError, match="radio_outage_ms"):
        RadioSettings(radio_outage_ms=value)
