"""Only answers that the radio's own interface carried count (fake counters)."""

from __future__ import annotations

import pytest
from link_monitor.radio_interface import RETRY_NS, RadioInterface

MS = 1_000_000
ANSWER = 32
ON_THE_WIRE = 90


class Radio:
    """An interface whose counters the test moves."""

    def __init__(self) -> None:
        self.rx = 5000
        self.tx = 7000
        self.now_ns = 1_000_000 * MS
        self.errors: list[str] = []
        self.interface = RadioInterface(
            "rover-radio24", self.errors.append, find=lambda _: "eth0", read=self.read
        )

    def read(self, _name: str) -> tuple[int, int]:
        return self.rx, self.tx

    def exchange(self, *, probe_here: bool = True, answer_here: bool = True) -> bool:
        """One probe and its answer, each over this radio or over the other one."""
        self.interface.sample(self.now_ns)
        self.tx += ON_THE_WIRE if probe_here else 0
        self.now_ns += 20 * MS
        self.rx += ON_THE_WIRE if answer_here else 0
        carried = self.interface.carried(ANSWER, self.now_ns)
        self.now_ns += 80 * MS
        return carried


def test_every_answer_over_the_radio_counts():
    radio = Radio()
    assert all(radio.exchange() for _ in range(100))
    assert radio.errors == []


@pytest.mark.parametrize(
    "way",
    [
        {"probe_here": False, "answer_here": False},
        {"probe_here": False},
        {"answer_here": False},
    ],
    ids=["both", "probe", "answer"],
)
def test_answers_stop_counting_when_the_traffic_moves_away(way):
    radio = Radio()
    for _ in range(50):
        radio.exchange()
    after = [radio.exchange(**way) for _ in range(100)]
    # What the interface carried just before lasts for one window at most.
    assert not any(after[10:])


def test_answers_after_a_silence_do_not_count():
    """The link is dropped after a minute; the answers then come back elsewhere."""
    radio = Radio()
    for _ in range(50):
        radio.exchange()
    for _ in range(600):
        radio.interface.sample(radio.now_ns)
        radio.now_ns += 100 * MS
    assert not any(radio.exchange(probe_here=False, answer_here=False) for _ in range(300))


def test_a_clock_set_back_does_not_bring_a_dead_radio_up():
    """Old readings must not stay: everything since then would count as recent."""
    radio = Radio()
    for _ in range(50):
        radio.exchange()
    radio.now_ns -= 3600 * 1000 * MS
    after = [radio.exchange(probe_here=False, answer_here=False) for _ in range(100)]
    assert not any(after[10:])
    # And a radio that works is not held down by it.
    radio.now_ns -= 3600 * 1000 * MS
    assert all([radio.exchange() for _ in range(20)][2:])


def test_attempts_to_connect_again_do_not_bring_the_radio_up():
    """A few stray packets a second are far less than ten answers a second."""
    radio = Radio()
    carried = []
    for index in range(300):
        if index % 10 == 0:
            radio.rx += 74
            radio.tx += 74
        carried.append(radio.exchange(probe_here=False, answer_here=False))
    three = [all(carried[i : i + 3]) for i in range(len(carried) - 2)]
    assert not any(three)


def test_answers_that_arrive_in_one_packet_all_count():
    radio = Radio()
    for _ in range(10):
        radio.interface.sample(radio.now_ns)
        radio.tx += ON_THE_WIRE
        radio.now_ns += 90 * MS
    radio.rx += 10 * ANSWER + 60
    assert all(radio.interface.carried(ANSWER, radio.now_ns) for _ in range(10))


def test_without_an_interface_nothing_counts_and_the_search_goes_on():
    found = []
    errors: list[str] = []
    interface = RadioInterface(
        "rover-radio24",
        errors.append,
        find=lambda _: found[0] if found else None,
        read=lambda _: (now_ns, now_ns),
    )
    now_ns = 10 * RETRY_NS
    for _ in range(200):
        assert not interface.carried(ANSWER, now_ns)
        now_ns += 100 * MS
    assert len(errors) == 1, "once is enough"
    assert "rover-radio24" in errors[0]
    found.append("eth1")
    now_ns += RETRY_NS
    interface.sample(now_ns)
    now_ns += 100 * MS
    assert interface.carried(ANSWER, now_ns)


def test_an_interface_that_disappears_is_an_outage_and_not_a_crash():
    radio = Radio()
    assert radio.exchange()

    def gone(_name):
        raise FileNotFoundError("no such interface")

    radio.interface._read = gone
    assert not radio.exchange()
    assert len(radio.errors) == 1
