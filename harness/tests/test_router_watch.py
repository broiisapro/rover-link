"""When the start script restarts its router.

Runs the script's own watcher on a made-up router log. There is no router on this
machine, so the flag file and the event stand for the restart.
"""

from __future__ import annotations

import json
import re
import subprocess
import sys
import time
from collections.abc import Iterator
from pathlib import Path

import pytest

ENTRYPOINT = Path(__file__).resolve().parents[2] / "docker" / "entrypoint.sh"
LIMITS = "LINES, WITHIN_S, PAUSE_S = 50, 5.0, 30.0"
ERRORS = [
    "Cannot find link 0",
    "Received LinkState from 31431f4e with unknown node mapping 0",
    "Cannot find local psid for context 0 on link 0",
    "Received router declaration with unknown routing context id 0",
]


class Watcher:
    def __init__(self, folder: Path, profile: str) -> None:
        script = ENTRYPOINT.read_text(encoding="utf-8")
        (code,) = re.findall(
            r"python3 -u - \"\$router_log\" [^\n]*<<'PY' &\n(.*?)\nPY\n", script, re.DOTALL
        )
        # The same rules on a shorter clock, so that this takes seconds.
        assert LIMITS in code
        code = code.replace(LIMITS, "LINES, WITHIN_S, PAUSE_S = 50, 1.0, 3.0")
        self.log, self.events = folder / "zenohd.log", folder / "events.jsonl"
        self.log.touch()
        arguments = [str(self.log), str(self.events), str(folder / "flag"), profile]
        self.process = subprocess.Popen([sys.executable, "-u", "-c", code, *arguments])

    def write(self, count: int, error: str = ERRORS[0]) -> None:
        with self.log.open("a", encoding="utf-8") as log:
            log.writelines(f"ERROR zenoh::net: {error}\n" for _ in range(count))

    def restarts(self) -> int:
        time.sleep(0.6)  # the watcher looks every 0.2 s
        lines = self.events.read_text(encoding="utf-8").splitlines()
        return sum(json.loads(line)["event"] == "router_restarted" for line in lines)


@pytest.fixture
def watch(tmp_path) -> Iterator:
    running = []

    def start(profile: str = "tuned") -> Watcher:
        watcher = Watcher(tmp_path, profile)
        running.append(watcher.process)
        deadline = time.monotonic() + 10
        while not watcher.events.exists():
            assert time.monotonic() < deadline
            time.sleep(0.05)
        return watcher

    yield start
    for process in running:
        process.kill()
        process.wait()


@pytest.mark.parametrize("error", ERRORS)
def test_fifty_errors_at_once_restart_the_router(watch, error):
    watcher = watch()
    watcher.write(49, error)
    assert watcher.restarts() == 0
    watcher.write(1, error)
    assert watcher.restarts() == 1


def test_errors_spread_over_a_longer_time_do_not(watch):
    watcher = watch()
    for _ in range(3):
        watcher.write(20)
        time.sleep(0.7)
    assert watcher.restarts() == 0


def test_a_second_restart_waits(watch):
    watcher = watch()
    watcher.write(60)
    assert watcher.restarts() == 1
    watcher.write(60)
    assert watcher.restarts() == 1
    time.sleep(3)
    watcher.write(60)
    assert watcher.restarts() == 2


def test_baseline_gets_no_help(watch):
    watcher = watch("baseline")
    watcher.write(200)
    assert watcher.restarts() == 0


ROVER, ROVER_AGAIN, NODE = "31431f4e", "77aa01cc", "5bb4d402"


def _opened(zid: str, kind: str = "router") -> str:
    return f"DEBUG New transport opened between b65d8f58 and {zid} - whatami: {kind} - links\n"


def _closed(zid: str) -> str:
    return f"DEBUG [b65d8f58] Closing transport with peer: {zid}\n"


EXPIRED = (
    "DEBUG RX task failed: udp/172.19.0.3:46989 => udp/172.19.0.2:7447:TransportLinkUnicastConfig"
    " { direction: Outbound }: expired after 60000 milliseconds at link.rs:531.\n"
)
STUCK = "ERROR Unable to push non droppable network message to 31431f4e. Closing transport!\n"
ENDED = "DEBUG RX task failed: Read error on TCP link 172.18.0.3:58882: early eof at tcp.rs:1.\n"


@pytest.mark.parametrize(
    ("lines", "restarts"),
    [
        # An outage: the only session with the other router ends.
        ([_opened(ROVER), EXPIRED, EXPIRED, _closed(ROVER)], 1),
        ([_opened(ROVER), STUCK, _closed(ROVER)], 1),
        # Zenoh can close the same session twice.
        ([_opened(ROVER), EXPIRED, _closed(ROVER), _closed(ROVER)], 1),
        # The other router was stopped or restarted, and will have a new ID.
        ([_opened(ROVER), ENDED, _closed(ROVER)], 0),
        # The new session is in use when the old one ends.
        ([_opened(ROVER), _opened(ROVER_AGAIN), EXPIRED, _closed(ROVER)], 0),
        # That says nothing about how the new one ends later.
        (
            [_opened(ROVER), _opened(ROVER_AGAIN), EXPIRED, _closed(ROVER)]
            + [ENDED, _closed(ROVER_AGAIN)],
            0,
        ),
        # Each outage counts.
        (
            [_opened(ROVER), EXPIRED, _closed(ROVER)]
            + [_opened(ROVER_AGAIN), EXPIRED, _closed(ROVER_AGAIN)],
            2,
        ),
        # Nodes of this side come and go.
        ([_opened(ROVER), _opened(NODE, "client"), _closed(NODE)], 0),
        ([EXPIRED, _closed(ROVER)], 0),
    ],
)
def test_a_session_given_up_after_silence_restarts_the_router(watch, lines, restarts):
    watcher = watch()
    with watcher.log.open("a", encoding="utf-8") as log:
        log.writelines(lines)
    assert watcher.restarts() == restarts


def test_baseline_keeps_its_router_when_a_session_ends(watch):
    watcher = watch("baseline")
    with watcher.log.open("a", encoding="utf-8") as log:
        log.writelines([_opened(ROVER), EXPIRED, _closed(ROVER)])
    assert watcher.restarts() == 0
