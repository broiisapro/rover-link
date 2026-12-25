"""When the start script restarts its router, and what it notes when one ends.

Runs the script's own watcher on a made-up router log and a made-up /proc, and its
own restart loop with a stand-in for the router, so it can never touch a real
router on this machine.
"""

from __future__ import annotations

import json
import os
import re
import signal
import subprocess
import sys
import time
from collections.abc import Iterator
from pathlib import Path

import pytest
from rover_link_harness.schemas import ZenohEvent

ENTRYPOINT = Path(__file__).resolve().parents[2] / "docker" / "entrypoint.sh"
LIMITS = "LINES, WITHIN_S, PAUSE_S = 50, 5.0, 30.0"
PROC = 'Path("/proc")'
ERRORS = [
    "Cannot find link 0",
    "Received LinkState from 31431f4e with unknown node mapping 0",
    "Cannot find local psid for context 0 on link 0",
    "Received router declaration with unknown routing context id 0",
]


class Watcher:
    def __init__(self, folder: Path, profile: str, router_group: int) -> None:
        script = ENTRYPOINT.read_text(encoding="utf-8")
        (code,) = re.findall(
            r"python3 -u - \"\$router_log\" [^\n]*<<'PY' &\n(.*?)\nPY\n", script, re.DOTALL
        )
        # The same rules on a shorter clock, so that this takes seconds.
        assert LIMITS in code
        code = code.replace(LIMITS, "LINES, WITHIN_S, PAUSE_S = 50, 1.0, 3.0")
        assert code.count("/proc") == code.count(PROC) == 1
        code = code.replace(PROC, f"Path({str(folder / 'proc')!r})")
        self.log, self.events = folder / "zenohd.log", folder / "events.jsonl"
        self.log.touch()
        arguments = [self.log, self.events, folder / "flag", profile, router_group]
        self.process = subprocess.Popen([sys.executable, "-u", "-c", code, *map(str, arguments)])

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

    def start(profile: str = "tuned", router_group: int = 0) -> Watcher:
        watcher = Watcher(tmp_path, profile, router_group)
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


def test_only_its_own_router_is_stopped(watch, tmp_path):
    """A computer with several stacks has several routers with the same name."""

    def program(name: str) -> subprocess.Popen:
        process = subprocess.Popen(["sleep", "60"], start_new_session=True)
        entry = tmp_path / "proc" / str(process.pid)
        entry.mkdir(parents=True)
        (entry / "comm").write_text(f"{name}\n", encoding="utf-8")
        return process

    own, other = program("rmw_zenohd"), program("rmw_zenohd")
    try:
        watcher = watch(router_group=own.pid)
        watcher.write(50)
        assert watcher.restarts() == 1
        assert own.wait(timeout=5) == -signal.SIGKILL
        assert other.poll() is None
    finally:
        for process in (own, other):
            process.kill()
            process.wait()


class Loop:
    """The script's restart loop, with stand-ins for the router and the link list."""

    def __init__(self, folder: Path, router: str, links: str = "exit 0") -> None:
        script = ENTRYPOINT.read_text(encoding="utf-8")
        (code,) = re.findall(
            r"^setsid bash -c '\n(.*?)\n' router ", script, re.DOTALL | re.MULTILINE
        )
        programs = folder / "bin"
        programs.mkdir()
        for name, body in (("ros2", router), ("python3", links)):
            (programs / name).write_text(f"#!/bin/bash\n{body}\n", encoding="utf-8")
            (programs / name).chmod(0o755)
        self.flag, self.events = folder / "flag", folder / "events.jsonl"
        self.starts = folder / "starts"
        arguments = [self.flag, "links", "config", "endpoints", "base", self.events]
        self.process = subprocess.Popen(
            [
                "bash",
                "-c",
                'exec 3>&1; exec bash -c "$@"',
                "-",
                code,
                "router",
                *map(str, arguments),
            ],
            env=os.environ
            | {
                "PATH": f"{programs}:{os.environ['PATH']}",
                "ZENOH_ROUTER_CONFIG_URI": "live",
                "FLAG": str(self.flag),
                "STARTS": str(self.starts),
            },
            stdout=subprocess.PIPE,
            text=True,
            start_new_session=True,
        )

    def recorded(self) -> list[dict]:
        if not self.events.exists():
            return []
        lines = self.events.read_text(encoding="utf-8").splitlines()
        return [ZenohEvent.model_validate_json(line).model_dump() for line in lines]


@pytest.mark.parametrize(
    ("router", "links", "code"),
    [("exit 7", "exit 0", 7), ("exit 0", "exit 0", 0), ("", "exit 3", 3)],
)
def test_a_router_that_ends_by_itself_is_recorded(tmp_path, router, links, code):
    before = time.time_ns()
    loop = Loop(tmp_path, router, links)
    said, _ = loop.process.communicate(timeout=10)
    assert loop.process.returncode == code
    assert f"zenoh router exited with code {code}" in said
    (event,) = loop.recorded()
    assert (event["event"], event["code"]) == ("router_exited", code)
    assert before - 1_000_000_000 <= event["t_ns"] <= time.time_ns() + 1_000_000_000


def test_a_planned_restart_is_not_recorded_as_an_end(tmp_path):
    # The first router ends because the watcher asked for it, the second by itself.
    router = 'echo >>"$STARTS"; [ "$(wc -l <"$STARTS")" -eq 1 ] && touch "$FLAG"; exit 9'
    loop = Loop(tmp_path, router)
    loop.process.communicate(timeout=10)
    assert len(loop.starts.read_text(encoding="utf-8").splitlines()) == 2
    assert [event["event"] for event in loop.recorded()] == ["router_exited"]


def test_a_normal_stop_is_not_recorded(tmp_path):
    loop = Loop(tmp_path, 'echo >>"$STARTS"; exec sleep 60')
    deadline = time.monotonic() + 10
    while not loop.starts.exists():
        assert time.monotonic() < deadline
        time.sleep(0.05)
    os.killpg(loop.process.pid, signal.SIGTERM)  # as the script does at the end
    loop.process.communicate(timeout=10)
    assert loop.recorded() == []
