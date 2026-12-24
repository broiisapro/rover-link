"""The start script's list of links to the other router, run on this machine."""

from __future__ import annotations

import json
import re
import socket
import subprocess
import sys
from collections.abc import Iterator
from pathlib import Path

import pytest
import yaml

REPO_ROOT = Path(__file__).resolve().parents[2]
ROUTER = REPO_ROOT / "configs/profiles/tuned-dual/zenoh_router.json5"


@pytest.fixture
def ports() -> Iterator[tuple[int, int]]:
    """One port that answers and one that does not."""
    with socket.create_server(("127.0.0.1", 0)) as up, socket.socket() as down:
        down.bind(("127.0.0.1", 0))
        yield up.getsockname()[1], down.getsockname()[1]


def _run(tmp_path: Path, links: list[str], side: str = "base", before: str = "") -> tuple[str, str]:
    entrypoint = (REPO_ROOT / "docker/entrypoint.sh").read_text(encoding="utf-8")
    (script,) = re.findall(r"cat >\"\$router_links\" <<'PY'\n(.*?)\nPY\n", entrypoint, re.DOTALL)
    endpoints = tmp_path / "endpoints.yaml"
    endpoints.write_text(yaml.safe_dump({"base_router_connect": links}), encoding="utf-8")
    out = tmp_path / "out.json5"
    arguments = [str(ROUTER), str(endpoints), side, str(out), "1"]
    ran = subprocess.run(
        [sys.executable, "-c", before + script, *arguments],
        capture_output=True,
        text=True,
        check=True,
    )
    return out.read_text(encoding="utf-8"), ran.stdout


def _connect(text: str) -> list[str]:
    connect = text[text.index("\n  connect: {") : text.index("\n  listen: {")]
    (found,) = re.findall(r"^    endpoints: (\[.*\]),$", connect, re.MULTILINE)
    return json.loads(found)


def test_radios_that_answer_come_first_and_names_become_addresses(tmp_path, ports):
    up, down = ports
    links = [f"{p}/localhost:{port}?prio=1-5;rel=1" for port in (down, up) for p in ("tcp", "udp")]
    text, said = _run(tmp_path, links)
    assert _connect(text) == [
        f"{p}/127.0.0.1:{port}?prio=1-5;rel=1" for port in (up, down) for p in ("tcp", "udp")
    ]
    assert "does not answer" in said


# The other router starts right after the first question: that one is refused.
STARTS_LATE = """
import socket
asked = []
def create_connection(address, timeout):
    asked.append(address)
    if len(asked) == 1:
        raise ConnectionRefusedError
    return socket.socket()
socket.create_connection = create_connection
"""


def test_a_router_that_starts_between_two_questions_has_both_radios(tmp_path):
    links = [f"tcp/localhost:{port}?prio=1-5;rel=1" for port in (7001, 7002)]
    text, said = _run(tmp_path, links, before=STARTS_LATE)
    assert _connect(text) == [link.replace("localhost", "127.0.0.1") for link in links]
    assert said == ""


def test_the_order_stays_when_no_radio_answers(tmp_path, ports):
    _, down = ports
    links = [f"tcp/no-such-host.invalid:{down}?prio=1-5;rel=1", f"tcp/localhost:{down}?prio=6-7"]
    text, _ = _run(tmp_path, links)
    # A name that is not known yet stays a name.
    assert _connect(text) == [links[0], f"tcp/127.0.0.1:{down}?prio=6-7"]


@pytest.mark.parametrize(
    ("side", "link"), [("rover", "tcp/rover:7447?prio=1-5;rel=1"), ("base", "tcp/rover:7447")]
)
def test_other_routers_get_the_file_unchanged(tmp_path, side, link):
    text, said = _run(tmp_path, [link], side)
    assert text == ROUTER.read_text(encoding="utf-8")
    assert said == ""


def test_links_are_written_the_way_zenoh_compares_them():
    """A '#' setting, or no `rel=`, and a lost link is never opened again."""
    path = REPO_ROOT / "configs/profiles/tuned-dual/endpoints.yaml"
    for link in yaml.safe_load(path.read_text(encoding="utf-8"))["base_router_connect"]:
        assert re.fullmatch(r"(tcp|udp)/[\w-]+:\d+\?prio=\d-\d;rel=[01]", link), link
