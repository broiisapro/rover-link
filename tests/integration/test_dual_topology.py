"""Two radio networks between rover and base (``docker/compose.dual.yaml``)."""

from __future__ import annotations

import json
import os
import random
import re
import uuid
from pathlib import Path

import pytest
from rover_link_harness.compose import Compose

REPO_ROOT = Path(__file__).resolve().parents[2]
RADIOS = ("radio900", "radio24")
SIDES = ("rover", "base")


@pytest.fixture(scope="module")
def dual() -> Compose:
    run_name = f"it-dual-{uuid.uuid4().hex[:8]}"
    run_dir = REPO_ROOT / "runs" / run_name
    run_dir.mkdir(parents=True, exist_ok=True)
    env = dict(os.environ)
    env.update(
        COMPOSE_PROJECT_NAME=f"rl-it-dual-{random.randrange(0, 1 << 32):08x}",
        RL_RUN_DIR=f"/runs/{run_name}",
        RL_RERUN_MODE="off",
    )
    # The same way in as `rover-link up --compose docker/compose.dual.yaml`.
    stack = Compose(repo_root=REPO_ROOT, env=env, compose_files=["docker/compose.dual.yaml"])
    try:
        stack.up(profile="tuned", run_dir=env["RL_RUN_DIR"])
        yield stack
    finally:
        stack.down()


def _output(stack: Compose, side: str, *argv: str) -> str:
    result = stack.exec_in(side, argv)
    assert result.returncode == 0, f"{side}: {' '.join(argv)}: {result.stdout}{result.stderr}"
    return result.stdout


def _address(stack: Compose, side: str, name: str) -> str:
    lines = _output(stack, side, "getent", "ahostsv4", name).splitlines()
    (address,) = {line.split()[0] for line in lines}
    return address


def _radio_interfaces(stack: Compose, side: str) -> dict[str, str]:
    """The interface of each radio: the one that holds the side's address on it."""
    interfaces = {
        entry["local"]: link["ifname"].split("@")[0]
        for link in json.loads(_output(stack, side, "ip", "-j", "addr"))
        for entry in link["addr_info"]
    }
    return {radio: interfaces[_address(stack, side, f"{side}-{radio}")] for radio in RADIOS}


@pytest.mark.docker
def test_each_side_has_an_interface_per_radio(dual):
    for side in SIDES:
        radios = set(_radio_interfaces(dual, side).values())
        every = {
            link["ifname"].split("@")[0]
            for link in json.loads(_output(dual, side, "ip", "-j", "-4", "addr"))
        }
        assert len(radios) == 2, radios
        # Only the base has a way out besides the radios.
        assert len(every - radios - {"lo"}) == (1 if side == "base" else 0), every


@pytest.mark.docker
@pytest.mark.parametrize("radio", RADIOS)
def test_routers_reach_each_other_over_each_radio(dual, radio):
    for side, other in (SIDES, SIDES[::-1]):
        name = f"{other}-{radio}"
        # The route decides which radio carries a packet, whatever the name says.
        route = _output(dual, side, "ip", "route", "get", _address(dual, side, name))
        assert re.search(rf"\bdev {_radio_interfaces(dual, side)[radio]}\b", route), route

        connect = f"exec 3<>/dev/tcp/{name}/7447"
        _output(dual, side, "timeout", "5", "bash", "-c", connect)


@pytest.mark.docker
def test_the_single_radio_network_is_gone(dual):
    networks = dual.run(
        ["docker", "network", "ls", "--format", "{{.Name}} {{.Internal}}"], dual.env
    ).stdout.splitlines()
    project = dual.env["COMPOSE_PROJECT_NAME"]
    ours = {line for line in networks if line.startswith(f"{project}_")}
    assert ours == {
        f"{project}_radio900 true",
        f"{project}_radio24 true",
        f"{project}_ground false",
    }
