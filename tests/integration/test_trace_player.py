"""The trace player beside each side of a running stack.

Two things matter: the link really follows the schedule on both sides, and the
nodes that are being measured can't read what is about to happen to it.
"""

from __future__ import annotations

import json
import os
import random
import re
import subprocess
import time
from pathlib import Path, PurePosixPath

import pytest
from rover_link_harness.compose import Compose
from rover_link_harness.impair.netem import default_limit

REPO_ROOT = Path(__file__).resolve().parents[2]
SIDES = ("rover", "base")
CONFIGS = PurePosixPath("/opt/rl/configs")
SCENARIOS = REPO_ROOT / "configs" / "scenarios"
STEP_MS = 500


def compose(env: dict[str, str], *args: str, timeout: float = 120.0) -> subprocess.CompletedProcess:
    files = [str(REPO_ROOT / "docker" / name) for name in ("compose.yaml", "compose.trace.yaml")]
    command = ["docker", "compose", "--project-directory", str(REPO_ROOT)]
    for file in files:
        command += ["-f", file]
    return subprocess.run(
        [*command, *args], env=env, capture_output=True, text=True, timeout=timeout
    )


def settings(schedule_dir: Path) -> dict[str, str]:
    return {**os.environ, "RL_SCHEDULE_DIR": str(schedule_dir)}


def rendered(schedule_dir: Path) -> dict:
    result = compose(settings(schedule_dir), "config", "--format", "json")
    assert result.returncode == 0, result.stderr
    return json.loads(result.stdout)


def _overlaps(one: Path, other: Path) -> bool:
    return one == other or one in other.parents or other in one.parents


def leaks(config: dict, schedule_dir: Path) -> list[str]:
    """Every way in which rover or base could read the schedule or a scenario."""
    schedule_dir = schedule_dir.resolve()
    found = []
    for side in SIDES:
        service = config["services"][side]
        mounts = service.get("volumes", [])
        covered = {PurePosixPath(m["target"]) for m in mounts if m["type"] == "tmpfs"}
        for mount in mounts:
            if mount["type"] == "tmpfs":
                continue
            if mount["type"] != "bind":
                found.append(f"{side}: volume {mount.get('source')} may hold anything")
                continue
            source = Path(mount["source"]).resolve()
            if _overlaps(source, schedule_dir):
                found.append(f"{side}: {source} gives access to the schedule")
            if _overlaps(source, SCENARIOS):
                inside = SCENARIOS.relative_to(source) if source in SCENARIOS.parents else "."
                if PurePosixPath(mount["target"]) / PurePosixPath(inside) not in covered:
                    found.append(f"{side}: {source} gives access to the scenarios")
        for key, value in service.get("environment", {}).items():
            if "schedule" in f"{key}={value}".lower():
                found.append(f"{side}: {key} names the schedule")
        for other in ("volumes_from", "configs", "secrets", "pid", "ipc"):
            if service.get(other):
                found.append(f"{side}: {other} is set")
    return found


@pytest.mark.docker
def test_player_no_ground_truth_leak(tmp_path):
    config = rendered(tmp_path)
    assert leaks(config, tmp_path) == []
    for side in SIDES:
        player = config["services"][f"impair-{side}"]
        assert [mount["source"] for mount in player["volumes"]] == [str(tmp_path)]
        assert player["network_mode"] == f"service:{side}"


@pytest.mark.docker
@pytest.mark.parametrize("folder", ["runs", "runs/some-run", "configs/traces"])
def test_a_schedule_the_nodes_could_read_is_noticed(folder):
    schedule_dir = REPO_ROOT / folder
    found = leaks(rendered(schedule_dir), schedule_dir)
    assert [line.split(":")[0] for line in found] == list(SIDES), found


@pytest.mark.docker
def test_a_scenario_the_nodes_could_read_is_noticed(tmp_path):
    config = rendered(tmp_path)
    for side in SIDES:
        service = config["services"][side]
        service["volumes"] = [m for m in service["volumes"] if m["type"] != "tmpfs"]
        service["environment"]["RL_TRACE"] = "/schedule/schedule.jsonl"
    found = leaks(config, tmp_path)
    assert len(found) == 4, found


@pytest.mark.docker
def test_the_schedule_folder_must_be_named():
    env = {key: value for key, value in os.environ.items() if key != "RL_SCHEDULE_DIR"}
    result = compose(env, "config", "--quiet")
    assert result.returncode != 0
    assert "RL_SCHEDULE_DIR" in result.stderr


@pytest.fixture
def trace_stack(tmp_path):
    """A stack with both players waiting for their start time."""
    run_name = f"it-trace-{random.randrange(0, 1 << 32):08x}"
    (REPO_ROOT / "runs" / run_name).mkdir(parents=True)
    env = settings(tmp_path)
    env.update(
        COMPOSE_PROJECT_NAME=f"rl-{run_name}",
        RL_RUN_DIR=f"/runs/{run_name}",
        RL_RERUN_MODE="off",
    )
    steps = [
        {
            "t_ms": number * STEP_MS,
            "delay_ms": 20 + number,
            "loss_pct": 100 if number == 5 else number / 2,
            "rate_kbit": 1000 + 100 * number,
        }
        for number in range(10)
    ]
    schedule = tmp_path / "schedule.jsonl"
    schedule.write_text("".join(json.dumps(step) + "\n" for step in steps))
    try:
        up = compose(env, "up", "-d", timeout=600.0)
        assert up.returncode == 0, up.stderr
        for side in SIDES:
            # A session opened before the local router listens fails for good.
            Compose(repo_root=REPO_ROOT, env=env).wait_for_router(side)
            ready = compose(env, "exec", "-T", side, "/opt/rl/ready.sh", "--timeout", "60")
            assert ready.returncode == 0, ready.stdout + ready.stderr
        yield env, tmp_path, steps
    finally:
        compose(env, "down", "-v", "--remove-orphans", timeout=300.0)


def netem(env: dict[str, str], side: str) -> str:
    result = compose(env, "exec", "-T", side, "tc", "-s", "qdisc", "show")
    assert result.returncode == 0, result.stderr
    return "\n".join(re.findall(r"^qdisc netem .*\n(?:^ .*\n?)*", result.stdout, re.MULTILINE))


def exit_code(env: dict[str, str], service: str) -> int:
    listed = compose(env, "ps", "-a", "-q", service)
    result = subprocess.run(
        ["docker", "inspect", "--format", "{{.State.Status}} {{.State.ExitCode}}"]
        + listed.stdout.split(),
        capture_output=True,
        text=True,
        timeout=60.0,
    )
    status, code = result.stdout.split()
    assert status == "exited", result.stdout
    return int(code)


@pytest.mark.docker
def test_the_link_follows_the_schedule_on_both_sides(trace_stack):
    env, folder, steps = trace_stack
    for side in SIDES:
        assert netem(env, side) == "", "nothing may happen before the start time is known"
        seen = compose(env, "exec", "-T", side, "sh", "-c", "ls -A /opt/rl/configs/scenarios")
        assert (seen.returncode, seen.stdout) == (0, "")
        assert compose(env, "exec", "-T", side, "test", "-e", "/schedule").returncode == 1

    clock = compose(env, "exec", "-T", "rover", "date", "+%s%N")
    t_zero_ns = int(clock.stdout) + 4_000_000_000
    partial = folder / "start.partial"
    partial.write_text(json.dumps({"t_zero_ns": t_zero_ns}))
    partial.rename(folder / "start.json")
    time.sleep(4 + len(steps) * STEP_MS / 1000 + 1)

    last = steps[-1]
    for side in SIDES:
        shown = netem(env, side)
        assert shown.count("qdisc netem") == 1, shown
        for part in (f"delay {last['delay_ms']}ms", f"loss {last['loss_pct']}%"):
            assert part in shown, shown
        shaper = compose(
            env,
            "exec",
            "-T",
            side,
            "sh",
            "-c",
            'for i in /sys/class/net/*; do tc class show dev "${i##*/}"; done',
        ).stdout
        assert re.findall(r"^class htb .* rate (\S+)", shaper, re.MULTILINE) == ["1900Kbit"], shaper
        sent, dropped = map(
            int, re.search(r"Sent \d+ bytes (\d+) pkt \(dropped (\d+)", shown).groups()
        )
        # Step 5 loses everything, so a queue that carried traffic has drops.
        assert sent > 0 and dropped > 0, shown

    stopped = compose(env, "stop", "impair-rover", "impair-base")
    assert stopped.returncode == 0, stopped.stderr
    for side in SIDES:
        assert exit_code(env, f"impair-{side}") == 0
        assert netem(env, side) == "", "the player has to take its queue away"

        text = (folder / f"player_log_{side}.jsonl").read_text()
        *lines, summary = [json.loads(line) for line in text.splitlines()]
        assert [line["t_ms"] for line in lines] == [step["t_ms"] for step in steps]
        for step, line in zip(steps, lines, strict=True):
            assert line["ok"], line
            wanted = {key: step[key] for key in ("delay_ms", "loss_pct", "rate_kbit")}
            wanted["queue_bytes"] = 1514 * default_limit(step["rate_kbit"])
            assert {key: line["applied"][key] for key in wanted} == pytest.approx(wanted), line
        print(f"{side}: {summary}")
        assert (summary["steps_applied"], summary["failed"], summary["overdue"]) == (10, 0, 0)
