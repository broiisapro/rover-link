"""Probe whether the netem impairment backend is available.

Runs ``tc qdisc add dev <radio-if> root netem delay 1ms`` inside the rover
container (removing the qdisc again immediately) and reports
``netem: available`` or ``netem: unavailable`` as the first line. There is no
other way to impair the link, so without netem no condition can be measured.

The exit code is 0 when netem is available, 2 when it is not, and 1 when the
probe could not find out (no Docker, no repo, no stack).
"""

from __future__ import annotations

import subprocess
import sys
import time
from collections.abc import Callable, Sequence
from pathlib import Path
from subprocess import CompletedProcess

Run = Callable[[Sequence[str]], CompletedProcess]

UNAVAILABLE = 2


def run_command(cmd: Sequence[str]) -> CompletedProcess:
    """Run a command, capturing output. Replaced by tests."""
    return subprocess.run(list(cmd), capture_output=True, text=True)


def find_repo_root(start: Path) -> Path | None:
    """Walk up from start to the directory containing docker/compose.yaml."""
    for candidate in (start.resolve(), *start.resolve().parents):
        if (candidate / "docker" / "compose.yaml").is_file():
            return candidate
    return None


def parse_interface(ip_route_output: str) -> str | None:
    """Extract the interface name from `ip -o route get <ip>` output."""
    fields = ip_route_output.split()
    try:
        index = fields.index("dev")
    except ValueError:
        return None
    if index + 1 >= len(fields):
        return None
    return fields[index + 1]


def compose_base(root: Path) -> list[str]:
    """The compose invocation used everywhere, so the root ``.env`` always applies."""
    return [
        "docker",
        "compose",
        "--project-directory",
        str(root),
        "-f",
        str(root / "docker" / "compose.yaml"),
    ]


def _one_line(text: str) -> str:
    return " ".join(text.split())


def _exec(run: Run, compose: list[str], *cmd: str) -> CompletedProcess:
    return run([*compose, "exec", "-T", "rover", *cmd])


def _stack_running(run: Run, compose: list[str]) -> bool:
    result = run([*compose, "ps", "-q", "rover", "base"])
    return result.returncode == 0 and len(result.stdout.split()) >= 2


def _resolve_base_ip(run: Run, compose: list[str], attempts: int, delay_s: float) -> str | None:
    for attempt in range(attempts):
        result = _exec(run, compose, "getent", "hosts", "base")
        if result.returncode == 0 and result.stdout.split():
            return result.stdout.split()[0]
        if attempt + 1 < attempts:
            time.sleep(delay_s)
    return None


def main(
    *,
    run: Run = run_command,
    repo_root: Path | None = None,
    attempts: int = 50,
    delay_s: float = 0.2,
    **options: object,
) -> int:
    del options

    root = repo_root if repo_root is not None else find_repo_root(Path.cwd())
    if root is None:
        print(
            "ERROR: no docker/compose.yaml found in this directory or its parents",
            file=sys.stderr,
        )
        return 1

    docker = run(["docker", "info"])
    if docker.returncode != 0:
        reason = _one_line(docker.stderr) or _one_line(docker.stdout)
        print(f"ERROR: docker is not available: {reason}", file=sys.stderr)
        return 1

    compose = compose_base(root)
    started_stack = False
    qdisc_present = False
    try:
        if not _stack_running(run, compose):
            up = run([*compose, "up", "-d"])
            if up.returncode != 0:
                reason = _one_line(up.stderr) or _one_line(up.stdout)
                print(f"ERROR: failed to start the stack: {reason}", file=sys.stderr)
                return 1
            started_stack = True

        base_ip = _resolve_base_ip(run, compose, attempts, delay_s)
        if base_ip is None:
            print(
                "ERROR: could not resolve the base address from the rover container",
                file=sys.stderr,
            )
            return 1

        route = _exec(run, compose, "ip", "-o", "route", "get", base_ip)
        interface = parse_interface(route.stdout) if route.returncode == 0 else None
        if interface is None:
            reason = _one_line(route.stderr) or _one_line(route.stdout)
            print(f"ERROR: could not find the radio interface: {reason}", file=sys.stderr)
            return 1

        kernel_result = _exec(run, compose, "uname", "-r")
        kernel = kernel_result.stdout.strip() if kernel_result.returncode == 0 else "unknown"

        added = _exec(
            run, compose, "tc", "qdisc", "add", "dev", interface, "root", "netem", "delay", "1ms"
        )
        if added.returncode == 0:
            qdisc_present = True
            removed = _exec(run, compose, "tc", "qdisc", "del", "dev", interface, "root")
            if removed.returncode == 0:
                qdisc_present = False
            print("netem: available")
            print(f"detail: qdisc netem accepted on {interface} (kernel {kernel})")
            return 0

        detail = _one_line(added.stderr) or _one_line(added.stdout)
        print("netem: unavailable")
        print(f"detail: {detail}")
        return UNAVAILABLE
    finally:
        if qdisc_present:
            _exec(run, compose, "tc", "qdisc", "del", "dev", interface, "root")
        if started_stack:
            run([*compose, "down"])
