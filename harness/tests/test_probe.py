"""Probe behaviour with a fake command runner; no Docker is touched."""

from __future__ import annotations

import subprocess
from pathlib import Path

from rover_link_harness import probe

IP_ROUTE = "172.24.0.2 dev eth1 src 172.24.0.3 uid 0 \n    cache\n"
GETENT = "172.24.0.2      base\n"
KERNEL = "6.12.76-linuxkit\n"


def _completed(commands, returncode=0, stdout="", stderr=""):
    return subprocess.CompletedProcess(list(commands), returncode, stdout=stdout, stderr=stderr)


class FakeRunner:
    def __init__(
        self,
        *,
        docker_ok: bool = True,
        docker_error: str = "",
        stack_running: bool = True,
        tc_add_ok: bool = True,
        tc_error: str = "",
    ) -> None:
        self.calls: list[list[str]] = []
        self.docker_ok = docker_ok
        self.docker_error = docker_error
        self.stack_running = stack_running
        self.tc_add_ok = tc_add_ok
        self.tc_error = tc_error

    def __call__(self, cmd):
        commands = list(cmd)
        self.calls.append(commands)
        tail = commands[-4:]
        if commands == ["docker", "info"]:
            if self.docker_ok:
                return _completed(commands)
            return _completed(commands, returncode=1, stderr=self.docker_error)
        if tail == ["ps", "-q", "rover", "base"]:
            stdout = "cid-rover\ncid-base\n" if self.stack_running else ""
            return _completed(commands, stdout=stdout)
        if commands[-3:] == ["getent", "hosts", "base"]:
            return _completed(commands, stdout=GETENT)
        if commands[-5:-1] == ["ip", "-o", "route", "get"]:
            return _completed(commands, stdout=IP_ROUTE)
        if commands[-2:] == ["uname", "-r"]:
            return _completed(commands, stdout=KERNEL)
        if commands[-2:] == ["up", "-d"]:
            return _completed(commands)
        if commands[-1] == "down":
            return _completed(commands)
        if "netem" in commands:
            if self.tc_add_ok:
                return _completed(commands)
            return _completed(commands, returncode=2, stderr=self.tc_error)
        if "qdisc" in commands and "del" in commands:
            return _completed(commands)
        raise AssertionError(f"unexpected command: {commands}")

    def called(self, fragment: str) -> bool:
        needle = fragment.split()
        return any(len(cmd) >= len(needle) and cmd[-len(needle) :] == needle for cmd in self.calls)


def test_available_path(tmp_path, capsys):
    runner = FakeRunner(stack_running=True)
    code = probe.main(run=runner, repo_root=tmp_path, attempts=1)

    lines = capsys.readouterr().out.splitlines()
    assert code == 0
    assert lines[0] == "netem: available"
    assert lines[1] == "detail: qdisc netem accepted on eth1 (kernel 6.12.76-linuxkit)"


def test_unavailable_path(tmp_path, capsys):
    runner = FakeRunner(
        stack_running=True,
        tc_add_ok=False,
        tc_error="RTNETLINK answers: Operation not permitted\n",
    )
    code = probe.main(run=runner, repo_root=tmp_path, attempts=1)

    lines = capsys.readouterr().out.splitlines()
    assert code == probe.UNAVAILABLE == 2  # 1 means the probe itself could not run
    assert lines[0] == "netem: unavailable"
    assert lines[1] == "detail: RTNETLINK answers: Operation not permitted"


def test_docker_missing_path(tmp_path, capsys):
    runner = FakeRunner(
        docker_ok=False,
        docker_error="Cannot connect to the Docker daemon at unix:///var/run/docker.sock",
    )
    code = probe.main(run=runner, repo_root=tmp_path, attempts=1)

    captured = capsys.readouterr()
    assert code == 1
    assert captured.err.startswith("ERROR: docker is not available:")
    assert captured.out == ""


def test_qdisc_removed_on_success(tmp_path, capsys):
    runner = FakeRunner(stack_running=True)
    probe.main(run=runner, repo_root=tmp_path, attempts=1)
    capsys.readouterr()
    assert runner.called("tc qdisc del dev eth1 root")


def test_stack_brought_down_only_when_probe_started_it(tmp_path, capsys):
    started = FakeRunner(stack_running=False)
    probe.main(run=started, repo_root=tmp_path, attempts=1)
    capsys.readouterr()
    assert started.called("up -d")
    assert started.called("down")

    already_up = FakeRunner(stack_running=True)
    probe.main(run=already_up, repo_root=tmp_path, attempts=1)
    capsys.readouterr()
    assert not already_up.called("up -d")
    assert not already_up.called("down")


def test_parse_interface():
    assert probe.parse_interface(IP_ROUTE) == "eth1"
    assert probe.parse_interface("172.24.0.2 dev eth0 src 172.24.0.3") == "eth0"
    assert probe.parse_interface("172.24.0.2 via 10.0.0.1 dev eth2") == "eth2"
    assert probe.parse_interface("") is None
    assert probe.parse_interface("172.24.0.2 via 10.0.0.1") is None
    assert probe.parse_interface("dev") is None


def test_find_repo_root(tmp_path):
    (tmp_path / "docker").mkdir()
    (tmp_path / "docker" / "compose.yaml").write_text("services: {}\n", encoding="utf-8")
    nested = tmp_path / "a" / "b"
    nested.mkdir(parents=True)
    assert probe.find_repo_root(nested) == tmp_path
    assert probe.find_repo_root(Path(tmp_path.anchor)) is None
