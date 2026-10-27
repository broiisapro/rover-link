"""Apply/clear tests with a fake backend and a fake command runner."""

from __future__ import annotations

import subprocess
from pathlib import Path

import pytest
from rover_link_harness import conditions
from rover_link_harness.schemas import ConditionParams


def _completed(argv, returncode=0, stdout="", stderr=""):
    return subprocess.CompletedProcess(list(argv), returncode, stdout=stdout, stderr=stderr)


class FakeBackend:
    name = "fake"

    def __init__(self) -> None:
        self.applied: list[ConditionParams] = []
        self.cleared = 0

    def probe(self):
        raise NotImplementedError

    def apply(self, cond: ConditionParams):
        self.applied.append(cond)
        from rover_link_harness.schemas import Readback

        return Readback(rover=[], base=[], ok=True)

    def clear(self) -> None:
        self.cleared += 1

    def interface(self, side: str) -> str:
        return f"eth-{side}"


class FakeRunner:
    """Compose runner whose containers report a matching netem readback."""

    def __init__(self, readback: str) -> None:
        self.readback = readback
        self.calls: list[tuple[list[str], dict | None]] = []

    def __call__(self, cmd, env=None):
        commands = list(cmd)
        self.calls.append((commands, dict(env) if env is not None else None))
        args = commands[6:]
        if args[:3] == ["exec", "-T", "rover"] or args[:3] == ["exec", "-T", "base"]:
            inner = args[3:]
            if inner[:2] == ["getent", "hosts"]:
                return _completed(commands, stdout="172.24.0.2      base\n")
            if inner[:4] == ["ip", "-o", "route", "get"]:
                return _completed(commands, stdout="172.24.0.2 dev eth1 src 172.24.0.3\n")
            if inner[:3] == ["tc", "qdisc", "replace"] or inner[:3] == ["tc", "qdisc", "add"]:
                return _completed(commands)
            if inner[:3] == ["tc", "qdisc", "del"]:
                return _completed(commands)
            if inner[:4] == ["tc", "-j", "qdisc", "show"]:
                return _completed(commands, stdout=self.readback)
        raise AssertionError(f"unexpected command: {commands}")

    def called(self, fragment: str) -> bool:
        needle = fragment.split()
        for commands, _ in self.calls:
            for index in range(len(commands) - len(needle) + 1):
                if commands[index : index + len(needle)] == needle:
                    return True
        return False


def test_apply_bernoulli(capsys):
    backend = FakeBackend()
    code = conditions.main(
        action="apply",
        backend=backend,
        loss=5.0,
        delay=100,
        jitter=0,
        rate=2000,
        loss_model="bernoulli",
        limit=None,
    )
    assert code == 0
    cond = backend.applied[0]
    assert cond.loss_pct == 5.0
    assert cond.loss_model == "bernoulli"
    assert cond.delay_ms == 100
    assert cond.jitter_ms == 0
    assert cond.rate_kbit == 2000
    assert cond.limit_pkts is None
    out = capsys.readouterr().out
    expected = "APPLIED: delay=100ms loss=5% rate=2000kbit limit=17 (rover=eth-rover base=eth-base)"
    assert out == expected + "\n"


def test_apply_explicit_limit_and_jitter(capsys):
    backend = FakeBackend()
    conditions.main(
        action="apply",
        backend=backend,
        loss=1.5,
        delay=100,
        jitter=10,
        rate=1000,
        loss_model="bernoulli",
        limit=20,
    )
    cond = backend.applied[0]
    assert cond.jitter_ms == 10
    assert cond.limit_pkts == 20
    out = capsys.readouterr().out
    assert "jitter=10ms" in out
    assert "limit=20" in out


def test_apply_gemodel(capsys):
    backend = FakeBackend()
    conditions.main(
        action="apply",
        backend=backend,
        loss=10.0,
        delay=100,
        jitter=0,
        rate=2000,
        loss_model="gemodel",
        ge_p=0.01,
        ge_r=0.1,
        ge_h=0.3,
        ge_k=0.999,
        limit=None,
    )
    cond = backend.applied[0]
    assert cond.ge.p == 0.01
    assert cond.ge.r == 0.1
    assert cond.ge.h == 0.3
    assert cond.ge.k == 0.999
    assert "loss=gemodel(p=0.01,r=0.1,h=0.3,k=0.999)" in capsys.readouterr().out


def test_apply_gemodel_requires_parameters():
    with pytest.raises(ValueError) as excinfo:
        conditions.main(action="apply", backend=FakeBackend(), loss_model="gemodel", loss=10.0)
    assert "requires --ge-p" in str(excinfo.value)


def test_apply_validates_ranges():
    backend = FakeBackend()
    with pytest.raises(ValueError):
        conditions.main(action="apply", backend=backend, loss=150.0)
    with pytest.raises(ValueError):
        conditions.main(action="apply", backend=backend, delay=-1)
    with pytest.raises(ValueError):
        conditions.main(action="apply", backend=backend, rate=-5)
    with pytest.raises(ValueError):
        conditions.main(action="apply", backend=backend, limit=0)
    with pytest.raises(ValueError):
        conditions.main(action="apply", backend=backend, loss_model="linear")


def test_rate_zero_is_no_rate_clause():
    backend = FakeBackend()
    conditions.main(action="apply", backend=backend, rate=0)
    assert backend.applied[0].rate_kbit is None


def test_clear(capsys):
    backend = FakeBackend()
    code = conditions.main(action="clear", backend=backend)
    assert code == 0
    assert backend.cleared == 1
    assert capsys.readouterr().out == "CLEARED: root qdisc removed on both radio interfaces\n"


def test_unknown_action():
    with pytest.raises(ValueError):
        conditions.main(action="sideways", backend=FakeBackend())


def test_apply_through_compose_runner(tmp_path: Path):
    repo = tmp_path / "repo"
    (repo / "docker").mkdir(parents=True)
    (repo / "docker" / "compose.yaml").write_text("services: {}\n", encoding="utf-8")
    readback = (
        '[{"kind":"netem","handle":"8001:","root":true,"options":'
        '{"limit":20,"delay":{"delay":0.1,"jitter":0,"correlation":0},'
        '"loss-random":{"loss":0.05,"correlation":0}}}]'
    )
    runner = FakeRunner(readback)
    code = conditions.main(
        action="apply",
        run=runner,
        repo_root=repo,
        env={"COMPOSE_PROJECT_NAME": "rl-test"},
        loss=5.0,
        delay=100,
        rate=0,
        loss_model="bernoulli",
        limit=20,
    )
    assert code == 0
    assert runner.called("exec -T rover getent hosts base")
    assert runner.called("exec -T rover tc qdisc del dev eth1 root")
    assert runner.called("exec -T rover tc qdisc add dev eth1 root netem")
    assert runner.called("exec -T base tc qdisc del dev eth1 root")
    assert runner.called("exec -T base tc qdisc add dev eth1 root netem")
    assert runner.called("exec -T rover tc -j qdisc show dev eth1")
    assert runner.called("exec -T base tc -j qdisc show dev eth1")
