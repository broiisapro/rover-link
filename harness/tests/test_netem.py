"""netem builder, readback parsing and backend tests (no Docker)."""

from __future__ import annotations

import json
import subprocess
from pathlib import Path

import pytest
from rover_link_harness.impair.base import ImpairError
from rover_link_harness.impair.netem import (
    NetemBackend,
    build_netem_args,
    build_queue_args,
    default_limit,
    parse_interface,
    parse_readback,
    queue_bytes,
    readback_matches,
)
from rover_link_harness.schemas import ConditionParams, GEParams
from rover_link_harness.sweep import load_matrix

FIXTURES = Path(__file__).parent / "fixtures" / "tc"
FULL_SWEEP = Path(__file__).resolve().parents[2] / "configs" / "sweeps" / "full.yaml"

IP_ROUTE = "172.24.0.2 dev eth1 src 172.24.0.3 uid 0 \n    cache\n"
GETENT = "172.24.0.2      base\n"


def params(**overrides) -> ConditionParams:
    base: dict = {
        "loss_pct": 1.0,
        "loss_model": "bernoulli",
        "delay_ms": 100,
        "jitter_ms": 0,
        "rate_kbit": 1000,
        "limit_pkts": 20,
    }
    base.update(overrides)
    return ConditionParams(**base)


def load_fixture(name: str) -> list:
    return json.loads((FIXTURES / name).read_text(encoding="utf-8"))


def _completed(argv, returncode=0, stdout="", stderr=""):
    return subprocess.CompletedProcess(list(argv), returncode, stdout=stdout, stderr=stderr)


class FakeContainerExec:
    """In-container command runner for tests."""

    def __init__(
        self,
        *,
        tc_readback: str = "[]",
        tc_readback_by_side: dict[str, str] | None = None,
        replace_ok: bool = True,
        replace_error: str = "",
        getent_ok: bool = True,
        del_ok: bool = True,
        del_error: str = "",
    ) -> None:
        self.calls: list[tuple[str, list[str]]] = []
        self.tc_readback = tc_readback
        self.tc_readback_by_side = tc_readback_by_side or {}
        self.replace_ok = replace_ok
        self.replace_error = replace_error
        self.getent_ok = getent_ok
        self.del_ok = del_ok
        self.del_error = del_error

    def __call__(self, side: str, argv):
        commands = list(argv)
        self.calls.append((side, commands))
        if commands[:2] == ["getent", "hosts"]:
            if not self.getent_ok:
                return _completed(commands, returncode=2, stderr="not found")
            return _completed(commands, stdout=f"{GETENT.split()[0]}      {commands[2]}\n")
        if commands[:4] == ["ip", "-o", "route", "get"]:
            return _completed(commands, stdout=IP_ROUTE)
        if commands[:3] == ["tc", "qdisc", "replace"]:
            raise AssertionError("apply must rebuild the qdisc, not replace it")
        if commands[:3] == ["tc", "qdisc", "add"]:
            if not self.replace_ok:
                return _completed(commands, returncode=2, stderr=self.replace_error)
            return _completed(commands)
        if commands[:4] == ["tc", "-j", "qdisc", "show"]:
            stdout = self.tc_readback_by_side.get(side, self.tc_readback)
            return _completed(commands, stdout=stdout)
        if commands[:3] == ["tc", "qdisc", "del"]:
            if not self.del_ok:
                return _completed(commands, returncode=2, stderr=self.del_error)
            return _completed(commands)
        raise AssertionError(f"unexpected command: {(side, commands)}")

    def called(self, fragment: str) -> bool:
        needle = fragment.split()
        return any(
            len(commands) >= len(needle) and commands[-len(needle) :] == needle
            for _, commands in self.calls
        )


def test_rate_units_are_kbit():
    args = build_netem_args(params(rate_kbit=1000))
    assert "rate" in args
    index = args.index("rate")
    assert args[index + 1] == "1000kbit"
    joined = " ".join(args)
    assert "kbps" not in joined
    assert "kbit" in joined


def test_rate_units_readback_conversion():
    readback = parse_readback(load_fixture("netem_delay_loss_rate.json"))
    assert readback["rate_kbit"] == pytest.approx(1000.0)
    assert readback_matches(params(), load_fixture("netem_delay_loss_rate.json"))


def test_gemodel_args():
    cond = params(
        loss_pct=10.0,
        loss_model="gemodel",
        ge=GEParams(p=0.01, r=0.1, h=0.3, k=0.999),
        delay_ms=100,
        jitter_ms=10,
        rate_kbit=2000,
        limit_pkts=None,
    )
    args = build_netem_args(cond)
    assert args == [
        "delay",
        "100ms",
        "10ms",
        "distribution",
        "normal",
        "loss",
        "gemodel",
        "1%",
        "10%",
        "70%",
        "0.1%",
        "limit",
        "10000",
    ]
    assert build_queue_args(cond)[:3] == ["tbf", "rate", "2000kbit"]


@pytest.mark.parametrize("condition_id", ["ge10_b4_d100_r2000", "ge10_b8_d100_r2000"])
def test_bursty_sweep_conditions_survive_the_readback(condition_id):
    matrix = load_matrix(FULL_SWEEP)
    cond = next(c for c in matrix.conditions if c.id == condition_id).to_params()
    result = NetemBackend(StatefulTcExec()).apply(cond)
    assert result.ok


def test_gemodel_readback_matches_fixture():
    cond = params(
        loss_pct=10.0,
        loss_model="gemodel",
        ge=GEParams(p=0.01, r=0.1, h=0.3, k=0.999),
        delay_ms=100,
        jitter_ms=10,
        rate_kbit=2000,
        limit_pkts=25,
    )
    readback = load_fixture("netem_gemodel.json")
    assert readback_matches(cond, readback)


def test_gemodel_needs_parameters():
    cond = params(loss_pct=10.0, loss_model="gemodel")
    with pytest.raises(ImpairError):
        build_netem_args(cond)


def test_limit_default():
    assert default_limit(2000) == 17
    assert default_limit(1000) == 10
    assert default_limit(4000) == 34
    assert default_limit(500) == 10
    assert default_limit(0) is None
    assert default_limit(None) is None


def test_limit_in_builder_only_when_asked_for():
    explicit = build_netem_args(params(rate_kbit=2000, limit_pkts=20))
    assert explicit[explicit.index("limit") + 1] == "20"
    no_rate = build_netem_args(params(rate_kbit=None, limit_pkts=None))
    assert "limit" not in no_rate


CAPPED = {"delay_ms": 100, "loss_pct": 5.0, "rate_kbit": 2000, "limit_pkts": None}


def test_the_queue_holds_bytes_and_not_the_packets_under_way():
    # netem's own limit also counts packets that only wait out their delay: 10
    # of them at 300 ms are 33 packets a second, however small they are.
    args = build_netem_args(params(**CAPPED))
    assert args == ["delay", "100ms", "loss", "5%", "limit", "10000"]
    assert build_queue_args(params(**CAPPED)) == (
        ["tbf", "rate", "2000kbit", "burst", "1600", "limit", "25738"]
    )
    # The size is unchanged: 100 ms, and at least ten full packets.
    assert [queue_bytes(rate) // 1514 for rate in (500, 1000, 2000, 4000)] == [10, 10, 17, 34]


def test_no_separate_queue_without_a_rate_or_with_an_explicit_limit():
    assert build_queue_args(params(rate_kbit=None, limit_pkts=None)) is None
    assert build_queue_args(params(rate_kbit=2000, limit_pkts=20)) is None


def test_the_byte_queue_is_read_back():
    readback = load_fixture("netem_with_byte_queue.json")
    parsed = parse_readback(readback)
    assert (parsed["rate_kbit"], parsed["queue_bytes"]) == (2000, 25738)
    assert readback_matches(params(**CAPPED), readback)
    assert readback_matches(params(**CAPPED), parsed)
    assert not readback_matches(params(**CAPPED | {"rate_kbit": 1000}), readback)
    assert not readback_matches(params(**CAPPED | {"rate_kbit": None}), readback)
    assert not readback_matches(params(**CAPPED | {"limit_pkts": 17}), readback)


def test_a_wrong_or_missing_queue_is_a_mismatch():
    netem, queue = load_fixture("netem_with_byte_queue.json")
    assert not readback_matches(params(**CAPPED), [netem])
    longer = queue | {"options": queue["options"] | {"lat": 200000}}
    assert not readback_matches(params(**CAPPED), [netem, longer])
    # What cells were measured with before: it dropped packets below the rate.
    options = netem["options"] | {"rate": {"rate": 250000}, "limit": 17}
    assert not readback_matches(params(**CAPPED), [netem | {"options": options}])


def test_readback_mismatch_raises():
    cond = params()
    runner = FakeContainerExec(tc_readback=(FIXTURES / "netem_gemodel.json").read_text())
    backend = NetemBackend(runner)
    with pytest.raises(ImpairError) as excinfo:
        backend.apply(cond)
    assert "does not match" in str(excinfo.value)


def test_readback_mismatch_on_rate():
    cond = params(rate_kbit=500)
    readback = load_fixture("netem_delay_loss_rate.json")
    assert not readback_matches(cond, readback)


def test_readback_tolerances():
    readback = load_fixture("netem_delay_loss_rate.json")
    assert readback_matches(params(delay_ms=100), readback)
    assert not readback_matches(params(delay_ms=101), readback)
    assert readback_matches(params(loss_pct=1.0005), readback)
    assert not readback_matches(params(loss_pct=1.01), readback)
    assert readback_matches(params(rate_kbit=1000), readback)
    assert not readback_matches(params(rate_kbit=1001), readback)


def test_readback_no_qdisc_is_mismatch():
    noqueue = load_fixture("noqueue.json")
    parsed = parse_readback(noqueue)
    assert parsed["present"] is False
    assert not readback_matches(params(), noqueue)
    assert not readback_matches(params(), [])


def test_readback_accepts_normalized_dict():
    readback = parse_readback(load_fixture("netem_delay_loss_rate.json"))
    assert readback_matches(params(), readback)


def test_parse_readback_defaults_for_bare_netem():
    bare = [
        {
            "kind": "netem",
            "handle": "8001:",
            "root": True,
            "options": {"limit": 1000, "ecn": False, "gap": 0},
        }
    ]
    parsed = parse_readback(bare)
    assert parsed["present"] is True
    assert parsed["delay_ms"] == 0.0
    assert parsed["jitter_ms"] == 0.0
    assert parsed["loss_model"] == "bernoulli"
    assert parsed["loss_pct"] == 0.0
    assert parsed["rate_kbit"] is None
    assert readback_matches(params(delay_ms=0, loss_pct=0.0, rate_kbit=None, limit_pkts=None), bare)


def test_parse_interface():
    assert parse_interface(IP_ROUTE) == "eth1"
    assert parse_interface("172.24.0.2 dev eth0 src 172.24.0.3") == "eth0"
    assert parse_interface("172.24.0.2 via 10.0.0.1 dev eth2") == "eth2"
    assert parse_interface("") is None
    assert parse_interface("172.24.0.2 via 10.0.0.1") is None
    assert parse_interface("dev") is None


def test_apply_commands_exact():
    runner = FakeContainerExec(tc_readback=(FIXTURES / "netem_delay_loss_rate.json").read_text())
    backend = NetemBackend(runner)
    readback = backend.apply(params())
    expected = [
        "tc",
        "qdisc",
        "add",
        "dev",
        "eth1",
        "root",
        "handle",
        "1:",
        "netem",
        "delay",
        "100ms",
        "loss",
        "1%",
        "rate",
        "1000kbit",
        "limit",
        "20",
    ]
    for side in ("rover", "base"):
        assert (side, expected) in runner.calls
        assert (side, ["tc", "qdisc", "del", "dev", "eth1", "root"]) in runner.calls
        assert (side, ["tc", "-j", "qdisc", "show", "dev", "eth1"]) in runner.calls
    assert readback.ok is True
    assert readback.rover == load_fixture("netem_delay_loss_rate.json")


class StatefulTcExec:
    """Fake ``exec_in`` that keeps one root netem qdisc per side.

    ``tc qdisc replace`` merges the new clauses into the existing qdisc and
    keeps every clause the command omits: this is the behaviour the real
    kernel showed and the reason ``apply`` rebuilds the qdisc. ``tc qdisc
    add`` starts from an empty specification and ``del`` removes it.
    """

    def __init__(self) -> None:
        self.calls: list[tuple[str, list[str]]] = []
        self.qdiscs: dict[str, dict] = {}
        self.queues: dict[str, list] = {}

    @staticmethod
    def _parse(args: list[str]) -> dict:
        options: dict = {}
        index = 0
        while index < len(args):
            clause = args[index]
            if clause == "delay":
                milliseconds = float(args[index + 1].removesuffix("ms"))
                options["delay"] = {"delay": milliseconds / 1000.0}
                index += 2
                if index < len(args) and args[index].endswith("ms"):
                    options["delay"]["jitter"] = float(args[index].removesuffix("ms")) / 1000.0
                    index += 3  # jitter, distribution, normal
            elif clause == "loss":
                if args[index + 1] == "gemodel":
                    # tc reads a loss number as a percentage, with or without "%".
                    p, r, h, k = (
                        float(value.rstrip("%")) / 100.0 for value in args[index + 2 : index + 6]
                    )
                    options["loss-gemodel"] = {"p": p, "r": r, "1-h": h, "1-k": k}
                    index += 6
                else:
                    options["loss-random"] = {"loss": float(args[index + 1].rstrip("%")) / 100.0}
                    index += 2
            elif clause == "rate":
                options["rate"] = {
                    "rate": float(args[index + 1].removesuffix("kbit")) * 1000.0 / 8.0
                }
                index += 2
            elif clause == "limit":
                options["limit"] = int(args[index + 1])
                index += 2
            else:
                raise AssertionError(f"unexpected netem clause: {clause}")
        return options

    def _readback(self, side: str) -> str:
        options = self.qdiscs.get(side)
        if options is None:
            return "[]"
        netem = {"kind": "netem", "handle": "1:", "root": True, "options": options}
        return json.dumps([netem, *self.queues.get(side, [])])

    def __call__(self, side: str, argv):
        commands = list(argv)
        self.calls.append((side, commands))
        if commands[:2] == ["getent", "hosts"]:
            return _completed(commands, stdout=GETENT)
        if commands[:4] == ["ip", "-o", "route", "get"]:
            return _completed(commands, stdout=IP_ROUTE)
        if commands[5:6] == ["parent"]:
            assert side in self.qdiscs, "a queue needs its netem first"
            assert commands[3:9] == ["dev", "eth1", "parent", "1:1", "handle", "10:"]
            spec = dict(zip(commands[10::2], commands[11::2], strict=True))
            rate = float(spec["rate"].removesuffix("kbit")) * 125
            burst = int(spec["burst"])
            lat = round((int(spec["limit"]) - burst) / rate * 1e6)
            options = {"rate": rate, "burst": burst, "lat": lat}
            self.queues[side] = [{"kind": "tbf", "parent": "1:1", "options": options}]
            return _completed(commands)
        if commands[:3] in (["tc", "qdisc", "add"], ["tc", "qdisc", "replace"]):
            new = self._parse(commands[commands.index("netem") + 1 :])
            if commands[2] == "replace" and side in self.qdiscs:
                self.qdiscs[side].update(new)
            else:
                self.qdiscs[side] = new
            return _completed(commands)
        if commands[:3] == ["tc", "qdisc", "del"]:
            if side not in self.qdiscs:
                return _completed(
                    commands, returncode=2, stderr="RTNETLINK answers: No such file or directory\n"
                )
            del self.qdiscs[side]
            self.queues.pop(side, None)
            return _completed(commands)
        if commands[:4] == ["tc", "-j", "qdisc", "show"]:
            return _completed(commands, stdout=self._readback(side))
        raise AssertionError(f"unexpected command: {(side, commands)}")


def test_apply_clears_clauses_the_new_condition_omits():
    runner = StatefulTcExec()
    backend = NetemBackend(runner)

    backend.apply(params(rate_kbit=500, loss_pct=0.0, limit_pkts=None))
    assert runner.queues["rover"][0]["options"]["rate"] == 62500.0

    backend.apply(params(rate_kbit=None, loss_pct=5.0, limit_pkts=None))

    for side in ("rover", "base"):
        assert side not in runner.queues
        assert "rate" not in runner.qdiscs[side]
        assert "limit" not in runner.qdiscs[side]
        assert runner.qdiscs[side]["loss-random"] == {"loss": 0.05}
    assert readback_matches(
        params(rate_kbit=None, loss_pct=5.0, limit_pkts=None), json.loads(runner._readback("rover"))
    )


def test_apply_reports_command_failure():
    runner = FakeContainerExec(replace_error="RTNETLINK answers: Operation not permitted\n")
    runner.replace_ok = False
    backend = NetemBackend(runner)
    with pytest.raises(ImpairError) as excinfo:
        backend.apply(params())
    assert "Operation not permitted" in str(excinfo.value)


def test_interface_resolution_failure():
    runner = FakeContainerExec(getent_ok=False)
    backend = NetemBackend(runner)
    with pytest.raises(ImpairError) as excinfo:
        backend.apply(params())
    assert "getent hosts" in str(excinfo.value)


def test_clear_ignores_missing_qdisc():
    runner = FakeContainerExec(
        del_ok=False,
        del_error="RTNETLINK answers: No such file or directory\n",
    )
    backend = NetemBackend(runner)
    backend.clear()
    assert runner.called("tc qdisc del dev eth1 root")


def test_clear_raises_on_other_errors():
    runner = FakeContainerExec(
        del_ok=False,
        del_error="RTNETLINK answers: Operation not permitted\n",
    )
    backend = NetemBackend(runner)
    with pytest.raises(ImpairError):
        backend.clear()


def test_probe():
    runner = FakeContainerExec()
    backend = NetemBackend(runner)
    result = backend.probe()
    assert result.available is True
    assert runner.called("tc qdisc add dev eth1 root netem delay 1ms")
