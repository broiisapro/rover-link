"""Two radios with an impairment each, and changes to them during a cell."""

from __future__ import annotations

import json
import subprocess
from pathlib import Path

import pytest
import yaml
from rover_link_harness import conditions, sweep
from rover_link_harness.compose import Compose
from rover_link_harness.impair.base import ImpairError
from rover_link_harness.impair.dual import DualNetemBackend
from rover_link_harness.metrics import summarize_cell
from rover_link_harness.schemas import ConditionJson, ConditionParams
from rover_link_harness.sweep import expand_cells, load_matrix, run_cells, why_not_done
from test_sweep import ContextFactory

MATRIX = """\
duration_s: 30
warmup_s: 5
conditions:
  - id: outage
    networks:
      radio900: {loss_pct: 1, delay_ms: 30, rate_kbit: 250}
      radio24: {loss_pct: 5, delay_ms: 5, rate_kbit: 10000}
    events:
      - {t_s: 10, network: radio24, action: blackout}
      - {t_s: 20, network: radio24, action: restore}
      - {t_s: 25, network: radio900, action: apply, params: {loss_pct: 9, delay_ms: 60}}
profiles: [tuned-dual]
"""
# Docker numbers interfaces in no fixed order, so the sides differ on purpose.
INTERFACES = {
    "rover": {"radio900": "eth1", "radio24": "eth0"},
    "base": {"radio900": "eth0", "radio24": "eth2"},
}
SLOW = ConditionParams(loss_pct=1, loss_model="bernoulli", delay_ms=30, jitter_ms=0, rate_kbit=250)
FAST = ConditionParams(loss_pct=5, loss_model="bernoulli", delay_ms=5, jitter_ms=0, rate_kbit=10000)


class FakeTc:
    """Queues per side and interface that behave like the real ``tc``.

    Replacing a queue under the handle it already has keeps every clause the new
    command leaves out. Under another handle the new queue takes over at once.
    Deleting one leaves the link without any until the next command.
    """

    def __init__(self) -> None:
        self.queues: dict[tuple[str, str], dict] = {}
        self.bare: list[tuple[str, str]] = []
        self.ignored: set[tuple[str, str]] = set()

    def __call__(self, side, argv):
        def done(stdout="", code=0, stderr=""):
            return subprocess.CompletedProcess(list(argv), code, stdout=stdout, stderr=stderr)

        argv = list(argv)
        if argv[:4] == ["tc", "-j", "qdisc", "show"]:
            queue = self.queues.get((side, argv[5]))
            below = [queue["below"]] if queue and queue["below"] else []
            return done(json.dumps([queue["shown"], *below] if queue else [{"kind": "noqueue"}]))
        assert argv[:2] == ["tc", "qdisc"] and argv[3] == "dev", argv
        action, key, rest = argv[2], (side, argv[4]), argv[5:]
        if action == "del":
            if key not in self.queues:
                return done(code=2, stderr="Error: Cannot delete qdisc with handle of zero.")
            del self.queues[key]
            self.bare.append(key)
            return done()
        if rest[0] == "parent":
            if key in self.ignored:
                return done()
            assert rest[1] == self.queues[key]["handle"] + "1", "below another qdisc"
            spec = dict(zip(rest[5::2], rest[6::2], strict=True))
            rate, burst = int(spec["rate"].removesuffix("kbit")) * 125, int(spec["burst"])
            lat = round((int(spec["limit"]) - burst) / rate * 1e6)
            options = {"rate": rate, "burst": burst, "lat": lat}
            self.queues[key]["below"] = {"kind": "tbf", "parent": rest[1], "options": options}
            return done()
        assert rest[0] == "root"
        handle = rest[2] if rest[1] == "handle" else "8001:"
        clauses = rest[rest.index("netem") + 1 :]
        old = self.queues.get(key)
        if action == "add" and old:
            return done(code=2, stderr="Error: Exclusivity flag on, cannot modify.")
        same = old and old["handle"] == handle
        kept = old["shown"]["options"] if same else {}
        if key not in self.ignored:
            options = {"limit": 1000} | kept | self.options(clauses)
            self.queues[key] = {
                "handle": handle,
                "below": old["below"] if same else None,
                "shown": {"kind": "netem", "root": True, "options": options},
            }
        return done()

    @staticmethod
    def options(clauses):
        shown, words = {}, iter(clauses)
        for word in words:
            value = next(words)
            if word == "delay":
                shown["delay"] = {"delay": float(value.removesuffix("ms")) / 1000, "jitter": 0.0}
            elif word == "loss":
                shown["loss-random"] = {"loss": float(value.removesuffix("%")) / 100}
            elif word == "rate":
                shown["rate"] = {"rate": int(value.removesuffix("kbit")) * 1000 / 8}
            else:
                assert word == "limit", word
                shown["limit"] = int(value)
        return shown

    def loss(self, side, radio):
        queue = self.queues.get((side, INTERFACES[side][radio]))
        return queue and round(queue["shown"]["options"]["loss-random"]["loss"] * 100, 6)


@pytest.fixture
def tc():
    return FakeTc()


@pytest.fixture
def backend(tc):
    return DualNetemBackend(tc, INTERFACES.__getitem__)


def test_each_radio_gets_its_own_impairment_on_both_sides(tc, backend):
    readback = backend.apply({"radio900": SLOW, "radio24": FAST})

    for side in ("rover", "base"):
        assert (tc.loss(side, "radio900"), tc.loss(side, "radio24")) == (1, 5)
        assert set(getattr(readback, side)) == {"radio900", "radio24"}
        netem, queue = getattr(readback, side)["radio900"]
        assert "rate" not in netem["options"]
        assert queue["options"]["rate"] == 250 * 1000 / 8
    assert readback.ok

    backend.clear()
    assert tc.queues == {}


@pytest.mark.parametrize("side", ["rover", "base"])
@pytest.mark.parametrize("radio", ["radio900", "radio24"])
def test_every_interface_is_checked(tc, backend, side, radio):
    """A command that silently does nothing on one of the four must not pass."""
    tc.ignored.add((side, INTERFACES[side][radio]))
    with pytest.raises(ImpairError, match=f"{side} {radio}: .*does not match"):
        backend.apply({"radio900": SLOW, "radio24": FAST})


def test_a_change_touches_one_radio_and_never_leaves_it_bare(tc, backend):
    backend.apply({"radio900": SLOW, "radio24": FAST})
    before = {key: queue for key, queue in tc.queues.items() if key[1] in ("eth1",)}
    tc.bare.clear()

    for params in (sweep.BLACKOUT, FAST, sweep.BLACKOUT, SLOW):
        backend.change("radio24", params)
        assert tc.loss("rover", "radio24") == tc.loss("base", "radio24") == params.loss_pct
        assert tc.loss("rover", "radio900") == 1

    # Between a delete and an add, a blackout would let traffic through.
    assert tc.bare == []
    assert before[("rover", "eth1")] is tc.queues[("rover", "eth1")]


def test_a_change_that_did_not_arrive_is_an_error(tc, backend):
    backend.apply({"radio900": SLOW, "radio24": FAST})
    tc.ignored.add(("base", INTERFACES["base"]["radio24"]))
    with pytest.raises(ImpairError, match="base radio24: .*does not match"):
        backend.change("radio24", sweep.BLACKOUT)


@pytest.mark.parametrize("found", [{"radio900": "eth0"}, {"radio900": "eth0", "radio24": "eth0"}])
def test_two_radios_need_two_interfaces(tc, found):
    backend = DualNetemBackend(tc, lambda side: found)
    with pytest.raises(ImpairError, match="interface"):
        backend.apply({"radio900": SLOW, "radio24": FAST})
    assert tc.queues == {}


# --------------------------------------------------------------- sweep files


def write(tmp_path, change=None) -> Path:
    data = yaml.safe_load(MATRIX)
    if change:
        change(data, data["conditions"][0])
    path = tmp_path / "dual.yaml"
    path.write_text(yaml.safe_dump(data))
    return path


def test_a_condition_can_set_both_radios_and_events(tmp_path):
    (cell,) = expand_cells(load_matrix(write(tmp_path)))
    assert cell.networks == {"radio900": SLOW, "radio24": FAST}
    # The columns of summary.csv describe one link: the one the operator drives over.
    assert cell.params == SLOW
    assert [(e.t_s, e.network, e.action) for e in cell.events] == [
        (10, "radio24", "blackout"),
        (20, "radio24", "restore"),
        (25, "radio900", "apply"),
    ]
    assert cell.events[2].params.loss_pct == 9 and cell.events[2].params.delay_ms == 60


@pytest.mark.parametrize(
    ("change", "message"),
    [
        (lambda m, c: c["networks"].pop("radio24"), "both radios"),
        (lambda m, c: c["networks"].update(radio5={"loss_pct": 1}), "radio5"),
        (lambda m, c: c.update(loss_pct=3), "loss_pct"),
        (lambda m, c: c.pop("networks"), "events need networks"),
        (lambda m, c: m.update(profiles=["tuned"]), "tuned-dual"),
        (lambda m, c: m.update(profiles=["tuned", "tuned-dual"]), "tuned-dual"),
        (lambda m, c: (c.pop("networks"), c.pop("events")), "tuned-dual"),
        (lambda m, c: c["events"][2].update(t_s=31), "at 31 s"),
        (lambda m, c: c["events"][0].update(t_s=21), "order"),
        (lambda m, c: c["events"][0].update(params={"loss_pct": 1}), "params"),
        (lambda m, c: c["events"][2].pop("params"), "params"),
    ],
)
def test_a_condition_that_makes_no_sense_is_refused(tmp_path, change, message):
    with pytest.raises(ValueError, match=message):
        load_matrix(write(tmp_path, change))


# -------------------------------------------------------------------- cells


def without_overlays(runner, seen=None, repo=None):
    """The fake stack only knows commands on the base compose file.

    With ``repo`` it also runs the byte counters, which write one sample.
    """

    def run(cmd, env=None):
        cmd = list(cmd)
        if "python3" in cmd and repo:
            assert cmd[-2:] == [f"{r}={i}" for r, i in INTERFACES[cmd[-10]].items()], cmd
            (repo / cmd[-6].removeprefix("/")).write_text('{"t_ns": 1}\n')
            return subprocess.CompletedProcess(cmd, 0, stdout="", stderr="")
        if cmd[:2] == ["docker", "compose"]:
            overlays = []
            while cmd[6] == "-f":
                overlays.append(Path(cmd[7]).name)
                del cmd[6:8]
            if seen is not None:
                seen.append(overlays)
        return runner(cmd, env)

    return run


class RecordingBackend:
    name = "netem"

    def __init__(self, clock, seconds=0.0) -> None:
        self.clock, self.seconds = clock, seconds
        self.log: list[tuple[int, str, object]] = []

    def apply(self, networks):
        self.log.append((self.clock.now_ns(), "apply", dict(networks)))
        tc = FakeTc()
        return DualNetemBackend(tc, INTERFACES.__getitem__).apply(networks)

    def interfaces(self):
        return {
            (side, radio): name for side in INTERFACES for radio, name in INTERFACES[side].items()
        }

    def change(self, radio, params):
        self.log.append((self.clock.now_ns(), radio, params))
        self.clock.sleep(self.seconds)

    def clear(self):
        self.log.append((self.clock.now_ns(), "clear", None))


@pytest.fixture
def run(tmp_path):
    def build(seconds=0.0, change=None):
        factory = ContextFactory(tmp_path)
        (factory.repo / "docker" / "compose.dual.yaml").write_text("services: {}\n")
        ctx = factory.context()
        ctx.compose.run = without_overlays(factory.runner, repo=factory.repo)
        backend = RecordingBackend(factory.clock, seconds)
        ctx.dual_backend_factory = lambda: backend
        cells = expand_cells(load_matrix(write(tmp_path, change)))
        return ctx, cells, backend

    return build


def test_events_happen_at_their_time_in_the_measured_window(run):
    ctx, cells, backend = run(seconds=0.4)
    assert run_cells(ctx, cells) == 1

    folder = ctx.out_root / cells[0].relpath()
    condition = ConditionJson.model_validate_json((folder / "condition.json").read_bytes())
    warm = condition.t_warm_ns
    changes = [((t - warm) / 1e9, radio, params) for t, radio, params in backend.log[1:-1]]
    assert changes == [
        (10, "radio24", sweep.BLACKOUT),
        (20, "radio24", FAST),  # restore: what the condition says, not a clean link
        (25, "radio900", cells[0].events[2].params),
    ]
    # The window keeps its length, however long the changes take.
    assert condition.t_end_ns - warm == 30 * 10**9
    # Cleared after the window and the grace period: 2 s plus twice the longest delay.
    assert backend.log[-1][0] >= condition.t_end_ns + int(2.12e9)

    # Failover is timed from when the outage really began, so that is recorded.
    lines = (folder / sweep.EVENTS_FILE).read_text().splitlines()
    first = json.loads(lines[0])
    assert (first["network"], first["action"]) == ("radio24", "blackout")
    assert (first["t_begin_ns"] - warm, first["t_done_ns"] - warm) == (10 * 10**9, 104 * 10**8)
    assert len(lines) == 3


def test_a_late_event_fails_the_cell(run, capsys):
    """The cell would not have measured what its condition says."""

    def crowd(matrix, condition):
        condition["events"][1]["t_s"] = 11

    ctx, cells, _ = run(seconds=3, change=crowd)
    assert run_cells(ctx, cells) == 0
    assert "restore of radio24 at 11 s came 2.0 s late" in capsys.readouterr().err


def test_the_cell_records_both_radios_and_resume_compares_them(run):
    ctx, cells, _ = run()
    assert run_cells(ctx, cells) == 1
    folder = ctx.out_root / cells[0].relpath()
    condition = ConditionJson.model_validate_json((folder / "condition.json").read_bytes())
    assert condition.networks == {"radio900": SLOW, "radio24": FAST}
    assert condition.events == cells[0].events
    assert set(condition.readback["base"]) == {"radio900", "radio24"}
    assert condition.profile == "tuned-dual"
    assert why_not_done(ctx, cells[0]) is None

    def other(matrix, changed):
        changed["networks"]["radio24"]["loss_pct"] = 6

    _, (changed,), _ = run(change=other)
    assert why_not_done(ctx, changed) == "it was measured with different settings"

    def later(matrix, changed):
        changed["events"][0]["t_s"] = 12

    _, (changed,), _ = run(change=later)
    assert why_not_done(ctx, changed) == "it was measured with different settings"


def test_the_summary_checks_the_readback_of_every_radio(run):
    ctx, cells, _ = run()
    run_cells(ctx, cells)
    folder = ctx.out_root / cells[0].relpath()
    row = summarize_cell(folder)
    assert row.readback_ok is True
    assert (row.profile, row.loss_pct, row.rate_kbit) == ("tuned-dual", 1, 250)

    path = folder / "condition.json"
    data = json.loads(path.read_text())
    good = json.dumps(data)
    data["readback"]["base"]["radio24"][0]["options"]["loss-random"]["loss"] = 0.0
    path.write_text(json.dumps(data))
    assert summarize_cell(folder).readback_ok is False
    data = json.loads(good)
    del data["readback"]["rover"]["radio900"]
    path.write_text(json.dumps(data))
    assert summarize_cell(folder).readback_ok is False


def test_a_cell_without_byte_counters_fails(run, capsys):
    ctx, cells, _ = run()
    inner = ctx.compose.run

    def silent(cmd, env=None):
        if "python3" in cmd:
            return subprocess.CompletedProcess(cmd, 0, stdout="", stderr="")
        return inner(cmd, env)

    ctx.compose.run = silent
    assert run_cells(ctx, cells) == 0
    assert "byte counters on rover recorded nothing" in capsys.readouterr().err


# ------------------------------------------------------- overlays and commands


def run_main(factory, matrix: Path, tmp_path, **options):
    return sweep.main(
        action="sweep",
        run=factory.runner,
        repo_root=factory.repo,
        env=options.pop("env", factory.compose.env),
        clock=factory.clock,
        backend=factory.backend,
        collector_factory=factory.collector_factory,
        git_sha="deadbeef",
        matrix=str(matrix),
        out=str(tmp_path / "out"),
        **options,
    )


def test_a_sweep_runs_on_the_compose_files_it_was_given(tmp_path):
    factory = ContextFactory(tmp_path)
    (factory.repo / "docker" / "more.yaml").write_text("services: {}\n")
    matrix = tmp_path / "matrix.yaml"
    matrix.write_text("duration_s: 8\nconditions: [{id: c}]\nprofiles: [tuned]\n")
    seen = []
    factory.runner = without_overlays(factory.runner, seen)
    assert run_main(factory, matrix, tmp_path, compose_files=["docker/more.yaml"]) == 0
    assert seen and all(overlays == ["more.yaml"] for overlays in seen)


def test_the_recorded_image_is_the_one_the_rover_runs(tmp_path):
    """An overlay can add services with other images, which sort before ours."""
    asked = []

    def run(cmd, env=None):
        cmd = list(cmd)
        if "config" in cmd:
            services = cmd[cmd.index("--images") + 1 :]
            names = "rover-link:dev\n" if services == ["rover"] else "another:1\nrover-link:dev\n"
            return subprocess.CompletedProcess(cmd, 0, stdout=names, stderr="")
        asked.append(cmd[3])
        return subprocess.CompletedProcess(cmd, 0, stdout="sha256:x\n", stderr="")

    (tmp_path / "docker").mkdir()
    (tmp_path / "docker" / "compose.yaml").write_text("services: {}\n")
    compose = Compose(run=run, repo_root=tmp_path, env={})
    assert sweep.default_image_id(run, {}, compose) == "sha256:x"
    assert asked == ["rover-link:dev"]


def two_radio_stack(tmp_path, monkeypatch, tc, two=True):
    (tmp_path / "docker").mkdir()
    (tmp_path / "docker" / "compose.yaml").write_text("services: {}\n")
    single = {"rover": "eth0", "base": "eth0"}

    def exec_in(self, side, argv):
        argv = list(argv)
        if argv[:2] == ["getent", "hosts"]:
            known = two or "radio" not in argv[2]
            address = "172.25.0.2" if argv[2].endswith("radio24") else "172.24.0.2"
            out = f"{address} {argv[2]}\n" if known else ""
            return subprocess.CompletedProcess(argv, 0 if known else 2, stdout=out, stderr="")
        if argv[:2] == ["ip", "-o"]:
            out = f"172.24.0.2 dev {single[side]} src 172.24.0.3\n"
            return subprocess.CompletedProcess(argv, 0, stdout=out, stderr="")
        return tc(side, argv)

    monkeypatch.setattr(Compose, "exec_in", exec_in)
    monkeypatch.setattr(
        Compose, "radio_interfaces", lambda self, side: INTERFACES[side], raising=False
    )


def test_clear_cleans_every_interface_of_two_radios(tmp_path, monkeypatch, tc, backend, capsys):
    two_radio_stack(tmp_path, monkeypatch, tc)
    backend.apply({"radio900": SLOW, "radio24": FAST})
    assert conditions.main(action="clear", repo_root=tmp_path, env={}) == 0
    assert tc.queues == {}
    assert "radio900 and radio24" in capsys.readouterr().out


def test_one_condition_for_two_radios_is_refused(tmp_path, monkeypatch, tc):
    """It would reach only the radio that the name of the other side points to."""
    two_radio_stack(tmp_path, monkeypatch, tc)
    with pytest.raises(ValueError, match="two radios"):
        conditions.main(action="apply", repo_root=tmp_path, env={}, loss=5.0, delay=50)
    assert tc.queues == {}


def test_one_radio_works_as_before(tmp_path, monkeypatch, tc, capsys):
    two_radio_stack(tmp_path, monkeypatch, tc, two=False)
    assert conditions.main(action="apply", repo_root=tmp_path, env={}, loss=5.0, delay=50) == 0
    assert set(tc.queues) == {("rover", "eth0"), ("base", "eth0")}
    assert "APPLIED: delay=50ms loss=5% (rover=eth0 base=eth0)" in capsys.readouterr().out
    assert conditions.main(action="clear", repo_root=tmp_path, env={}) == 0
    assert tc.queues == {}
