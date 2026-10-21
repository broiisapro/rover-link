"""The scripted demo storyline (FR-1.21).

A fake runner records every call, so the tests cover the phase order, the
scaled durations, the recording mode resolution and the cleanup on failure
without Docker; the real stack is exercised by checkpoint 2 and the console
script.
"""

from __future__ import annotations

from pathlib import Path

import pytest
from rover_link_harness.compose import ComposeError
from rover_link_harness.demo import (
    DEMO_MATRIX,
    ComposeDemoIO,
    DemoError,
    DemoPhase,
    DemoScenario,
    PhaseStep,
    load_scenario,
    main,
    resolve_mode,
    run_storyline,
    scale_durations,
)
from rover_link_harness.schemas import ConditionParams

REPO_ROOT = Path(__file__).resolve().parents[2]
SCENARIO = REPO_ROOT / DEMO_MATRIX


class FakeIO:
    """Records the storyline calls and writes a stand-in recording."""

    def __init__(self, *, size_bytes: int = 1024, fail_at: str | None = None) -> None:
        self.calls: list[tuple[str, object]] = []
        self.size_bytes = size_bytes
        self.fail_at = fail_at
        self.cleared = False

    def _maybe_fail(self, name: str) -> None:
        if self.fail_at == name:
            raise ComposeError(f"{name} failed")

    def start(self, rerun_mode: str) -> None:
        self.calls.append(("start", rerun_mode))
        self._maybe_fail("start")

    def apply(self, params: ConditionParams) -> None:
        self.calls.append(("apply", params))
        self._maybe_fail("apply")

    def clear(self) -> None:
        self.calls.append(("clear", None))
        self.cleared = True

    def sleep(self, seconds: float) -> None:
        self.calls.append(("sleep", seconds))

    def stop(self) -> None:
        self.calls.append(("stop", None))

    def collect(self, destination: Path) -> Path:
        self.calls.append(("collect", destination))
        self._maybe_fail("collect")
        destination.parent.mkdir(parents=True, exist_ok=True)
        destination.write_bytes(b"\x00" * self.size_bytes)
        return destination

    def named(self, name: str) -> list[object]:
        return [value for call, value in self.calls if call == name]


class FakeBackend:
    """Stands in for the netem backend; records clear/apply order."""

    name = "fake"

    def __init__(self) -> None:
        self.calls: list[tuple[str, object]] = []

    def interface(self, side: str) -> str:
        return f"eth-{side}"

    def apply(self, params: ConditionParams) -> object:
        self.calls.append(("apply", params))
        return object()

    def clear(self) -> None:
        self.calls.append(("clear", None))


class FakeCompose:
    """Just enough of Compose for an I/O object that is never started."""

    def __init__(self, repo_root: Path) -> None:
        self.repo_root = repo_root
        self.env: dict[str, str] = {}

    def exec_in(self, side: str, argv: list[str]) -> object:
        raise AssertionError("the fake backend must not shell out")


def scenario() -> DemoScenario:
    return load_scenario(SCENARIO)


def test_demo_matrix_is_four_phases_ending_clean() -> None:
    demo = scenario()

    assert [phase.id for phase in demo.phases] == ["clean", "loss", "capped", "recovery"]
    assert demo.rerun_mode == "save"
    assert demo.profiles == ["tuned"]
    assert sum(phase.seconds for phase in demo.phases) == demo.duration_s
    assert demo.phases[1].loss_pct == 20
    assert demo.phases[2].rate_kbit == 500
    assert demo.phases[2].loss_pct == 5
    assert demo.phases[-1].loss_pct == 0 and demo.phases[-1].rate_kbit is None


def test_demo_matrix_rejects_a_broken_duration(tmp_path: Path) -> None:
    text = SCENARIO.read_text().replace("    seconds: 20\n", "    seconds: 25\n", 1)
    broken = tmp_path / "demo.yaml"
    broken.write_text(text)

    with pytest.raises(Exception, match=r"add up to 65 s"):
        load_scenario(broken)


def test_demo_matrix_rejects_a_zero_length_phase(tmp_path: Path) -> None:
    text = SCENARIO.read_text().replace("    seconds: 10\n", "    seconds: 0\n", 1)
    broken = tmp_path / "demo.yaml"
    broken.write_text(text)

    with pytest.raises(Exception, match="positive number of seconds"):
        load_scenario(broken)


@pytest.mark.parametrize(
    ("duration", "expected"),
    [(60, [10.0, 20.0, 20.0, 10.0]), (30, [5.0, 10.0, 10.0, 5.0]), (12, [2.0, 4.0, 4.0, 2.0])],
)
def test_scaled_durations_keep_the_total_and_the_ratios(
    duration: int, expected: list[float]
) -> None:
    steps = scale_durations(scenario().phases, duration)

    assert [step.seconds for step in steps] == expected
    assert sum(step.seconds for step in steps) == duration


def test_scaled_durations_absorb_rounding_in_the_last_phase() -> None:
    phases = [
        DemoPhase.model_validate({"id": f"p{index}", "seconds": 1, "delay_ms": 0})
        for index in range(3)
    ]

    steps = scale_durations(phases, 10)

    assert [step.seconds for step in steps] == [3.3, 3.3, 3.4]
    assert sum(step.seconds for step in steps) == pytest.approx(10.0)


def test_scaled_durations_reject_an_impossible_duration() -> None:
    phases = scenario().phases

    with pytest.raises(DemoError, match="at least one second per phase"):
        scale_durations(phases, len(phases))
    with pytest.raises(DemoError, match="positive"):
        scale_durations(phases, 0)


@pytest.mark.parametrize(
    ("scenario_mode", "env", "expected"),
    [
        ("save", {}, "save"),
        ("save", {"RL_RERUN_MODE": "both"}, "both"),
        ("save", {"RL_RERUN_MODE": "BOTH"}, "both"),
        ("both", {"RL_RERUN_MODE": "save"}, "save"),
    ],
)
def test_resolve_mode_prefers_the_environment(
    scenario_mode: str, env: dict[str, str], expected: str
) -> None:
    assert resolve_mode(scenario_mode, env) == expected


@pytest.mark.parametrize("mode", ["off", "connect"])
def test_resolve_mode_refuses_runs_without_a_recording(mode: str) -> None:
    with pytest.raises(DemoError, match="must be save or both"):
        resolve_mode("save", {"RL_RERUN_MODE": mode})


def test_storyline_applies_every_phase_in_order(tmp_path: Path) -> None:
    steps = scale_durations(scenario().phases, 60)
    io = FakeIO()

    result = run_storyline(io, steps, tmp_path / "demo.rrd", rerun_mode="save")

    assert [call for call, _ in io.calls[:1]] == ["start"]
    applies = io.named("apply")
    assert [params.loss_pct for params in applies] == [0.0, 20.0, 5.0, 0.0]
    assert [params.delay_ms for params in applies] == [50, 100, 100, 50]
    assert applies[2].rate_kbit == 500 and applies[0].rate_kbit is None
    assert io.named("sleep") == [10.0, 20.0, 20.0, 10.0]
    assert io.cleared is True
    assert io.calls[-2][0] == "stop" and io.calls[-1][0] == "collect"
    assert result.path == tmp_path / "demo.rrd"
    assert result.size_bytes == 1024
    assert result.wall_s >= 0


def test_storyline_clears_the_impairment_before_stopping(tmp_path: Path) -> None:
    io = FakeIO()

    run_storyline(io, scale_durations(scenario().phases, 10), tmp_path / "d.rrd", rerun_mode="both")

    order = [call for call, _ in io.calls]
    assert order.index("clear") < order.index("stop") < order.index("collect")


def test_storyline_stops_the_stack_when_a_phase_fails(tmp_path: Path) -> None:
    io = FakeIO(fail_at="apply")

    with pytest.raises(ComposeError, match="apply failed"):
        run_storyline(
            io,
            scale_durations(scenario().phases, 10),
            tmp_path / "d.rrd",
            rerun_mode="save",
        )

    assert "stop" in [call for call, _ in io.calls]
    assert "collect" not in [call for call, _ in io.calls]


def test_storyline_warns_when_the_recording_is_over_budget(
    tmp_path: Path, capsys: pytest.CaptureFixture[str]
) -> None:
    io = FakeIO(size_bytes=26 * 1024 * 1024)

    result = run_storyline(
        io, scale_durations(scenario().phases, 10), tmp_path / "d.rrd", rerun_mode="save"
    )

    assert result.size_bytes == 26 * 1024 * 1024
    assert "DEMO WARNING" in capsys.readouterr().err


def test_main_prints_the_phases_and_writes_the_recording(
    tmp_path: Path, capsys: pytest.CaptureFixture[str]
) -> None:
    io = FakeIO()
    destination = tmp_path / "results" / "demo.rrd"

    code = main(
        duration=30,
        rrd=str(destination),
        scenario=SCENARIO,
        io=io,
        env={"RL_RERUN_MODE": "save"},
    )

    assert code == 0
    out = capsys.readouterr().out
    assert "DEMO PHASE 1/4 at +" in out and "clean: 5 s" in out
    assert "DEMO PHASE 2/4" in out and "loss=20%" in out
    assert "DEMO PHASE 3/4" in out and "rate=500kbit" in out
    assert "DEMO PHASE 4/4" in out and "recovery: 5 s" in out
    assert "DEMO COMPLETE:" in out and str(destination) in out
    assert destination.is_file()


def test_main_rejects_a_duration_shorter_than_the_phases(tmp_path: Path) -> None:
    io = FakeIO()

    with pytest.raises(DemoError, match="at least one second per phase"):
        main(duration=3, rrd=str(tmp_path / "d.rrd"), scenario=SCENARIO, io=io, env={})

    assert io.calls == []


def test_main_honours_the_environment_mode_over_the_matrix(tmp_path: Path) -> None:
    io = FakeIO()

    main(
        duration=30,
        rrd=str(tmp_path / "d.rrd"),
        scenario=SCENARIO,
        io=io,
        env={"RL_RERUN_MODE": "both"},
    )

    assert io.named("start") == ["both"]


def test_demo_phase_defaults_come_from_the_condition_schema() -> None:
    phase = DemoPhase.model_validate({"id": "x", "seconds": 1, "loss_pct": 10, "delay_ms": 100})

    params = phase.params()

    assert params == ConditionParams(
        loss_pct=10.0,
        loss_model="bernoulli",
        ge=None,
        delay_ms=100,
        jitter_ms=0,
        rate_kbit=None,
        limit_pkts=None,
    )


def test_compose_io_resets_the_qdisc_before_each_phase() -> None:
    backend = FakeBackend()
    io = ComposeDemoIO(compose=FakeCompose(Path("/tmp")), backend=backend, run_id="demo-test")

    io.apply(scenario().phases[0].params())

    assert [call for call, _ in backend.calls] == ["clear", "apply"]


def test_phase_step_label_reads_like_the_printed_timeline() -> None:
    step = PhaseStep(phase=scenario().phases[2], seconds=20.0)

    assert step.label().startswith("capped: 20 s, delay=100ms loss=5% rate=500kbit")
