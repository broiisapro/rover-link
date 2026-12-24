"""``rover-link scenario`` against a simulated rover on a clock that only sleeps move."""

from __future__ import annotations

import json
import re
import subprocess
from pathlib import Path

import pytest
import yaml
from rover_link_harness import scenario
from rover_link_harness.scenario import ScenarioError, load_scenario

ROOT = Path(__file__).resolve().parents[2]
FILE = ROOT / "configs" / "scenarios" / "autonomy_handoff.yaml"
S = 1_000_000_000
START_NS = 1_000 * S


class FakeRover:
    """Drives out at 2 m/s and leaves breadcrumbs up to 50 m from the base.

    After the blackout it drives back, stops and holds, until the operator resumes.
    """

    def __init__(self) -> None:
        self.clock_s = 0.0
        self.speed = 2.0
        self.last_crumb_m = 50.0
        self.way_back_s = 30.0
        self.stops_off_m = 0.4
        self.hold_reason: str | None = "arrived"  # None: it never gets there
        self.return_reason = "link lost"
        self.target_m = self.last_crumb_m
        self.nav_after_s = 5.0
        self.armed = True
        self.arms_after_restore = True
        self.refused_times = 0
        self.resumed_by = "scenario"
        self.after_resume: str | None = "TELEOP"
        self.resumes_by_itself = False
        self.loads: list[float | None] = [1.5, 3.5]  # at the start and at the end
        self.fail: dict[str, Exception] = {}
        self.cut_s: float | None = None
        self.restored_s: float | None = None
        self.resumed_s: float | None = None
        self.calls: list[str] = []

    def _call(self, name: str) -> None:
        self.calls.append(name)
        if name in self.fail:
            raise self.fail[name]

    def _ns(self, seconds: float) -> int:
        return START_NS + round(seconds * S)

    def start(self) -> None:
        self._call("start")

    def nav_active(self) -> bool:
        return self.clock_s >= self.nav_after_s

    def rover_state(self) -> dict[str, str]:
        self.clock_s += 1.0  # asking takes about that long
        if self.cut_s is None:
            x = self.speed * self.clock_s
        elif self.clock_s < self.cut_s + self.way_back_s or self.hold_reason != "arrived":
            x = self.speed * self.cut_s
        else:
            x = self.target_m + self.stops_off_m
        lost = self.cut_s is not None and self.restored_s is None
        armed = self.armed and not lost and (self.restored_s is None or self.arms_after_restore)
        return {"x": str(x), "y": "0.0", "estop_state": "0" if armed else "1"}

    def mode_events(self) -> list[dict]:
        events = [(0.0, "TELEOP", "start", 0.0)]
        if self.cut_s is not None:
            back = self.cut_s + 2.6
            events.append((self.cut_s + 0.6, "LINK_DEGRADED", "no heartbeat", 0.0))
            if self.return_reason == "link lost":
                events.append((back, "AUTONOMY_RETURN", "link lost", self.target_m))
                if self.hold_reason is not None:
                    end = self.cut_s + self.way_back_s
                    events.append((end, "AUTONOMY_HOLD", self.hold_reason, 0.0))
            else:
                events.append((back, "AUTONOMY_HOLD", self.return_reason, 0.0))
        if self.restored_s is not None and self.resumes_by_itself:
            events.append((self.restored_s + 1, "TELEOP", "link is back", 0.0))
        if self.resumed_s is not None and self.after_resume:
            events.append((self.resumed_s, self.after_resume, f"resumed by {self.resumed_by}", 0.0))
        return [
            {"t_ns": self._ns(t), "mode": mode, "reason": why, "target_x": x, "target_y": 0.0}
            for t, mode, why, x in events
            if t <= self.clock_s
        ]

    def breadcrumbs(self) -> list[dict]:
        crumbs = range(0, int(self.last_crumb_m) + 1, 2)
        return [
            {"t_ns": self._ns(x / self.speed), "x": float(x), "y": 0.0}
            for x in crumbs
            if x / self.speed <= self.clock_s
        ]

    def cut(self) -> int:
        self._call("cut")
        self.cut_s = self.clock_s
        return self._ns(self.cut_s)

    def restore(self) -> None:
        self._call("restore")
        self.restored_s = self.clock_s

    def resume(self) -> tuple[int, str]:
        self._call("resume")
        self.clock_s += 6.0  # it waits that long for the rover's answer
        if self.calls.count("resume") <= self.refused_times:
            return 1, "NOT RESUMED: the link"
        self.resumed_s = self.clock_s
        return 0, "RESUMED: the operator has control"

    def load(self) -> float | None:
        return self.loads.pop(0)

    def monotonic(self) -> float:
        return self.clock_s

    def sleep(self, seconds: float) -> None:
        self.clock_s += seconds

    def stop(self) -> None:
        self.calls.append("stop")


@pytest.fixture
def rover() -> FakeRover:
    return FakeRover()


@pytest.fixture
def play(rover, tmp_path, capsys):
    def run(file: Path = FILE) -> tuple[int, str, dict]:
        code = scenario.main(file=str(file), out=str(tmp_path / "out"), io=rover)
        printed = capsys.readouterr()
        lines = (printed.out + printed.err).splitlines()
        assert len(lines) == 1, lines
        result = json.loads((tmp_path / "out" / "scenario.json").read_text())
        assert result["line"] == lines[0]
        assert rover.calls.count("stop") == 1 and rover.calls[-1] == "stop"
        assert code == (0 if result["passed"] else 1)
        return code, lines[0], result

    return run


def test_a_good_run_prints_the_exact_line(rover, play):
    code, line, result = play()
    assert code == 0
    assert re.fullmatch(
        r"SCENARIO PASSED: reached breadcrumb within 1\.0 m "
        r"in \d+\.\d s \(T <= 60\); link restored",
        line,
    )
    assert "in 30.0 s" in line
    assert result["took_s"] == 30.0 and result["off_m"] == 0.4
    assert result["name"] == "autonomy_handoff"
    assert (result["deadline_s"], result["tolerance_m"]) == (60.0, 1.0)
    assert result["way_back_m"] > 25
    assert [event["mode"] for event in result["modes"]] == [
        "TELEOP",
        "LINK_DEGRADED",
        "AUTONOMY_RETURN",
        "AUTONOMY_HOLD",
        "TELEOP",
    ]
    assert rover.calls == ["start", "cut", "restore", "resume", "stop"]


@pytest.mark.parametrize(
    ("loads", "contended"),
    [([1.5, 8.0], False), ([8.1, 2.0], True), ([2.0, 8.1], True), ([None, 2.0], True)],
)
def test_a_busy_machine_is_written_down(rover, play, loads, contended):
    """The line stays the same, but such a run must not be published."""
    rover.loads = list(loads)
    code, _, result = play()
    assert code == 0
    assert [result["load_start"], result["load_end"], result["contended"]] == [*loads, contended]


def test_the_blackout_comes_at_the_distance_in_the_file(rover, play):
    play()
    assert 80 < rover.speed * rover.cut_s <= 84


def test_nav2_is_waited_for_before_the_blackout(rover, play):
    """A rover without Nav2 can't drive back; that would be the test's fault."""
    rover.nav_after_s = 55.0
    assert play()[0] == 0
    assert rover.cut_s >= 55.0


def test_a_refused_operator_tries_again(rover, play):
    """After a long blackout TCP may stay silent for many seconds more."""
    rover.refused_times = 3
    code, _, result = play()
    assert code == 0
    assert (result["resume_tries"], rover.calls.count("resume")) == (4, 4)
    assert result["resumed_after_s"] == pytest.approx(rover.resumed_s - rover.restored_s, abs=0.1)


def test_the_operator_waits_until_the_link_has_been_healthy(rover, play):
    play()
    assert rover.resumed_s - rover.restored_s >= 2.0


@pytest.mark.parametrize(
    ("change", "reason"),
    [
        ({"nav_after_s": 1e9}, "Nav2 did not start"),
        ({"armed": False}, "the rover never got ready to drive"),
        ({"speed": 0.01}, "the rover only got"),
        ({"return_reason": "no breadcrumb"}, "stopped instead of driving back: no breadcrumb"),
        ({"hold_reason": "return failed: aborted"}, "return failed: aborted"),
        ({"hold_reason": None}, "not back within 60 s"),
        ({"way_back_s": 60.4}, "took 60.4 s"),
        ({"stops_off_m": 1.01}, "1.01 m from the breadcrumb"),
        ({"target_m": 20.0}, "not the last breadcrumb"),
        # It stood next to the breadcrumb already, so arriving there proves nothing.
        ({"last_crumb_m": 80.0, "target_m": 80.0}, "hardly any way back"),
        ({"arms_after_restore": False}, "the link did not come back"),
        ({"resumes_by_itself": True}, "without the operator"),
        ({"refused_times": 99}, "within 60 s: NOT RESUMED: the link"),
        ({"resumed_by": "somebody"}, "resumed by somebody"),
        ({"after_resume": None}, "no TELEOP"),
    ],
)
def test_every_way_to_fail_has_its_reason(rover, play, change, reason):
    for name, value in change.items():
        assert hasattr(rover, name)
        setattr(rover, name, value)
    code, line, result = play()
    assert code == 1
    assert line.startswith("SCENARIO FAILED: ") and reason in line
    assert result["passed"] is False


@pytest.mark.parametrize("step", ["start", "cut", "restore", "resume"])
def test_a_broken_stack_is_one_line_and_is_brought_down(rover, play, step):
    rover.fail[step] = ScenarioError("docker said\nno")
    code, line, _ = play()
    assert code == 1 and line == "SCENARIO FAILED: docker said no"


def test_an_interrupted_run_is_brought_down(rover, tmp_path):
    rover.fail["cut"] = KeyboardInterrupt()
    with pytest.raises(KeyboardInterrupt):
        scenario.main(file=str(FILE), out=str(tmp_path), io=rover)
    assert rover.calls[-1] == "stop"


@pytest.mark.parametrize(
    "change",
    [
        {"kind": "realism"},
        {"blackout": {"when": "after_s", "value": 3}},
        {"deadline_s": 0},
        {"tolerance_m": -1},
        {"surprise": 1},
        {"profile": "fast"},
        {"drive": {}},
    ],
)
def test_a_wrong_file_is_refused_before_anything_starts(rover, tmp_path, change):
    path = tmp_path / "bad.yaml"
    path.write_text(yaml.safe_dump(yaml.safe_load(FILE.read_text()) | change))
    with pytest.raises(ValueError, match="bad.yaml"):
        scenario.main(file=str(path), out=str(tmp_path / "out"), io=rover)
    assert rover.calls == [] and not (tmp_path / "out").exists()


# ------------------------------------------------------------ the real stack's side


class FakeDocker:
    def __init__(self) -> None:
        self.commands: list[list[str]] = []
        self.envs: list[dict] = []
        self.shaped = False

    def __call__(self, command, env=None):
        command = list(command)
        self.commands.append(command)
        self.envs.append(env or {})
        text = " ".join(command)
        out = ""
        if "getent" in text:
            out = "10.0.0.2 peer"
        elif "route get" in text:
            out = "10.0.0.2 dev eth0 src 10.0.0.3"
        elif "ss -tln" in text:
            out = "LISTEN 0 1 *:7447"
        elif "tc qdisc replace" in text or "tc qdisc del" in text:
            self.shaped = "replace" in text
            out = str(START_NS)
        elif "tc -j qdisc show" in text:
            loss = {"kind": "netem", "root": True, "options": {"loss-random": {"loss": 1.0}}}
            out = json.dumps([loss] if self.shaped else [{"kind": "noqueue", "root": True}])
        elif "lifecycle get" in text:
            out = "a warning\nactive [3]"
        elif "topic echo" in text:
            out = "header:\n  frame_id: ''\nx: 3.0\ny: -4.0\nestop_state: 0\n---"
        elif "resume_node" in text:
            out = "RESUMED: the operator has control"
        return subprocess.CompletedProcess(command, 0, stdout=out, stderr="")


@pytest.fixture
def stack(tmp_path):
    root = tmp_path / "repo"
    (root / "docker").mkdir(parents=True)
    for name in ("compose.yaml", "compose.nav.yaml"):
        (root / "docker" / name).write_text("services: {}\n")
    docker = FakeDocker()
    env = {"RL_EXTRA_LAUNCH": "left over", "RL_PARAMS_OVERRIDE": "left over"}
    io = scenario.ComposeScenarioIO(
        load_scenario(FILE), repo_root=root, env=env, run=docker, run_id="scenario-test"
    )
    return io, docker, root / "runs" / "scenario-test"


def test_the_stack_gets_the_drive_and_the_overlay_of_the_file(stack):
    io, docker, run_dir = stack
    io.start()
    up = next(i for i, command in enumerate(docker.commands) if "up" in command)
    assert any(part.endswith("docker/compose.nav.yaml") for part in docker.commands[up])
    env = docker.envs[up]
    assert env["RL_PROFILE"] == "tuned"
    assert env["RL_RUN_DIR"] == "/runs/scenario-test"
    # A leftover setting would start other nodes, or another drive.
    assert "RL_EXTRA_LAUNCH" not in env
    assert env["RL_PARAMS_OVERRIDE"] == "/runs/scenario-test/params_override.yaml"
    override = yaml.safe_load((run_dir / "params_override.yaml").read_text())
    assert override == {"driver_node": {"ros__parameters": {"teleop_profile": "out_of_range"}}}


def test_both_directions_are_cut_and_restored(stack):
    io, docker, _ = stack
    io.start()
    docker.commands.clear()
    assert io.cut() == START_NS
    io.restore()
    changes = [" ".join(c) for c in docker.commands if "sh" in c]
    assert [("replace" in c, " rover " in c, " base " in c) for c in changes] == [
        (True, False, True),
        (True, True, False),
        (False, False, True),
        (False, True, False),
    ]
    assert all("100.0%" in c or "100%" in c for c in changes[:2])


def test_a_link_that_is_not_dead_is_an_error(stack):
    io, docker, _ = stack
    io.start()
    real = FakeDocker.__call__

    def ignored(command, env=None):
        result = real(docker, command, env)
        docker.shaped = False
        return result

    io.compose.run = ignored
    with pytest.raises(ScenarioError):
        io.cut()


def test_answers_of_the_stack_are_understood(stack):
    io, _, run_dir = stack
    io.start()
    assert io.nav_active()
    state = io.rover_state()
    assert (state["x"], state["y"], state["estop_state"]) == ("3.0", "-4.0", "0")
    assert io.resume() == (0, "RESUMED: the operator has control")
    assert io.mode_events() == []
    (run_dir / "rover").mkdir()
    # The node is writing while we read: half a line is not an event yet.
    (run_dir / "rover" / "mode_events.jsonl").write_text('{"t_ns": 1, "mode": "TELEOP"}\n{"t_n')
    assert io.mode_events() == [{"t_ns": 1, "mode": "TELEOP"}]


def test_the_reason_of_a_refused_resume_is_kept(stack):
    io, _, _ = stack
    refused = "NOT RESUMED: the rover stays in AUTONOMY_HOLD"
    text = f"{refused}\n[ros2run]: Process exited with failure 1\n"
    io.compose.run = lambda command, env=None: subprocess.CompletedProcess(command, 1, text, "")
    assert io.resume() == (1, refused)
