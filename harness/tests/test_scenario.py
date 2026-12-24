"""``rover-link scenario`` against a simulated rover on a clock that only sleeps move."""

from __future__ import annotations

import json
import math
import re
import subprocess
import threading
from collections.abc import Callable
from functools import partial
from pathlib import Path

import pytest
import yaml
from rover_link_harness import scenario
from rover_link_harness.compose import ComposeError
from rover_link_harness.scenario import ScenarioError, load_scenario
from rover_link_harness.sweep import HostStatsCollector, default_git_sha

ROOT = Path(__file__).resolve().parents[2]
FILE = ROOT / "configs" / "scenarios" / "autonomy_handoff.yaml"
S = 1_000_000_000
START_NS = 1_000 * S


class FakeCollector(HostStatsCollector):
    """Has its samples from the beginning, and no thread."""

    def __init__(self, samples: list[float]) -> None:
        super().__init__(compose=None, clock=None)
        self.load_samples = samples

    def start(self) -> None:
        pass


class FakeRover:
    """Drives out at 2 m/s once it is told to, and leaves breadcrumbs up to 50 m from the base.

    After the blackout it drives back, stops and holds, until the operator resumes. The
    commands to drive out never stop, so from then on it drives out again.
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
        self.leaves_after_s: float | None = None  # counted from the restored link
        self.leaves_to_m = 72.0
        self.silent_until_s = 0.0  # says nothing that long after the link is back
        # The first resume works this long after its command gave up on it.
        self.unheard_resume_after_s: float | None = None
        self.recorder_ends_s = math.inf
        self.driver_stops_s = math.inf  # sends nothing any more, counted from the restored link
        self.commands_are_stale = False
        self.edit: Callable[[str, dict], object] = lambda mode, state: None
        self.record_s: float | None = None
        self.loads: list[float | None] = [1.5, 3.5]  # at the start and at the end
        self.load_samples: list[float] = [2.0]  # in between
        self.driver_deaf_until_s = 0.0
        self.drive_s: float | None = None
        self.fail: dict[str, Exception] = {}
        self.cut_s: float | None = None
        self.restored_s: float | None = None
        self.resumed_s: float | None = None
        self.calls: list[str] = []

    def _call(self, name: str) -> None:
        self.calls.append(name)
        if name in self.fail:
            raise self.fail[name]

    @property
    def cut_m(self) -> float:
        """How far out the blackout came."""
        return self._out_m(self.cut_s)

    def _out_m(self, seconds: float) -> float:
        return 0.0 if self.drive_s is None else self.speed * (seconds - self.drive_s)

    def _ns(self, seconds: float) -> int:
        return START_NS + round(seconds * S)

    def versions(self) -> tuple[str, dict[str, str]]:
        return "abc", {"rover-link:dev": "sha256:1"}

    def start(self) -> None:
        self._call("start")

    def nav_active(self) -> bool:
        return self.clock_s >= self.nav_after_s

    def drive(self) -> bool:
        if self.clock_s < self.driver_deaf_until_s:
            return False
        self._call("drive")
        self.drive_s = self.clock_s
        return True

    def _x(self, t: float) -> float:
        if self.cut_s is None or t < self.cut_s:
            return self._out_m(t)
        if t < self.cut_s + self.way_back_s or self.hold_reason != "arrived":
            return self.cut_m
        if self.resumed_s is not None and t > self.resumed_s:
            return self.target_m + self.speed * (t - self.resumed_s)
        if self.restored_s is not None and self.leaves_after_s is not None:
            if t >= self.restored_s + self.leaves_after_s:
                return self.leaves_to_m
        return self.target_m + self.stops_off_m

    def record(self) -> None:
        self._call("record")
        self.record_s = self.clock_s

    def states(self) -> list[dict[str, float]]:
        """Ten a second. ``edit`` can change one, or drop it by returning True."""
        states = []
        until_s = min(self.clock_s, self.recorder_ends_s)
        for i in range(int((until_s - self.record_s) * 10) + 1):
            t = self.record_s + i / 10
            x = self._x(t)
            v = (x - self._x(t - 0.1)) * 10
            state = {"t_sent_ns": self._ns(t), "x": x, "y": 0.0, "yaw": 0.0, "v": v, "w": 0.0}
            mode = [e["mode"] for e in self.mode_events() if e["t_ns"] <= state["t_sent_ns"]][-1]
            if self.edit(mode, state) is not True:
                states.append(state)
        return states

    def commands(self) -> list[dict]:
        """What reached the rover: twenty a second, and nothing during the blackout."""
        received = []
        for i in range(int((self.clock_s - self.drive_s) * 20) + 1):
            t = self.drive_s + i / 20
            if self.cut_s is not None and t >= self.cut_s:
                if self.restored_s is None or not 0 <= t - self.restored_s < self.driver_stops_s:
                    continue
            received.append({"t_recv_ns": self._ns(t), "stale": self.commands_are_stale})
        return received

    def rover_state(self) -> dict[str, str]:
        self.clock_s += 1.0  # asking takes about that long
        x = self._x(self.clock_s)
        if self.restored_s is not None and self.clock_s < self.restored_s + self.silent_until_s:
            return {}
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
        times = ((self.drive_s + x / self.speed, x) for x in crumbs)
        return [
            {"t_ns": self._ns(t), "x": float(x), "y": 0.0} for t, x in times if t <= self.clock_s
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
        if self.resumed_s is None:
            self.resumed_s = self.clock_s + (self.unheard_resume_after_s or 0.0)
            if self.unheard_resume_after_s is not None:
                return 1, "NOT RESUMED: the rover stays in AUTONOMY_HOLD"
        return 0, "RESUMED: the operator has control"

    def load(self) -> float | None:
        return self.loads.pop(0)

    def collector(self) -> FakeCollector:
        return FakeCollector(self.load_samples)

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
    assert rover.calls == ["start", "record", "drive", "cut", "restore", "resume", "stop"]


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


@pytest.mark.parametrize(
    ("samples", "load_max", "contended"),
    [([2.0, 8.0], 8.0, False), ([2.0, 8.1, 2.0], 8.1, True), ([], 3.5, True)],
)
def test_the_load_in_between_counts_too(rover, play, samples, load_max, contended):
    rover.load_samples = samples
    code, _, result = play()
    assert code == 0
    assert (result["load_max"], result["contended"]) == (load_max, contended)


def test_the_blackout_comes_at_the_distance_in_the_file(rover, play):
    play()
    assert 80 < rover.cut_m <= 84


def test_nav2_is_waited_for_before_the_blackout(rover, play):
    """A rover without Nav2 can't drive back; that would be the test's fault."""
    rover.nav_after_s = 55.0
    assert play()[0] == 0
    assert rover.cut_s >= 55.0


def test_a_driver_that_does_not_answer_is_asked_again(rover, play):
    rover.driver_deaf_until_s = 20.0
    assert play()[0] == 0
    assert rover.drive_s >= 20.0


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


def test_a_late_nav2_does_not_make_the_way_back_longer(rover, play):
    """The rover used to drive on while Nav2 was starting."""
    rover.nav_after_s = 55.0
    play()
    assert 80 < rover.cut_m <= 84


@pytest.mark.parametrize(
    ("after_s", "refused_times"),
    [(0.0, 0), (3.0, 0), (12.0, 3)],
    ids=["as the link comes back", "while the link proves itself", "while the operator tries"],
)
def test_a_rover_that_drives_off_again_fails(rover, play, after_s, refused_times):
    rover.leaves_after_s, rover.refused_times = after_s, refused_times
    code, line, result = play()
    assert code == 1
    assert "did not stand still in AUTONOMY_HOLD" in line and "21.60 m" in line
    assert result["off_m"] == 22.0
    assert rover.resumed_s is None


def test_a_rover_that_creeps_within_the_tolerance_does_not_stand_still(rover, play):
    rover.leaves_after_s, rover.leaves_to_m = 2.0, 50.9
    code, line, result = play()
    assert code == 1
    assert "did not stand still in AUTONOMY_HOLD" in line and "0.50 m" in line
    assert result["off_m"] == 0.9  # the farthest, not the first


def _once(wanted: str, **changes: float) -> Callable[[str, dict], object]:
    """Change a single state, a tenth of a second, halfway through a mode."""
    seen = []

    def edit(mode: str, state: dict) -> None:
        if mode == wanted and state["t_sent_ns"] not in seen:
            seen.append(state["t_sent_ns"])
        if len(seen) >= 10 and state["t_sent_ns"] == seen[9]:
            state.update(changes)

    return edit


@pytest.mark.parametrize("mode", ["LINK_DEGRADED", "AUTONOMY_HOLD"])
@pytest.mark.parametrize("change", [{"v": 2.0}, {"w": 0.3}, {"yaw": 0.1}, {"y": 0.01}])
def test_a_rover_that_moves_for_a_moment_fails(rover, play, mode, change):
    """The operator's commands never stop; in these modes nobody may obey them."""
    rover.edit = _once(mode, **change)
    code, line, _ = play()
    assert code == 1
    assert f"did not stand still in {mode}" in line


@pytest.mark.parametrize("mode", ["LINK_DEGRADED", "AUTONOMY_HOLD"])
def test_a_gap_in_the_record_proves_nothing(rover, play, mode):
    rover.edit = lambda now, state: now == mode
    code, line, _ = play()
    assert code == 1
    assert f"states recorded in {mode}" in line


def test_a_record_that_ends_too_early_proves_nothing(rover, play):
    rover.recorder_ends_s = 80.0  # after the arrival, before the resume
    code, line, _ = play()
    assert rover.resumed_s > 80.0
    assert code == 1
    assert "the record of the rover's state ends in AUTONOMY_HOLD" in line


def test_the_rover_may_roll_until_the_mode_reaches_it(rover, play):
    """That takes a moment, and one step more until the wheels stand."""
    rover.edit = lambda mode, state: state.update(
        v=1.0
        if mode == "LINK_DEGRADED" and state["t_sent_ns"] < rover._ns(rover.cut_s + 0.8)
        else 0.0
    )
    assert play()[0] == 0


def test_a_rover_that_is_silent_for_a_moment_is_asked_again(rover, play):
    rover.silent_until_s = 15.0
    assert play()[0] == 0


@pytest.mark.parametrize("late_s", [0.0, 0.2])
def test_the_operator_may_drive_off_even_if_the_answer_got_lost(rover, play, late_s):
    """Late: the rover is given back just after the command said it was not."""
    rover.unheard_resume_after_s = late_s
    code, _, result = play()
    assert code == 0
    assert result["resume_tries"] == 2


@pytest.mark.parametrize(
    ("change", "reason"),
    [
        ({"nav_after_s": 1e9}, "Nav2 did not start"),
        ({"armed": False}, "the rover never got ready to drive"),
        ({"driver_deaf_until_s": 1e9}, "the drive did not start"),
        ({"recorder_ends_s": 0.0}, "the rover's state is not recorded"),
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
        ({"refused_times": 99}, "within 90 s: NOT RESUMED: the link"),
        ({"resumed_by": "somebody"}, "resumed by somebody"),
        ({"after_resume": None}, "no TELEOP"),
        # Standing still is only worth something while somebody asks the rover to drive.
        ({"driver_stops_s": 0.0}, "only 0 commands of the operator arrived in AUTONOMY_HOLD"),
        ({"driver_stops_s": 0.4}, "only 8 commands of the operator arrived in AUTONOMY_HOLD"),
        ({"commands_are_stale": True}, "only 0 commands of the operator arrived"),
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


@pytest.mark.parametrize("step", ["start", "record", "drive", "cut", "restore", "resume"])
def test_a_broken_stack_is_one_line_and_is_brought_down(rover, play, step):
    rover.fail[step] = ScenarioError("docker said\nno")
    code, line, _ = play()
    assert code == 1 and line == "SCENARIO FAILED: docker said no"


def test_an_interrupted_run_is_brought_down(rover, tmp_path):
    rover.fail["cut"] = KeyboardInterrupt()
    with pytest.raises(KeyboardInterrupt):
        scenario.main(file=str(FILE), out=str(tmp_path), io=rover)
    assert rover.calls[-1] == "stop"


@pytest.mark.parametrize("death", [KeyboardInterrupt(), RuntimeError("bug")])
def test_a_run_that_dies_leaves_no_older_result(rover, play, tmp_path, death):
    """Otherwise the folder would still say that the scenario passed."""
    assert play()[2]["passed"] is True
    rover.loads = [1.5, 3.5]
    rover.fail["start"] = death
    with pytest.raises(type(death)):
        scenario.main(file=str(FILE), out=str(tmp_path / "out"), io=rover)
    assert list((tmp_path / "out").iterdir()) == []


def test_a_run_that_cannot_start_leaves_no_older_result(play, tmp_path):
    play()
    with pytest.raises(ComposeError):
        scenario.main(file=str(FILE), out=str(tmp_path / "out"), repo_root=tmp_path)
    assert list((tmp_path / "out").iterdir()) == []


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
        self.load = "3.00"
        self.asked_while_busy = threading.Event()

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
        elif "param set" in text:
            out = "Set parameter successful"
        elif command == ["uptime"]:
            out = f"up 3 days, load averages: {self.load} 2.00 2.00"
            if self.load != "3.00":
                self.asked_while_busy.set()
        elif "config --images" in text:
            out = "rover-link:nav\nrover-link:dev\nrover-link:dev"
        elif "image inspect" in text:
            out = f"sha256:{command[3]}"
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
    # Held, or the rover would be on its way before Nav2 is ready.
    drive = {"teleop_profile": "out_of_range", "hold_drive": True}
    assert override == {"driver_node": {"ros__parameters": drive}}


def test_the_rover_records_its_own_state(stack):
    io, docker, run_dir = stack
    io.record()
    command = docker.commands[-1]
    assert command[-6:-1] == ["exec", "-d", "rover", "sh", "-c"]
    assert "topic echo --csv /rl/rover/state" in command[-1]
    assert command[-1].endswith('> "$RL_RUN_DIR/rover/state.csv"')
    assert io.states() == []
    (run_dir / "rover").mkdir(parents=True)
    rows = "7,1700000000000000000,80.5,0.0,0.1,2.0,0.0,99.5,1\n8,17000"
    (run_dir / "rover" / "state.csv").write_text(f"a warning\n{rows}")
    (state,) = io.states()
    assert state["t_sent_ns"] == 1700000000000000000
    assert [state[name] for name in ("x", "y", "yaw", "v", "w")] == [80.5, 0.0, 0.1, 2.0, 0.0]


def test_the_commands_that_arrived_come_from_the_receivers_log(stack):
    io, _, run_dir = stack
    assert io.commands() == []
    (run_dir / "rover").mkdir(parents=True)
    line = '{"seq": 1, "t_sent_ns": 5, "t_recv_ns": 7, "stale": false}\n'
    (run_dir / "rover" / "teleop_rx.jsonl").write_text(line + '{"seq": 2, "t_se')
    assert io.commands() == [{"seq": 1, "t_sent_ns": 5, "t_recv_ns": 7, "stale": False}]


def test_the_columns_are_those_of_the_message():
    path = ROOT / "ros_ws" / "src" / "rover_link_msgs" / "msg" / "RoverState.msg"
    lines = [line.split() for line in path.read_text().splitlines() if line.strip()]
    assert scenario.STATE_FIELDS == tuple(name for _, name in lines if "=" not in name)


def test_a_record_that_cannot_start_is_an_error(stack):
    io, _, _ = stack
    io.compose.run = lambda command, env=None: subprocess.CompletedProcess(command, 1, "", "no sh")
    with pytest.raises(ScenarioError, match="no sh"):
        io.record()


def test_the_drive_starts_when_the_driver_says_so(stack):
    io, docker, _ = stack
    assert io.drive() is True
    release = "exec -T base ros2 param set /driver_node hold_drive false"
    assert " ".join(docker.commands[-1]).endswith(release)
    io.compose.run = lambda command, env=None: subprocess.CompletedProcess(
        command, 1, "", "Node not found"
    )
    assert io.drive() is False


def test_a_short_burst_in_the_middle_makes_the_machine_busy(stack, tmp_path, monkeypatch):
    io, docker, _ = stack
    often = partial(HostStatsCollector, interval_s=0.01)
    monkeypatch.setattr(scenario, "HostStatsCollector", often, raising=False)

    def play_with_a_burst(io, scenario, result) -> None:
        result.took_s = 30.0
        docker.load = "12.00"
        docker.asked_while_busy.wait(20)
        docker.load = "3.00"

    monkeypatch.setattr(scenario, "play", play_with_a_burst)
    assert scenario.main(file=str(FILE), out=str(tmp_path / "out"), io=io) == 0
    result = json.loads((tmp_path / "out" / "scenario.json").read_text())
    assert (result["load_start"], result["load_end"]) == (3.0, 3.0)
    assert result["contended"] is True
    assert result["load_max"] == 12.0
    stats = json.loads((tmp_path / "out" / "host_stats.json").read_text())
    assert stats["load_avg_max"] == 12.0


def test_the_result_names_the_commit_and_every_image(stack, tmp_path, monkeypatch):
    """The rover runs on another image than the base."""
    io, _, _ = stack
    io.compose.repo_root = ROOT

    def broken(io, scenario, result) -> None:
        raise ScenarioError("no")

    monkeypatch.setattr(scenario, "play", broken)
    assert scenario.main(file=str(FILE), out=str(tmp_path / "out"), io=io) == 1
    result = json.loads((tmp_path / "out" / "scenario.json").read_text())
    assert re.fullmatch("[0-9a-f]{40}", result["git_sha"])
    assert result["git_sha"] == default_git_sha(ROOT)
    assert result["image_ids"] == {
        "rover-link:dev": "sha256:rover-link:dev",
        "rover-link:nav": "sha256:rover-link:nav",
    }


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
