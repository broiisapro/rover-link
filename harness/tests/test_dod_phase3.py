"""``scripts/dod/phase3.sh`` against fake commands, like ``test_dod_phase1.py``."""

from __future__ import annotations

import re
from pathlib import Path

import pytest
import yaml
from test_dod_phase1 import SAY, Check
from test_quiet_session import make_repo

ROOT = Path(__file__).resolve().parents[2]
SCRIPT = ROOT / "scripts" / "dod" / "phase3.sh"
BUG_TEST = "test_no_teleop_after_autonomy_without_ack"
PASSED = "SCENARIO PASSED: reached breadcrumb within 1.0 m in 37.4 s (T <= 60); link restored"
STEPS = "clone sync image architecture test_host test_ros bug_test image_nav scenario".split()

UV = r"""
echo "uv $*, nav image $RL_NAV_IMAGE" >> "$FAKE/calls"
[ "$1 $2 $3" = "run rover-link scenario" ] || exit 0
mkdir -p results/handoff
if [ -e "$FAKE/say/json" ]; then echo "$(<"$FAKE/say/json")"
else printf '{\n  "passed": true,\n  "contended": false\n}\n'; fi > results/handoff/scenario.json
say scenario "$SCENARIO_LINE"
"""


class Check3(Check):
    def __init__(self, tmp_path: Path, repo: Path) -> None:
        super().__init__(tmp_path, repo)
        path = tmp_path / "bin" / "uv"
        path.write_text(f"#!/bin/bash\n{SAY}{UV}")
        path.chmod(0o755)
        (tmp_path / "bin" / "cp").unlink()
        self.env["SCENARIO_LINE"] = PASSED
        self.command[1] = str(SCRIPT)


def make_clone(folder: Path, bug_test: str = BUG_TEST) -> Path:
    services = "services: {}\n"
    return make_repo(
        folder,
        {
            "ros_ws/test_mode.py": f"def {bug_test}():\n    pass\n",
            # Not the one that the step test_ros runs, so it must not count.
            "tests/integration/test_resume.py": f"def {BUG_TEST}(stack):\n    pass\n",
            "docker/compose.yaml": services,
            "docker/compose.nav.yaml": services,
        },
    )


@pytest.fixture
def check(tmp_path) -> Check3:
    return Check3(tmp_path, make_clone(tmp_path / "repo"))


def failed(check: Check3) -> list[str]:
    return [name for name, verdict in check.verdicts().items() if verdict == "FAIL"]


def test_everything_passes(check):
    result = check.run()
    assert result.returncode == 0, result.stdout + result.stderr
    assert check.verdicts() == dict.fromkeys(STEPS, "PASS")
    assert list(check.verdicts()) == STEPS
    assert "RESULT: PASS, all 9 steps passed" in check.result()
    assert f"note: {PASSED}" in check.result()


def test_the_scenario_runs_on_the_image_that_was_built(check):
    check.run()
    (build,) = check.calls("make image-nav")
    built = re.search(r"RL_NAV_IMAGE=(\S+)", build).group(1)
    base = re.search(r" RL_IMAGE=(\S+)", build).group(1)
    assert built == f"{base}-nav" and "dod-phase3" in base
    (scenario,) = check.calls("uv run rover-link scenario")
    assert scenario.endswith(f"nav image {built}")
    down = [call for call in check.calls("docker compose") if " down " in call]
    assert down and all("docker/compose.nav.yaml" in call for call in down)


@pytest.mark.parametrize(
    ("answer", "text", "reason"),
    [
        ("scenario", PASSED.replace("37.4", "nan"), "last line is"),
        ("scenario", PASSED.replace("1.0 m", "2.0 m"), "last line is"),
        ("scenario", PASSED.replace("60", "90"), "last line is"),
        ("scenario", "SCENARIO FAILED: not back within 60 s", "last line is"),
        ("scenario", f"{PASSED}\nWARNING: stack teardown failed", "last line is"),
        ("json", '{"passed": true, "contended": true}', "the machine was busy"),
        ("json", '{"passed": true}', "the machine was busy"),
        ("json", '{"passed": false, "contended": false}', "does not say that it passed"),
        ("test-ros", "Summary: 9 tests, 0 errors, 1 failures, 0 skipped", "last line is"),
    ],
)
def test_one_wrong_answer_fails_its_step(check, answer, text, reason):
    """All of these end with exit code 0, so only the output tells."""
    (check.fake / "say" / answer).write_text(text)
    assert check.run().returncode == 1
    expected = ["test_ros", "bug_test"] if answer == "test-ros" else ["scenario"]
    assert failed(check) == expected
    assert reason in check.result()


def test_the_bug_test_has_to_exist(tmp_path):
    check = Check3(tmp_path, make_clone(tmp_path / "repo", "test_something_else"))
    assert check.run().returncode == 1
    assert failed(check) == ["bug_test"]


def test_the_scenario_waits_for_a_quiet_machine(check):
    (check.fake / "busy").touch()  # from the image build on
    check.env["RLS_WAIT_MAX_S"] = "0"
    check.run()
    assert re.findall(r"(\w+) starts on a busy machine", check.result()) == ["scenario"]


def test_a_dry_run_prints_the_plan_and_changes_nothing(check, tmp_path):
    before = sorted(tmp_path.rglob("*"))
    result = check.run("--dry-run")
    assert result.returncode == 0, result.stderr
    assert re.findall(r"^ ?\d+\. (\w+)", result.stdout, re.M) == STEPS
    assert sorted(tmp_path.rglob("*")) == before
    assert check.calls("") == []


def test_the_expected_line_has_the_limits_of_the_scenario():
    path = ROOT / "configs" / "scenarios" / "autonomy_handoff.yaml"
    scenario = yaml.safe_load(path.read_text())
    text = SCRIPT.read_text()
    assert (
        f"within {scenario['tolerance_m']:.1f} m in <T> s (T <= {scenario['deadline_s']})" in text
    )
    assert scenario["compose"] == ["docker/compose.nav.yaml"]
