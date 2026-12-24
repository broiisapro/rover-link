"""``scripts/dod/phase1.sh`` against fake commands that print what the real ones
print when everything is fine. A test changes one answer through ``$FAKE/say``.

The step that copies the example environment file is faked too: no such file is
read or written here.
"""

from __future__ import annotations

import os
import re
import signal
import subprocess
import time
from pathlib import Path

import pytest
from test_quiet_session import DOCKER, HANG_S, UPTIME, install_fakes, make_repo

ROOT = Path(__file__).resolve().parents[2]
SCRIPT = ROOT / "scripts" / "dod" / "phase1.sh"
RESUME_LINE = "Rover Link — teleop p95 250 ms at 20% loss (stock 500 ms); video stalls cut 70% x"

STEPS = (
    "clone env sync image architecture test_host test_ros test_integration probe bypass sweep "
    "analyze gate demo rrd_verify rrd_check resume_line"
).split()

# say <what>: prints the usual answer, or the one a test has put in its place.
SAY = r"""
say() {
  if [ -e "$FAKE/say/$1" ]; then echo "$(<"$FAKE/say/$1")"; else echo "$2"; fi
  [ ! -e "$FAKE/fail/$1" ] || exit 1
}
"""

CP = r"""
echo "cp $* in $PWD" >> "$FAKE/calls"
"""

MAKE = r"""
echo "make $*" >> "$FAKE/calls"
case "$1" in
  image)
    [ ! -e "$FAKE/busy" ] || echo 9.00 > "$FAKE/loads"
    echo sha256:built > "$FAKE/image"; say image built ;;
  test-host) say test-host "====
340 passed, 1 skipped in 9.1s" ;;
  test-ros) say test-ros "Summary: 212 tests, 0 errors, 0 failures, 3 skipped" ;;
  test-integration) say test-integration "31 passed in 600s" ;;
esac
"""

UV = r"""
echo "uv $*" >> "$FAKE/calls"
[ "$1" = run ] || exit 0
shift
case "$1 $2" in
  "rover-link probe") say probe "netem: available
detail: qdisc" ;;
  "rover-link bypass-check")
    mkdir -p results/quick
    say bypass "BYPASS CHECK PASSED: 0 teleop msgs delivered in blackout; failsafe engaged in 9" ;;
  "rover-link sweep")
    : > "$FAKE/stacks/$COMPOSE_PROJECT_NAME"
    if [ -e "$FAKE/hold" ]; then : > "$FAKE/holding"; while :; do sleep 0.05; done; fi
    say sweep "DONE: x
SWEEP COMPLETE: 12/12 cells" ;;
  "rover-link analyze")
    mkdir -p results/quick/plots
    { echo a,contended,b; for i in 1 2 3 4 5 6 7 8 9 10 11 12; do echo 1,False,1; done; } \
      > results/quick/summary.csv
    [ ! -e "$FAKE/contended" ] || sed -i.bak '5s/False/True/' results/quick/summary.csv
    [ ! -e "$FAKE/short" ] || sed -i.bak 13d results/quick/summary.csv
    for plot in teleop_p95_vs_loss video_stall_vs_rate telemetry_delivery_vs_loss; do
      echo png > "results/quick/plots/$plot.png"
    done
    say analyze ok ;;
  "rover-link gate") say gate "PASS G1
GATES: 9/9 PASSED" ;;
  "rover-link demo") [ -e "$FAKE/fail/demo" ] || echo rrd > results/demo.rrd; say demo ok ;;
  "rover-link rrd-check") say rrd-check "RRD CHECK PASSED: 12/12 entities" ;;
  "rover-link report") say report "$RESUME_LINE" ;;
  "rerun rrd") say verify ok ;;
esac
"""


class Check:
    def __init__(self, tmp_path: Path, repo: Path) -> None:
        fakes = {
            "uptime": UPTIME,
            "docker": DOCKER,
            "cp": CP,
            "make": SAY + MAKE,
            "uv": SAY + UV,
            "caffeinate": "",
        }
        self.fake = tmp_path / "fake"
        self.env = install_fakes(tmp_path, fakes)
        self.env |= {"RLS_REPO": str(repo), "RESUME_LINE": RESUME_LINE}
        (self.fake / "say").mkdir()
        (self.fake / "fail").mkdir()
        (self.fake / "architecture").write_text("arm64\n")
        self.work = tmp_path / "work"
        self.command = ["/bin/bash", str(SCRIPT), "--work", str(self.work)]

    def run(self, *options: str) -> subprocess.CompletedProcess:
        return subprocess.run(
            [*self.command, *options], env=self.env, capture_output=True, text=True, timeout=HANG_S
        )

    def calls(self, start: str) -> list[str]:
        lines = (self.fake / "calls").read_text().splitlines()
        return [line for line in lines if line.startswith(start)]

    def result(self) -> str:
        return (self.work / "result.txt").read_text()

    def verdicts(self) -> dict[str, str]:
        return {
            name: verdict
            for verdict, name in re.findall(r"^(PASS|FAIL) +\d+ (\w+)", self.result(), re.M)
        }


@pytest.fixture(scope="module")
def repo(tmp_path_factory) -> Path:
    files = {
        "README.md": f"# Rover Link\n\n{RESUME_LINE}\n",
        "docker/compose.yaml": "services: {}\n",
        ".gitignore": "results/\n",
    }
    return make_repo(tmp_path_factory.mktemp("repo"), files)


@pytest.fixture
def check(tmp_path, repo) -> Check:
    return Check(tmp_path, repo)


def test_everything_passes(check):
    (check.fake / "stacks" / "rover-link").touch()
    result = check.run()
    assert result.returncode == 0, result.stdout + result.stderr
    assert check.verdicts() == dict.fromkeys(STEPS, "PASS")
    assert list(check.verdicts()) == STEPS
    assert "RESULT: PASS, all 17 steps passed" in result.stdout
    assert "RESULT: PASS" in check.result()

    # The values reach make in the only way that beats the copied settings file.
    makes = check.calls("make")
    assert len(makes) == 4
    for call in makes:
        assert re.search(
            r" RL_IMAGE=rover-link:dod-(phase1-\d+) COMPOSE_PROJECT_NAME=rl-dod-\1\b", call
        ), call
    assert check.calls("cp") == [f"cp .env.example .env in {check.work.resolve()}/rover-link"]
    image = re.search(r"RL_IMAGE=(\S+)", makes[0]).group(1)
    assert check.calls(f"docker image inspect {image} --format {{{{.Architecture}}}}")
    assert os.listdir(check.fake / "stacks") == ["rover-link"]


def test_a_wrong_line_fails_its_step_and_the_rest_still_runs(check):
    # All of these end with exit code 0, so only the output tells.
    say = check.fake / "say"
    (say / "test-ros").write_text("Summary: 212 tests, 0 errors, 1 failures, 3 skipped")
    (say / "gate").write_text("GATES: 8/9 PASSED")
    (say / "report").write_text(RESUME_LINE.replace("250", "251"))
    (check.fake / "short").touch()
    (check.fake / "fail" / "demo").touch()

    result = check.run()

    assert result.returncode == 1
    failed = [name for name, verdict in check.verdicts().items() if verdict == "FAIL"]
    assert failed == "test_ros analyze gate demo rrd_verify rrd_check resume_line".split()
    text = check.result()
    assert 'last line is "GATES: 8/9 PASSED", expected "GATES: 9/9 PASSED"' in text
    assert "summary.csv has 12 lines, expected 1 header and 12 rows" in text
    assert "README.md does not have this line" in text
    assert "rrd_verify       not run: results/demo.rrd does not exist" in text
    assert "RESULT: FAIL, 7 of 17 steps failed" in text


@pytest.mark.parametrize(
    ("answer", "text", "step", "reason"),
    [
        ("test-host", "2 failed, 338 passed in 9s", "test_host", "2 failed"),
        ("test-ros", "Summary: 0 tests, 0 errors, 0 failures, 0 skipped", "test_ros", "0 tests"),
        ("probe", "netem: broken", "probe", 'expected "netem: available"'),
        # There is no other way to impair the link, so nothing after it can count.
        ("probe", "netem: unavailable -> backend=relay", "probe", 'expected "netem: available"'),
        ("bypass", "BYPASS CHECK PASSED: 1 teleop msgs", "bypass", "expected"),
        ("sweep", "SWEEP COMPLETE: 11/12 cells", "sweep", "11/12"),
        ("rrd-check", "RRD CHECK PASSED: 11/12 entities", "rrd_check", "11/12"),
    ],
)
def test_checks(tmp_path, answer, text, step, reason):
    assert reason in run_check(tmp_path, step, text)


def run_check(tmp_path: Path, step: str, text: str, seconds: int = 1) -> str:
    """One check function, without the rest of the script: why it fails, or nothing."""
    output = tmp_path / "out"
    output.write_text(text + "\n")
    code = f"""
      . "$1/scripts/dod/lib.sh"; dod_main() {{ :; }}
      eval "$(sed -e '/^\\. /d' "$1/scripts/dod/phase1.sh")"
      OUT_FILE=$2 CHILD_SECONDS={seconds} WHY=""; check_{step}; echo "$WHY"
    """
    command = ["/bin/bash", "-c", code, "x", str(ROOT), str(output)]
    return subprocess.run(command, capture_output=True, text=True, check=True).stdout.strip()


def test_gates_on_contended_cells_do_not_pass(check):
    """Their numbers don't count, so nine passed gates say nothing."""
    (check.fake / "contended").touch()
    result = check.run()
    assert result.returncode == 1, result.stdout
    assert [n for n, verdict in check.verdicts().items() if verdict == "FAIL"] == ["gate"]
    assert "cells that ran on a busy machine: 1" in check.result()


def test_steps_that_measure_wait_for_a_quiet_machine(check):
    (check.fake / "busy").touch()  # from the image build on
    check.env["RLS_WAIT_MAX_S"] = "0"
    check.run()
    waited = re.findall(r"(\w+) starts on a busy machine", check.result())
    assert waited == ["test_integration", "bypass", "sweep", "demo"]


@pytest.mark.parametrize(("seconds", "fine"), [(720, True), (721, False)])
def test_the_quick_sweep_has_twelve_minutes(tmp_path, seconds, fine):
    reason = run_check(tmp_path, "sweep", "SWEEP COMPLETE: 12/12 cells", seconds)
    assert (reason == "") == fine, reason


def test_a_failed_image_leaves_the_host_steps(check):
    (check.fake / "fail" / "image").touch()
    assert check.run().returncode == 1
    passed = [name for name, verdict in check.verdicts().items() if verdict == "PASS"]
    assert passed == ["clone", "env", "sync", "test_host", "resume_line"]
    assert "not run: the step 'image' did not pass" in check.result()


def test_a_busy_machine_is_refused_and_a_dry_run_changes_nothing(check, tmp_path):
    before = sorted(tmp_path.rglob("*"))
    result = check.run("--dry-run")
    assert result.returncode == 0, result.stderr
    assert re.findall(r"^ ?\d+\. (\w+)", result.stdout, re.M) == STEPS
    assert "uv run rover-link gate results/quick --gates configs/gates/phase1.yaml" in result.stdout
    (check.fake / "loads").write_text("5.00\n")
    result = check.run()
    assert result.returncode == 2
    assert "the 1-minute load is 5.00" in result.stderr
    (check.fake / "loads").write_text("1.50\n")
    assert sorted(tmp_path.rglob("*")) == before
    assert check.calls("make") == check.calls("uv") == []


def test_stopping_brings_the_stack_down(check):
    (check.fake / "hold").touch()
    (check.fake / "stacks" / "rover-link").touch()
    process = subprocess.Popen(
        check.command, env=check.env, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True
    )
    try:
        deadline = time.monotonic() + HANG_S
        while not (check.fake / "holding").exists():
            assert process.poll() is None and time.monotonic() < deadline
            time.sleep(0.01)
        process.send_signal(signal.SIGTERM)
        output = process.communicate(timeout=HANG_S)[0]
    finally:
        process.kill()  # nothing stays behind when this fails
    assert process.returncode == 143, output
    assert os.listdir(check.fake / "stacks") == ["rover-link"]
    assert "STOPPED at step 11" in check.result()
    assert "RESULT" not in check.result()
