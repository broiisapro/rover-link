"""``scripts/dod/phase2.sh`` against fake commands, like ``test_dod_phase1.py``."""

from __future__ import annotations

import os
import re
import signal
import subprocess
import time
from pathlib import Path

import pytest
import yaml
from rover_link_harness.sweep import expand_cells, load_matrix
from test_dod_phase1 import SAY, Check
from test_quiet_session import HANG_S, make_repo

ROOT = Path(__file__).resolve().parents[2]
SCRIPT = ROOT / "scripts" / "dod" / "phase2.sh"
BUG_TESTS = ("test_fec_recovers_any_m_losses", "test_failover_no_duplicate_delivery")

STEPS = (
    "clone sync image architecture test_host test_ros bug_tests probe bypass sweep analyze gate "
    "failover_sweep failover_analyze failover_gate fec_sweep fec_analyze fec_gate "
    "foxglove weekly"
).split()

# table <folder> <rows>: a summary.csv, with a contended cell where a test wants one
UV = r"""
echo "uv $*" >> "$FAKE/calls"
[ "$1" = run ] || exit 0
shift
table() {
  mkdir -p "$1/plots"
  { echo a,contended,b; for ((i = 0; i < $2; i++)); do echo 1,False,1; done; } > "$1/summary.csv"
  [ ! -e "$FAKE/contended-${1##*/}" ] || sed -i.bak '2s/False/True/' "$1/summary.csv"
}
case "$1 $2 $3" in
  "rover-link probe "*) say probe "netem: available" ;;
  "rover-link bypass-check "*)
    say bypass "BYPASS CHECK PASSED: 0 teleop msgs delivered in blackout; failsafe engaged in 9" ;;
  "rover-link sweep configs/sweeps/quick.yaml")
    mkdir -p results/quick; say sweep "SWEEP COMPLETE: 12/12 cells" ;;
  "rover-link sweep configs/sweeps/failover.yaml")
    : > "$FAKE/stacks/$COMPOSE_PROJECT_NAME"
    if [ -e "$FAKE/hold" ]; then : > "$FAKE/holding"; while :; do sleep 0.05; done; fi
    rm "$FAKE/stacks/$COMPOSE_PROJECT_NAME"
    mkdir -p results/failover; say failover-sweep "SWEEP COMPLETE: 6/6 cells" ;;
  "rover-link sweep configs/sweeps/fec.yaml")
    mkdir -p results/fec; say fec-sweep "SWEEP COMPLETE: 27/27 cells" ;;
  "rover-link analyze results/quick")
    table results/quick 12
    for plot in teleop_p95_vs_loss video_stall_vs_rate telemetry_delivery_vs_loss; do
      echo png > "results/quick/plots/$plot.png"
    done ;;
  "rover-link analyze results/failover")
    table results/failover 6
    cd results/failover && { [ -e "$FAKE/one-table" ] || cp summary.csv summary_phase2.csv; } ;;
  "rover-link analyze results/fec") table results/fec 27 ;;
  "rover-link gate results/quick") say gate "GATES: 9/9 PASSED" ;;
  "rover-link gate results/failover") say failover-gate "GATES: 7/7 PASSED" ;;
  "rover-link gate results/fec") say fec-gate "GATES: 4/4 PASSED" ;;
  "pytest tests/integration -m") say foxglove "2 passed, 60 deselected in 40.10s" ;;
esac
"""

GH = r"""
echo "gh $*" >> "$FAKE/calls"
say weekly "success 3 2026-12-21T06:00:00Z $(git rev-parse HEAD)"
"""


class Check2(Check):
    def __init__(self, tmp_path: Path, repo: Path) -> None:
        super().__init__(tmp_path, repo)
        for name, body in {"uv": UV, "gh": GH}.items():
            path = tmp_path / "bin" / name
            path.write_text(f"#!/bin/bash\n{SAY}{body}")
            path.chmod(0o755)
        (tmp_path / "bin" / "cp").unlink()
        self.command[1] = str(SCRIPT)


def bug_test_files(names: tuple[str, ...]) -> dict[str, str]:
    files = {f"tests/{name}.py": f"def {name}():\n    pass\n" for name in names}
    services = "services: {}\n"
    return files | {"docker/compose.yaml": services, "docker/compose.dual.yaml": services}


@pytest.fixture(scope="module")
def repo(tmp_path_factory) -> Path:
    return make_repo(tmp_path_factory.mktemp("repo"), bug_test_files(BUG_TESTS))


@pytest.fixture
def check(tmp_path, repo) -> Check2:
    return Check2(tmp_path, repo)


def failed(check: Check2) -> list[str]:
    return [name for name, verdict in check.verdicts().items() if verdict == "FAIL"]


def test_everything_passes(check):
    result = check.run()
    assert result.returncode == 0, result.stdout + result.stderr
    assert check.verdicts() == dict.fromkeys(STEPS, "PASS")
    assert list(check.verdicts()) == STEPS
    assert "RESULT: PASS, all 20 steps passed" in check.result()
    assert "note: last weekly run: 2026-12-21T06:00:00Z of " in check.result()
    (sweep,) = check.calls("uv run rover-link sweep configs/sweeps/failover.yaml")
    assert "--compose docker/compose.dual.yaml" in sweep


@pytest.mark.parametrize(
    ("answer", "text", "step"),
    [
        ("gate", "GATES: 8/9 PASSED", "gate"),
        ("failover-sweep", "SWEEP COMPLETE: 5/6 cells", "failover_sweep"),
        ("failover-gate", "GATES: 6/7 PASSED", "failover_gate"),
        ("fec-sweep", "SWEEP COMPLETE: 26/27 cells", "fec_sweep"),
        ("fec-gate", "GATES: 3/4 PASSED", "fec_gate"),
        ("foxglove", "2 skipped, 60 deselected in 0.10s", "foxglove"),
        ("foxglove", "1 passed, 1 skipped, 60 deselected in 0.10s", "foxglove"),
        ("weekly", "failure 3 2026-12-21T06:00:00Z {head}", "weekly"),
        ("weekly", "success 9 2026-12-15T06:00:00Z {head}", "weekly"),  # a week was missed
        ("weekly", f"success 3 2026-12-21T06:00:00Z {'0' * 40}", "weekly"),  # of something else
        ("weekly", "", "weekly"),  # it never ran
    ],
)
def test_one_wrong_line_fails_only_its_step(check, repo, answer, text, step):
    """All of these end with exit code 0, so only the output tells."""
    head = subprocess.check_output(["git", "-C", repo, "rev-parse", "HEAD"], text=True).strip()
    (check.fake / "say" / answer).write_text(text.replace("{head}", head))
    assert check.run().returncode == 1
    assert failed(check) == [step]


def test_only_a_finished_run_on_main_counts(check):
    """Started by the schedule or by hand; pull requests run on their own branches."""
    check.run()
    (call,) = check.calls("gh run list")
    assert "--branch main" in call and "--status completed" in call
    assert "--event" not in call


@pytest.mark.parametrize("sweep", ["quick", "failover", "fec"])
def test_gates_on_contended_cells_do_not_pass(check, sweep):
    (check.fake / f"contended-{sweep}").touch()
    assert check.run().returncode == 1
    assert failed(check) == ["gate" if sweep == "quick" else f"{sweep}_gate"]


def test_the_failover_numbers_have_their_own_table(check):
    (check.fake / "one-table").touch()
    assert check.run().returncode == 1
    assert "failover_analyze" in failed(check)
    assert "results/failover/summary_phase2.csv is missing or empty" in check.result()


@pytest.mark.parametrize("gone", BUG_TESTS)
def test_both_bug_tests_have_to_exist(tmp_path, gone):
    names = tuple(name for name in BUG_TESTS if name != gone)
    check = Check2(tmp_path, make_repo(tmp_path / "repo", bug_test_files(names)))
    assert check.run().returncode == 1
    assert failed(check) == ["bug_tests"]
    assert f"there is no {gone}" in check.result()


def test_steps_that_measure_wait_for_a_quiet_machine(check):
    (check.fake / "busy").touch()  # from the image build on
    check.env["RLS_WAIT_MAX_S"] = "0"
    check.run()
    waited = re.findall(r"(\w+) starts on a busy machine", check.result())
    assert waited == ["bypass", "sweep", "failover_sweep", "fec_sweep"]


def test_a_dry_run_prints_the_plan_and_changes_nothing(check, tmp_path):
    before = sorted(tmp_path.rglob("*"))
    result = check.run("--dry-run")
    assert result.returncode == 0, result.stderr
    assert re.findall(r"^ ?\d+\. (\w+)", result.stdout, re.M) == STEPS
    assert sorted(tmp_path.rglob("*")) == before
    assert check.calls("") == []


def test_stopping_brings_the_two_radio_stack_down(check):
    """Its overlay has a network of its own, which stays without the file."""
    (check.fake / "hold").touch()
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
    assert os.listdir(check.fake / "stacks") == []
    down = [call for call in check.calls("docker compose") if " down " in call]
    assert down and all("docker/compose.dual.yaml" in call for call in down)
    assert "STOPPED at step 13" in check.result()


def test_the_expected_numbers_are_those_of_the_committed_files():
    text = SCRIPT.read_text()
    for name in ("failover", "fec"):
        reps = int(re.search(rf"sweeps/{name}\.yaml [^\n]*--reps (\d+)", text).group(1))
        cells = len(expand_cells(load_matrix(ROOT / f"configs/sweeps/{name}.yaml"), reps))
        assert f"SWEEP COMPLETE: {cells}/{cells} cells" in text, name
        gates = yaml.safe_load((ROOT / f"configs/gates/phase2_{name}.yaml").read_text())["gates"]
        assert f"expect_gates {len(gates)} results/{name}" in text, name
