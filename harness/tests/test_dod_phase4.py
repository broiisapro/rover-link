"""``scripts/dod/phase4.sh`` against fake commands, like ``test_dod_phase1.py``."""

from __future__ import annotations

import re
from pathlib import Path

import pytest
import yaml
from test_dod_phase1 import SAY, Check
from test_quiet_session import make_repo

ROOT = Path(__file__).resolve().parents[2]
SCRIPT = ROOT / "scripts" / "dod" / "phase4.sh"
BUG_TESTS = (
    "test_mahimahi_bins_bytes_conserved",
    "test_schedule_time_alignment",
    "test_rescale_preserves_order_and_outages",
    "test_fit_ge_recovers_params",
    "test_player_no_ground_truth_leak",
)
STEPS = (
    "clone sync image architecture test_host test_ros traces trace_tests bug_tests leak_test "
    "probe bypass sweep analyze gate "
    "realism_sweep realism_analyze realism_gate comparison page"
).split()
REPORT = """\
# Rover Link: traces and scenarios

## Static sweep vs trace-driven

| profile | windows | number | teleop p95 MAPE % (of) |
|---|---|---|---|
| baseline | all | 60 | 41 (58) |
| tuned | all | 60 | 22 (60) |
"""
PLOT = "results/published-realism/plots/static_vs_trace.png"

UV = r"""
echo "uv $*" >> "$FAKE/calls"
[ "$1" = run ] || exit 0
shift
table() { for ((i = 0; i <= $2; i++)); do echo a,contended,b; done > "$1"; }
case "$1 $2 $3" in
  "rover-link probe "*) say probe "netem: available" ;;
  "rover-link bypass-check "*)
    say bypass "BYPASS CHECK PASSED: 0 teleop msgs delivered in blackout; failsafe engaged in 9" ;;
  "rover-link traces fetch")
    if [ "$4" = --offline ]; then say offline "TRACES OK (offline): sample + synthetic"
    else say traces "TRACES OK: 16/16 verified"; fi ;;
  "rover-link sweep configs/sweeps/quick.yaml")
    mkdir -p results/quick; say sweep "SWEEP COMPLETE: 12/12 cells" ;;
  "rover-link sweep configs/sweeps/realism_quick.yaml")
    mkdir -p results/realism_quick; say realism-sweep "SWEEP COMPLETE: 12/12 cells" ;;
  "rover-link analyze results/quick")
    mkdir -p results/quick/plots; table results/quick/summary.csv 12
    for plot in teleop_p95_vs_loss video_stall_vs_rate telemetry_delivery_vs_loss; do
      echo png > "results/quick/plots/$plot.png"
    done ;;
  "rover-link analyze results/realism_quick")
    table results/realism_quick/summary_realism.csv "$(say rows 12)" ;;
  "rover-link gate results/quick") say gate "GATES: 9/9 PASSED" ;;
  "rover-link gate results/realism_quick") say realism-gate "GATES: 4/4 PASSED" ;;
  "rover-link report results/realism_quick")
    mkdir -p results/realism_quick/plots
    echo png > results/realism_quick/plots/static_vs_trace.png
    say report "$REPORT" > results/realism_quick/report.md ;;
  "python -m rover_link_harness.site")
    mkdir -p _site/plots; echo png > _site/plots/static_vs_trace.png
    say page "<h2>Realism</h2>" > _site/index.html ;;
  "pytest harness/tests -k") say trace-tests "211 passed, 400 deselected in 9.10s" ;;
  "pytest tests/integration -k") say leak "1 passed, 60 deselected in 1.10s" ;;
esac
"""


class Check4(Check):
    def __init__(self, tmp_path: Path, repo: Path) -> None:
        super().__init__(tmp_path, repo)
        path = tmp_path / "bin" / "uv"
        path.write_text(f"#!/bin/bash\n{SAY}{UV}")
        path.chmod(0o755)
        (tmp_path / "bin" / "cp").unlink()
        self.env["REPORT"] = REPORT
        self.command[1] = str(SCRIPT)


def repo_files() -> dict[str, str]:
    services = "services: {}\n"
    return {f"tests/{name}.py": f"def {name}():\n    pass\n" for name in BUG_TESTS} | {
        "docker/compose.yaml": services,
        "docker/compose.trace.yaml": services,
        "results/published/summary.csv": "a\n1\n",
        "results/published-realism/summary_realism.csv": "a\n1\n",
        "README.md": f"![Predicted and measured]({PLOT})\n",
    }


@pytest.fixture(scope="module")
def repo(tmp_path_factory) -> Path:
    return make_repo(tmp_path_factory.mktemp("repo"), repo_files())


@pytest.fixture
def check(tmp_path, repo) -> Check4:
    return Check4(tmp_path, repo)


def failed(check: Check4) -> list[str]:
    return [name for name, verdict in check.verdicts().items() if verdict == "FAIL"]


def test_everything_passes(check):
    result = check.run()
    assert result.returncode == 0, result.stdout + result.stderr
    assert check.verdicts() == dict.fromkeys(STEPS, "PASS")
    assert list(check.verdicts()) == STEPS
    assert "RESULT: PASS, all 20 steps passed" in check.result()
    down = [call for call in check.calls("docker compose") if " down " in call]
    assert down and all("docker/compose.trace.yaml" in call for call in down)


@pytest.mark.parametrize(
    ("answer", "text", "step"),
    [
        ("traces", "TRACES OK: 15/16 verified", "traces"),
        ("traces", "TRACES OK: 0/0 verified", "traces"),
        ("trace-tests", "1 failed, 210 passed in 9.10s", "trace_tests"),
        ("trace-tests", "400 deselected in 1.10s", "trace_tests"),
        ("leak", "1 skipped, 60 deselected in 0.10s", "leak_test"),
        ("gate", "GATES: 8/9 PASSED", "gate"),
        ("realism-sweep", "SWEEP COMPLETE: 11/12 cells", "realism_sweep"),
        ("rows", "11", "realism_analyze"),
        ("realism-gate", "GATES: 3/4 PASSED", "realism_gate"),
        ("report", REPORT.replace("## Static", "## The static"), "comparison"),
        ("report", REPORT.replace("| tuned | all", "| tuned | without an outage"), "comparison"),
        ("report", f"**Do not quote these numbers.** 1 runs\n{REPORT}", "comparison"),
        ("page", "<h2>Results</h2>", "page"),
    ],
)
def test_one_wrong_answer_fails_its_step(check, answer, text, step):
    """All of these end with exit code 0, so only the output tells."""
    (check.fake / "say" / answer).write_text(text)
    assert check.run().returncode == 1
    after = ["bug_tests"] if step == "trace_tests" else []
    if step == "traces":
        after = [name for name in STEPS if name in ("realism_sweep", "realism_analyze")]
        after += ["realism_gate", "comparison"]
    assert failed(check) == [step, *after]


def test_the_samples_do_when_a_source_is_down(check):
    (check.fake / "fail" / "traces").touch()
    (check.fake / "say" / "traces").write_text(
        "ERROR: raca-car-1: download failed: TimeoutError()\nTRACES FAILED: 15/16 verified"
    )
    result = check.run()
    assert result.returncode == 0, check.result()
    assert "note: a source of the recorded traces is down" in check.result()


def test_a_changed_trace_is_not_excused_by_the_samples(check):
    (check.fake / "fail" / "traces").touch()
    (check.fake / "say" / "traces").write_text(
        "ERROR: raca-car-1: SHA-256 is 1234\nTRACES FAILED: 15/16 verified"
    )
    assert check.run().returncode == 1
    assert "traces" in failed(check) and "raca-car-1: SHA-256 is 1234" in check.result()


@pytest.mark.parametrize("gone", BUG_TESTS)
def test_all_bug_tests_have_to_exist(tmp_path, gone):
    files = repo_files()
    del files[f"tests/{gone}.py"]
    check = Check4(tmp_path, make_repo(tmp_path / "repo", files))
    assert check.run().returncode == 1
    assert failed(check) == ["bug_tests"]
    assert f"there is no {gone}" in check.result()


@pytest.mark.parametrize(
    ("path", "steps"),
    [
        ("results/published/summary.csv", ["comparison"]),
        ("results/published-realism/summary_realism.csv", ["page"]),
    ],
)
def test_the_published_results_are_part_of_it(tmp_path, path, steps):
    files = repo_files()
    del files[path]
    check = Check4(tmp_path, make_repo(tmp_path / "repo", files))
    assert check.run().returncode == 1
    assert failed(check) == steps
    assert f"{path} does not exist" in check.result()


def test_the_readme_has_to_show_the_plot(tmp_path):
    check = Check4(tmp_path, make_repo(tmp_path / "repo", repo_files() | {"README.md": PLOT}))
    assert check.run().returncode == 1
    assert failed(check) == ["page"]


def test_steps_that_measure_wait_for_a_quiet_machine(check):
    (check.fake / "busy").touch()  # from the image build on
    check.env["RLS_WAIT_MAX_S"] = "0"
    check.run()
    waited = re.findall(r"(\w+) starts on a busy machine", check.result())
    assert waited == ["bypass", "sweep", "realism_sweep"]


def test_a_dry_run_prints_the_plan_and_changes_nothing(check, tmp_path):
    before = sorted(tmp_path.rglob("*"))
    result = check.run("--dry-run")
    assert result.returncode == 0, result.stderr
    assert re.findall(r"^ ?\d+\. (\w+)", result.stdout, re.M) == STEPS
    assert sorted(tmp_path.rglob("*")) == before
    assert check.calls("") == []


def test_the_expected_numbers_are_those_of_the_committed_files():
    sweep = ROOT / "configs" / "sweeps" / "realism_quick.yaml"
    gates = ROOT / "configs" / "gates" / "phase4.yaml"
    matrix = yaml.safe_load(sweep.read_text())
    cells = len(matrix["traces"] + matrix["scenarios"]) * len(matrix["profiles"])
    count = len(yaml.safe_load(gates.read_text())["gates"])
    text = SCRIPT.read_text()
    assert f"SWEEP COMPLETE: {cells}/{cells} cells" in text
    assert f"GATES: {count}/{count} PASSED" in text
