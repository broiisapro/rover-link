import os
import re
import subprocess
from pathlib import Path

import pytest
import rover_link_harness
import yaml
from rover_link_harness.cli import app
from typer.testing import CliRunner

CI_WORKFLOW = Path(__file__).resolve().parents[2] / ".github" / "workflows" / "ci.yml"


def test_version_output() -> None:
    result = CliRunner().invoke(app, ["--version"])

    assert result.exit_code == 0
    assert result.stdout.strip() == f"rover-link {rover_link_harness.__version__}"


def _ci_workflow() -> dict:
    config = yaml.safe_load(CI_WORKFLOW.read_text())
    # YAML 1.1 reads the bare key `on` as the boolean true.
    config["on"] = config.pop("on", None) or config.pop(True)
    return config


def test_ci_runs_for_pull_requests_main_and_by_hand() -> None:
    triggers = _ci_workflow()["on"]

    assert set(triggers) == {"pull_request", "push", "workflow_dispatch"}
    assert triggers["push"]["branches"] == ["main"]
    assert triggers["pull_request"]["branches"] == ["main"]
    # Without ready_for_review a draft that becomes ready would never be checked.
    assert set(triggers["pull_request"]["types"]) == {
        "opened",
        "synchronize",
        "reopened",
        "ready_for_review",
    }


def test_every_workflow_job_runs_on_github_arm_machines() -> None:
    for path in sorted(CI_WORKFLOW.parent.glob("*.yml")):
        text = path.read_text()
        assert "self-hosted" not in text, path.name
        assert "macOS" not in text, path.name
        for name, job in yaml.safe_load(text)["jobs"].items():
            assert job["runs-on"] == "ubuntu-24.04-arm", f"{path.name}: {name}"


def test_required_job_waits_for_every_other_job() -> None:
    jobs = _ci_workflow()["jobs"]
    required = jobs.pop("required")

    # A job missing from `needs` could fail without blocking a merge.
    assert set(required["needs"]) == set(jobs)
    # Without always() a failed job would skip `required` instead of failing it.
    assert "always()" in required["if"]


# Every word C++20 reserves. A message field with such a name passes every check here
# and then breaks the generated C++ code when the image is built.
CPP_RESERVED = frozenset(
    "alignas alignof and and_eq asm auto bitand bitor bool break case catch char char16_t "
    "char32_t char8_t class co_await co_return co_yield compl concept const const_cast "
    "consteval constexpr constinit continue decltype default delete do double dynamic_cast "
    "else enum explicit export extern false float for friend goto if inline int long mutable "
    "namespace new noexcept not not_eq nullptr operator or or_eq private protected public "
    "register reinterpret_cast requires return short signed sizeof static static_assert "
    "static_cast struct switch template this thread_local throw true try typedef typeid "
    "typename union unsigned using virtual void volatile wchar_t while xor xor_eq".split()
)


def test_no_message_field_is_a_reserved_word() -> None:
    messages = sorted((CI_WORKFLOW.parents[2] / "ros_ws/src/rover_link_msgs/msg").glob("*.msg"))
    assert messages
    fields = [
        (message.name, line.split()[1])
        for message in messages
        for line in message.read_text(encoding="utf-8").splitlines()
        if line.strip() and not line.startswith("#")
    ]
    assert [field for field in fields if field[1] in CPP_RESERVED] == []


STACK_JOBS = ("ros-build-test", "integration-smoke")


def _commit(repo: Path, message: str) -> None:
    identity = ["-c", "user.name=t", "-c", "user.email=t@example.invalid"]
    for args in (["add", "-A"], ["commit", "-q", "--allow-empty", "-m", message]):
        subprocess.run(["git", *identity, *args], cwd=repo, check=True)


def _decide(tmp_path: Path, changed: list[str], event: str = "pull_request") -> str:
    """Run the workflow's own script on a repository with these files changed."""
    repo = tmp_path / "repo"
    repo.mkdir()
    subprocess.run(["git", "init", "-q", "."], cwd=repo, check=True)
    _commit(repo, "base")
    for name in changed:
        path = repo / name
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text("changed\n", encoding="utf-8")
    _commit(repo, "change")

    (step,) = [s for s in _ci_workflow()["jobs"]["changes"]["steps"] if s.get("id") == "decide"]
    output = tmp_path / "output"
    env = {**os.environ, "EVENT": event, "GITHUB_OUTPUT": str(output)}
    subprocess.run(["bash", "-e", "-c", step["run"]], cwd=repo, env=env, check=True)
    return output.read_text(encoding="utf-8").strip()


@pytest.mark.parametrize(
    "changed", [["docs/architecture.md"], ["README.md", "docs/images/a.svg"], ["LICENSE"]]
)
def test_docs_only_changes_skip_the_stack(tmp_path: Path, changed: list[str]) -> None:
    assert _decide(tmp_path, changed) == "stack=false"


@pytest.mark.parametrize(
    "changed",
    [
        ["ros_ws/src/rover_sim/rover_sim/sim_node.py"],
        ["docs/architecture.md", "configs/topics.yaml"],
        ["docker/apt-packages.txt"],
        [".github/workflows/ci.yml"],
        ["ros_ws/src/rover_sim/README.txt"],
        ["harness/docs/helper.py"],
        [],
    ],
)
def test_any_other_change_runs_the_stack(tmp_path: Path, changed: list[str]) -> None:
    assert _decide(tmp_path, changed) == "stack=true"


def test_moving_code_into_docs_runs_the_stack(tmp_path: Path) -> None:
    # Git reports a move as the new name only, unless told otherwise.
    (step,) = [s for s in _ci_workflow()["jobs"]["changes"]["steps"] if s.get("id") == "decide"]
    assert "--no-renames" in step["run"]


@pytest.mark.parametrize("event", ["push", "workflow_dispatch"])
def test_main_and_manual_runs_never_skip(tmp_path: Path, event: str) -> None:
    assert _decide(tmp_path, ["docs/architecture.md"], event) == "stack=true"


def test_skipping_happens_in_steps_so_every_job_reports() -> None:
    jobs = _ci_workflow()["jobs"]
    for name in STACK_JOBS:
        assert jobs[name]["needs"] == "changes"
        assert "needs.changes" not in jobs[name]["if"], f"{name} would be skipped as a whole"
        for step in jobs[name]["steps"]:
            assert "if" in step, f"{name}: {step.get('name', step.get('uses'))} always runs"


def test_runners_without_netem_skip_every_test_that_impairs_the_link() -> None:
    root = CI_WORKFLOW.parents[2]
    needs_netem = {
        path.relative_to(root).as_posix()
        for path in (root / "tests" / "integration").glob("test_*.py")
        if re.search(r'netem|"apply"|import bypass|bypass-check', path.read_text(encoding="utf-8"))
    }
    assert "tests/integration/test_session_stability.py" in needs_netem

    (step,) = [
        step
        for step in _ci_workflow()["jobs"]["integration-smoke"]["steps"]
        if step.get("name") == "integration tests that do not need netem"
    ]
    skipped = set(re.findall(r"--ignore=(\S+)", step["run"]))
    assert needs_netem <= skipped, f"would fail there: {sorted(needs_netem - skipped)}"
