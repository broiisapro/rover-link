import json
import os
import re
import subprocess
import sys
from pathlib import Path

import pytest
import rover_link_harness
import yaml
from rover_link_harness.cli import app
from typer.testing import CliRunner

ROOT = Path(__file__).resolve().parents[2]
CI_WORKFLOW = ROOT / ".github" / "workflows" / "ci.yml"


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
    # Skipped counts as passed on GitHub. So it has to run after a failed job, and
    # on a draft, where every other job is skipped.
    assert required["if"] == "always()"


@pytest.mark.parametrize(
    ("results", "passes"),
    [
        (["success", "success"], True),
        (["success", "failure"], False),
        (["success", "cancelled"], False),
        (["success", "skipped"], False),
        ([], False),
    ],
)
def test_required_job_passes_only_when_every_job_did(results: list[str], passes: bool) -> None:
    """Runs the step's own script on made-up results."""
    (step,) = _ci_workflow()["jobs"]["required"]["steps"]
    needs = {f"job{number}": {"result": result} for number, result in enumerate(results)}
    env = {**os.environ, "NEEDS": json.dumps(needs)}
    ran = subprocess.run(["bash", "-e", "-c", step["run"]], env=env, capture_output=True)
    assert (ran.returncode == 0) is passes


@pytest.mark.parametrize(
    ("code", "says", "expected"),
    [
        (0, "netem: available", "available=true"),
        (2, "netem: unavailable", "available=false"),
        # What a missing command and an unknown subcommand look like.
        (2, "", None),
        (1, "", None),
        (0, "", None),
        (0, "netem: unavailable", None),
        (2, "netem: available", None),
    ],
)
def test_a_broken_netem_probe_fails_the_job(
    tmp_path: Path, code: int, says: str, expected: str | None
) -> None:
    fake = tmp_path / "uv"
    fake.write_text(f"#!/bin/sh\necho '{says}'\nexit {code}\n", encoding="utf-8")
    fake.chmod(0o755)
    output = tmp_path / "output"
    output.touch()
    env = {
        **os.environ,
        "PATH": f"{tmp_path}:{os.environ['PATH']}",
        "GITHUB_OUTPUT": str(output),
    }
    ran = subprocess.run([CI_WORKFLOW.parents[1] / "probe-netem.sh"], env=env, capture_output=True)
    assert (ran.returncode == 0) is (expected is not None)
    assert output.read_text(encoding="utf-8").strip() == (expected or "")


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
    summary = tmp_path / "summary"
    summary.touch()
    env = {
        **os.environ,
        "EVENT": event,
        "GITHUB_OUTPUT": str(output),
        "GITHUB_STEP_SUMMARY": str(summary),
    }
    subprocess.run(["bash", "-e", "-c", step["run"]], cwd=repo, env=env, check=True)
    decision = output.read_text(encoding="utf-8").strip()
    # A run that tested nothing has to say so.
    assert ("was not tested" in summary.read_text(encoding="utf-8")) is (decision == "stack=false")
    return decision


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


def test_stack_steps_are_skipped_only_on_a_clear_no() -> None:
    """The conditions word for word: a slip in one could skip every test, still green."""
    jobs = _ci_workflow()["jobs"]
    assert jobs["changes"]["outputs"] == {"stack": "${{ steps.decide.outputs.stack }}"}
    stack = "needs.changes.outputs.stack != 'false'"
    special = {
        "load sch_netem and probe again": "steps.probe.outputs.available == 'false'",
        "integration tests": f"{stack} && steps.netem.outputs.available != 'false'",
        "integration tests that do not need netem": "steps.netem.outputs.available == 'false'",
        "smoke gate": f"matrix.part == 1 && {stack} && steps.netem.outputs.available != 'false'",
        "keep the logs of a failed run": "failure()",
        "summary": f"always() && {stack}",
    }
    for name in STACK_JOBS:
        assert jobs[name]["needs"] == "changes"
        assert "needs.changes" not in jobs[name]["if"], f"{name} would be skipped as a whole"
        for step in jobs[name]["steps"]:
            assert step["if"] == special.get(step.get("name"), stack), step
    ids = {step["id"] for step in jobs["integration-smoke"]["steps"] if "id" in step}
    assert {"probe", "modprobe", "netem"} <= ids


def _part(
    tmp_path: Path, part: int, parts: int, *options: str, tests: Path = ROOT / "tests"
) -> set[str]:
    """The files one machine would test, from the script itself with a stand-in for uv."""
    fake = tmp_path / "uv"
    fake.write_text('#!/bin/sh\nprintf "%s\\n" "$@"\n', encoding="utf-8")
    fake.chmod(0o755)
    (tmp_path / "tests").unlink(missing_ok=True)
    (tmp_path / "tests").symlink_to(tests)
    ran = subprocess.run(
        [ROOT / ".github/integration-tests.sh", str(part), str(parts), *options],
        cwd=tmp_path,
        env={**os.environ, "PATH": f"{tmp_path}:{os.environ['PATH']}"},
        capture_output=True,
        text=True,
    )
    assert ran.returncode == 0, ran.stderr
    given = re.findall(r"^tests/integration/\S+\.py$", ran.stdout, re.MULTILINE)
    assert len(given) == len(set(given))
    return set(given)


def test_the_machines_together_run_every_integration_test_once(tmp_path: Path) -> None:
    job = _ci_workflow()["jobs"]["integration-smoke"]
    parts = job["strategy"]["matrix"]["part"]
    assert parts == list(range(1, len(parts) + 1))
    assert job["env"]["PARTS"] == "${{ strategy.job-total }}"
    dealt = [_part(tmp_path, part, len(parts)) for part in parts]
    files = {f"tests/integration/{f.name}" for f in (ROOT / "tests/integration").glob("test_*.py")}
    assert set().union(*dealt) == files
    assert sum(map(len, dealt)) == len(files)


def test_the_machines_find_every_file_that_pytest_finds(tmp_path: Path) -> None:
    folder = tmp_path / "other" / "integration"
    (folder / "sub").mkdir(parents=True)
    for name in ("test_a.py", "b_test.py", "sub/test_c.py", "conftest.py", "helper.py"):
        (folder / name).write_text("def test_it(): pass\n", encoding="utf-8")
    listed = subprocess.run(
        [
            sys.executable,
            "-m",
            "pytest",
            "--collect-only",
            "-q",
            "--rootdir",
            folder.parent,
            folder,
        ],
        cwd=folder.parent,
        capture_output=True,
        text=True,
    )
    collected = set(re.findall(r"^(\S+\.py)::", listed.stdout, re.MULTILINE))
    assert len(collected) == 3, listed.stdout + listed.stderr
    dealt = [_part(tmp_path, part, 2, tests=folder.parent) for part in (1, 2)]
    assert set().union(*dealt) == {f"tests/{name}" for name in collected}


def test_runners_without_netem_skip_every_test_that_impairs_the_link(tmp_path: Path) -> None:
    runs = _part(tmp_path, 1, 1, "--without-netem")
    for name in ("netem_apply", "bypass", "sweep_smoke", "session_stability", "zenoh_priority"):
        assert f"tests/integration/test_{name}.py" not in runs
    # And the rest does run.
    assert "tests/integration/test_stack_smoke.py" in runs


def test_a_part_without_tests_fails(tmp_path: Path) -> None:
    """Without file names pytest would run every test, on every machine."""
    with pytest.raises(AssertionError, match="has no tests"):
        _part(tmp_path, 999, 999)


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


def _bridge() -> dict:
    return yaml.safe_load((ROOT / "docker/compose.foxglove.yaml").read_text())["services"]


def _bridge_parameters() -> dict:
    command = _bridge()["foxglove"]["command"]
    pairs = [command[i + 1].split(":=", 1) for i, word in enumerate(command) if word == "-p"]
    return {name: yaml.safe_load(value) for name, value in pairs}


def _layout_paths() -> set[str]:
    """Every message path the browser layout subscribes to."""
    layout = json.loads((ROOT / "dashboards/lichtblick-layout.json").read_text())
    paths = set()
    for panel in layout["configById"].values():
        paths |= {path["value"] for path in panel.get("paths", [])}
        if "xAxisPath" in panel:
            paths.add(panel["xAxisPath"]["value"])
        if "imageMode" in panel:
            paths.add(panel["imageMode"]["imageTopic"])
    return paths


def test_browser_dashboard_pulls_nothing_extra_over_the_radio() -> None:
    topics = yaml.safe_load((ROOT / "configs/topics.yaml").read_text())["topics"]
    at_base = {topic["name"] for topic in topics if "base" in (topic["pub"], *topic["sub"])}
    offered = _bridge_parameters()["topic_whitelist"]
    assert len(offered) == len(set(offered))
    assert set(offered) <= at_base
    assert set(offered) == {re.split(r"[.{]", path)[0] for path in _layout_paths()}


def test_browser_dashboard_reads_fields_that_exist() -> None:
    types = {
        topic["name"]: topic["type"].split("/")[-1]
        for topic in yaml.safe_load((ROOT / "configs/topics.yaml").read_text())["topics"]
    }
    for path in _layout_paths():
        topic, *names = re.findall(r"^[^.{]+|(?<=[.{])\w+", path)
        if names:
            source = ROOT / f"ros_ws/src/rover_link_msgs/msg/{types[topic]}.msg"
            fields = set(re.findall(r"^\S+ (\w+)$", source.read_text(), re.MULTILINE))
            assert set(names) <= fields, path


def test_browser_dashboard_can_only_read_and_only_from_this_computer() -> None:
    # Without this list the bridge would also accept messages from the browser.
    assert _bridge_parameters()["capabilities"] == ["connectionGraph"]
    assert all(port.startswith("127.0.0.1:") for port in _bridge()["base"]["ports"])
    base = yaml.safe_load((ROOT / "docker/compose.yaml").read_text())["services"]["base"]
    assert "ports" not in base
    own = _bridge()["foxglove"]["environment"]
    assert own == {name: base["environment"][name] for name in own}
