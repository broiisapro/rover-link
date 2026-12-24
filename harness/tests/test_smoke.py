from pathlib import Path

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
