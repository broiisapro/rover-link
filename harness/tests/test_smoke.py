import json
import re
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


# Words C++ reserves. A message field with such a name passes every check here
# and then breaks the generated C++ code when the image is built.
CPP_RESERVED = frozenset(
    "alignas alignof and asm auto bool break case catch char class concept const constexpr "
    "continue decltype default delete do double else enum explicit export extern false float for "
    "friend goto if inline int long mutable namespace new noexcept not nullptr operator or private "
    "protected public register requires return short signed sizeof static struct switch template "
    "this throw true try typedef typeid typename union unsigned using virtual void volatile while "
    "xor".split()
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


ROOT = Path(__file__).resolve().parents[2]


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
