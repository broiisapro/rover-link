import importlib
import importlib.util
import inspect
import sys
from types import ModuleType

import pytest
from rover_link_harness.cli import app
from typer.testing import CliRunner

runner = CliRunner()

SUBCOMMANDS = [
    "probe",
    "up",
    "down",
    "status",
    "apply",
    "clear",
    "run-condition",
    "sweep",
    "analyze",
    "gate",
    "report",
    "bypass-check",
    "demo",
    "rrd-check",
    "scenario",
    "traces",
]

# Subcommands whose module is still an unimplemented stub. Entries are removed
# as each module lands its real behaviour; the test below also skips a module
# that has been implemented since.
STUBS = {
    "bypass-check": ("rover_link_harness.bypass", ["--out", "bypass.json"]),
}


def _still_raises_not_implemented(module_name: str) -> bool:
    if importlib.util.find_spec(module_name) is None:
        return True
    module = importlib.import_module(module_name)
    return "raise NotImplementedError" in inspect.getsource(module.main)


def test_help_lists_all_subcommands() -> None:
    result = runner.invoke(app, ["--help"])

    assert result.exit_code == 0
    for name in SUBCOMMANDS:
        assert name in result.stdout


@pytest.mark.parametrize(
    ("subcommand", "module_name", "args"),
    [(name, module, args) for name, (module, args) in STUBS.items()],
)
def test_errors_nonzero(subcommand: str, module_name: str, args: list[str]) -> None:
    if not _still_raises_not_implemented(module_name):
        pytest.skip(f"{module_name} is implemented")

    result = runner.invoke(app, [subcommand, *args])

    assert result.exit_code == 2
    error_lines = [line for line in result.stderr.splitlines() if line.strip()]
    assert error_lines == [f"ERROR: NOT IMPLEMENTED: {subcommand}"]


def error_lines(result) -> list[str]:
    return [line for line in result.stderr.splitlines() if line.strip()]


class FakeModule(ModuleType):
    """A harness module whose main records the options it was called with."""

    def __init__(self, name: str) -> None:
        super().__init__(name)
        self.calls: list[dict[str, object]] = []

    def main(self, **options: object) -> int:
        self.calls.append(options)
        return 3


@pytest.fixture
def fake_module(monkeypatch):
    def install(name: str) -> FakeModule:
        full = f"rover_link_harness.{name}"
        parent = full.rpartition(".")[0]
        if parent != "rover_link_harness":
            monkeypatch.setitem(sys.modules, parent, ModuleType(parent))
        module = FakeModule(full)
        monkeypatch.setitem(sys.modules, full, module)
        return module

    return install


@pytest.fixture
def missing_module(monkeypatch):
    """Make a module look absent even after it has been written."""

    def remove(name: str) -> None:
        full = f"rover_link_harness.{name}"

        class Finder:
            @staticmethod
            def find_spec(fullname, path=None, target=None):
                if fullname == full:
                    raise ModuleNotFoundError(f"No module named {full!r}", name=full)
                return None

        for loaded in [m for m in sys.modules if m == full or m.startswith(f"{full}.")]:
            monkeypatch.delitem(sys.modules, loaded)
        monkeypatch.setattr(sys, "meta_path", [Finder, *sys.meta_path])

    return remove


@pytest.fixture
def realism_yaml(tmp_path):
    path = tmp_path / "realism.yaml"
    path.write_text("kind: realism\n", encoding="utf-8")
    return str(path)


def test_help_lists_traces_fetch() -> None:
    result = runner.invoke(app, ["traces", "--help"])

    assert result.exit_code == 0
    assert "fetch" in result.stdout


@pytest.mark.parametrize(
    ("args", "module_name", "options"),
    [
        (["scenario", "x", "--out", "y"], "scenario", {"file": "x", "out": "y"}),
        (["traces", "fetch"], "traces.fetch", {"offline": False}),
        (["traces", "fetch", "--offline"], "traces.fetch", {"offline": True}),
        (["report", "a", "--compare", "b"], "realism.report", {"dir": "a", "compare": "b"}),
        (["report", "a"], "report", {"directory": "a", "resume_line": False}),
        (["up"], "compose", {"action": "up", "profile": "tuned"}),
        (["up", "--profile", "tuned-dual"], "compose", {"action": "up", "profile": "tuned-dual"}),
        (
            ["run-condition", "m", "--condition", "c", "--profile", "tuned-dual", "--out", "o"],
            "sweep",
            {
                "action": "run-condition",
                "matrix": "m",
                "condition": "c",
                "profile": "tuned-dual",
                "out": "o",
                "rep": 1,
            },
        ),
        (
            ["sweep", "missing.yaml", "--out", "o"],
            "sweep",
            {
                "action": "sweep",
                "matrix": "missing.yaml",
                "out": "o",
                "reps": 1,
                "resume": False,
            },
        ),
        (
            ["gate", "d", "--gates", "missing.yaml"],
            "gates",
            {"directory": "d", "gates": "missing.yaml"},
        ),
    ],
)
def test_dispatch(args, module_name, options, fake_module) -> None:
    module = fake_module(module_name)
    result = runner.invoke(app, args)

    assert module.calls == [options], result.output
    assert result.exit_code == 3


def test_realism_files_go_to_the_realism_modules(fake_module, realism_yaml) -> None:
    sweep = fake_module("realism.sweep")
    gates = fake_module("realism.gates")

    runner.invoke(app, ["sweep", realism_yaml, "--out", "o", "--reps", "2", "--resume"])
    runner.invoke(app, ["gate", "d", "--gates", realism_yaml])

    assert sweep.calls == [
        {"action": "sweep", "matrix": realism_yaml, "out": "o", "reps": 2, "resume": True}
    ]
    assert gates.calls == [{"directory": "d", "gates": realism_yaml}]


@pytest.mark.parametrize("text", ["conditions: []\n", "- a\n", "a: [\n", ""])
def test_other_sweep_files_keep_going_to_the_sweep_module(text, fake_module, tmp_path) -> None:
    module = fake_module("sweep")
    matrix = tmp_path / "matrix.yaml"
    matrix.write_text(text, encoding="utf-8")

    runner.invoke(app, ["sweep", str(matrix), "--out", "o"])

    assert len(module.calls) == 1


@pytest.mark.parametrize(
    ("args", "module_name", "command"),
    [
        (["scenario", "x", "--out", "y"], "scenario", "scenario"),
        (["traces", "fetch"], "traces", "traces fetch"),
        (["report", "a", "--compare", "b"], "realism", "report"),
        (["sweep", "REALISM", "--out", "o"], "realism", "sweep"),
        (["gate", "d", "--gates", "REALISM"], "realism", "gate"),
    ],
)
def test_missing_module_is_not_implemented(
    args, module_name, command, missing_module, realism_yaml
) -> None:
    missing_module(module_name)

    result = runner.invoke(app, [realism_yaml if arg == "REALISM" else arg for arg in args])

    assert result.exit_code == 2
    assert error_lines(result) == [f"ERROR: NOT IMPLEMENTED: {command}"]


def test_missing_module_in_an_existing_package_is_not_implemented(
    fake_module, missing_module
) -> None:
    fake_module("traces.other")
    missing_module("traces.fetch")

    result = runner.invoke(app, ["traces", "fetch"])

    assert result.exit_code == 2
    assert error_lines(result) == ["ERROR: NOT IMPLEMENTED: traces fetch"]


@pytest.mark.parametrize("broken", ["not_installed", "rover_link_harness.traces.not_written"])
def test_import_error_inside_an_existing_module_is_a_real_error(
    broken, tmp_path, monkeypatch, missing_module
) -> None:
    package = tmp_path / "traces"
    package.mkdir()
    (package / "__init__.py").write_text("", encoding="utf-8")
    (package / "fetch.py").write_text(f"import {broken}\n", encoding="utf-8")
    import rover_link_harness

    for loaded in [m for m in sys.modules if m.startswith("rover_link_harness.traces")]:
        monkeypatch.delitem(sys.modules, loaded)
    monkeypatch.setattr(rover_link_harness, "__path__", [str(tmp_path)])

    result = runner.invoke(app, ["traces", "fetch"])

    assert result.exit_code == 1
    assert error_lines(result) == [f"ERROR: No module named '{broken}'"]


def test_up_with_a_missing_overlay_prints_one_line() -> None:
    result = runner.invoke(app, ["up", "--compose", "docker/no-such-overlay.yaml"])

    assert result.exit_code == 1
    (line,) = error_lines(result)
    assert line.startswith("ERROR: compose file not found: ")
    assert line.endswith("docker/no-such-overlay.yaml")


@pytest.mark.parametrize(
    ("args", "module_name"),
    [
        (["up"], "compose"),
        (["sweep", "missing.yaml", "--out", "o"], "sweep"),
        (["sweep", "REALISM", "--out", "o"], "realism.sweep"),
    ],
)
def test_compose_files_are_passed_in_order(
    args, module_name, fake_module, realism_yaml, monkeypatch
) -> None:
    module = fake_module(module_name)
    seen: list[object] = []

    def main(*, compose_files=(), **options: object) -> int:
        seen.append(compose_files)
        return 0

    monkeypatch.setattr(module, "main", main, raising=False)
    args = [realism_yaml if arg == "REALISM" else arg for arg in args]

    result = runner.invoke(app, [*args, "--compose", "b.yaml", "--compose", "a.yaml"])

    assert result.exit_code == 0, result.output
    assert seen == [["b.yaml", "a.yaml"]]


def test_sweep_never_ignores_compose_files(fake_module) -> None:
    """Measuring the base stack under an overlay's name would be a wrong result."""
    module = fake_module("sweep")

    result = runner.invoke(app, ["sweep", "m.yaml", "--out", "o", "--compose", "a.yaml"])

    assert module.calls == []
    assert result.exit_code == 2
    assert error_lines(result) == ["ERROR: NOT IMPLEMENTED: sweep --compose"]


def test_report_refuses_a_resume_line_for_a_comparison(fake_module) -> None:
    module = fake_module("realism.report")

    result = runner.invoke(app, ["report", "a", "--compare", "b", "--resume-line"])

    assert module.calls == []
    assert result.exit_code == 2
    assert "cannot be combined" in result.stderr
