import importlib
import importlib.util
import inspect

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
]

# Subcommands whose module is still an unimplemented stub. Entries are removed
# as each module lands its real behaviour; the test below also skips a module
# that has been implemented since.
STUBS = {
    "bypass-check": ("rover_link_harness.bypass", ["--out", "bypass.json"]),
    "demo": ("rover_link_harness.demo", ["--rrd", "demo.rrd"]),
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
