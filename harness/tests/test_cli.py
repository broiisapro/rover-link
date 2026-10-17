import importlib.util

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

# Subcommands whose module is still an unimplemented stub. Entries are
# removed as each module lands its real behaviour.
MINIMAL_ARGS = {
    "up": [],
    "down": [],
    "status": [],
    "apply": [],
    "clear": [],
    "run-condition": [
        "matrix.yaml",
        "--condition",
        "c01",
        "--profile",
        "baseline",
        "--out",
        "out",
    ],
    "sweep": ["matrix.yaml", "--out", "out"],
    "analyze": ["out"],
    "gate": ["out", "--gates", "gates.yaml"],
    "report": ["out"],
    "bypass-check": ["--out", "bypass.json"],
    "demo": ["--rrd", "demo.rrd"],
}


def test_help_lists_all_subcommands() -> None:
    result = runner.invoke(app, ["--help"])

    assert result.exit_code == 0
    for name in SUBCOMMANDS:
        assert name in result.stdout


@pytest.mark.parametrize(("subcommand", "args"), MINIMAL_ARGS.items())
def test_errors_nonzero(subcommand: str, args: list[str]) -> None:
    result = runner.invoke(app, [subcommand, *args])

    assert result.exit_code == 2
    error_lines = [line for line in result.stderr.splitlines() if line.strip()]
    assert error_lines == [f"ERROR: NOT IMPLEMENTED: {subcommand}"]


def test_probe_not_implemented_while_module_absent() -> None:
    if importlib.util.find_spec("rover_link_harness.probe") is not None:
        pytest.skip("probe module is present")

    result = runner.invoke(app, ["probe"])

    assert result.exit_code == 2
    error_lines = [line for line in result.stderr.splitlines() if line.strip()]
    assert error_lines == ["ERROR: NOT IMPLEMENTED: probe"]
