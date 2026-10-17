import rover_link_harness
from rover_link_harness.cli import app
from typer.testing import CliRunner


def test_version_output() -> None:
    result = CliRunner().invoke(app, ["--version"])

    assert result.exit_code == 0
    assert result.stdout.strip() == f"rover-link {rover_link_harness.__version__}"
