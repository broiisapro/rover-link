"""The container and host must pin exactly the same rerun-sdk version."""

import tomllib
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[2]


def _version_from_pin(line: str, where: str) -> str:
    assert line.startswith("rerun-sdk=="), f"{where}: expected an exact pin, got {line!r}"
    return line.split("==", 1)[1]


def test_rerun_versions_match():
    with (REPO_ROOT / "pyproject.toml").open("rb") as handle:
        pyproject = tomllib.load(handle)

    host_pins = [
        dependency
        for dependency in pyproject["project"]["dependencies"]
        if dependency.startswith("rerun-sdk")
    ]
    assert len(host_pins) == 1, f"expected one rerun-sdk dependency, got {host_pins}"
    host_version = _version_from_pin(host_pins[0], "pyproject.toml")

    container_pins = [
        line.strip()
        for line in (REPO_ROOT / "docker" / "requirements-ros.txt")
        .read_text(encoding="utf-8")
        .splitlines()
        if line.strip().startswith("rerun-sdk")
    ]
    assert len(container_pins) == 1, f"expected one rerun-sdk pin, got {container_pins}"
    container_version = _version_from_pin(container_pins[0], "docker/requirements-ros.txt")

    assert host_version == container_version, (
        f"rerun-sdk pins differ: pyproject.toml {host_version!r} vs "
        f"docker/requirements-ros.txt {container_version!r}"
    )
