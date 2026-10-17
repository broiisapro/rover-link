"""Environment-to-settings resolution for the dashboard node."""

from __future__ import annotations

from pathlib import Path

import pytest
import rerun as rr
from rover_dashboard.dashboard_node import DEFAULT_RERUN_URL, build_sinks, resolve_settings


def test_defaults_to_saving_in_the_run_directory() -> None:
    mode, url, file = resolve_settings({"RL_RUN_DIR": "/runs/dev"})

    assert mode == "save"
    assert url == DEFAULT_RERUN_URL
    assert file == "/runs/dev/base/dashboard.rrd"


def test_explicit_mode_url_and_file() -> None:
    mode, url, file = resolve_settings(
        {
            "RL_RERUN_MODE": "Both",
            "RL_RERUN_URL": "rerun+http://example:9876/proxy",
            "RL_RERUN_FILE": "/runs/x/base/dashboard.rrd",
        }
    )

    assert mode == "both"
    assert url == "rerun+http://example:9876/proxy"
    assert file == "/runs/x/base/dashboard.rrd"


def test_off_needs_no_file() -> None:
    mode, _, file = resolve_settings({"RL_RERUN_MODE": "off"})

    assert mode == "off"
    assert file == ""


def test_invalid_mode_raises() -> None:
    with pytest.raises(ValueError):
        resolve_settings({"RL_RERUN_MODE": "stream"})


def test_save_without_file_or_run_dir_raises() -> None:
    with pytest.raises(ValueError):
        resolve_settings({"RL_RERUN_MODE": "save"})


def test_build_sinks_selects_by_mode(tmp_path: Path) -> None:
    assert build_sinks("off", "unused", "") == []

    save = build_sinks("save", "unused", str(tmp_path / "nested" / "dashboard.rrd"))
    assert len(save) == 1
    assert isinstance(save[0], rr.FileSink)

    connect = build_sinks("connect", DEFAULT_RERUN_URL, "")
    assert len(connect) == 1
    assert isinstance(connect[0], rr.GrpcSink)

    both = build_sinks("both", DEFAULT_RERUN_URL, str(tmp_path / "dashboard.rrd"))
    assert len(both) == 2
