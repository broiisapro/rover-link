"""rrd-check: required entity list and recording inspection.

Every recording is generated in the test with the pinned rerun-sdk, so the
test exercises the same SDK path as ``rover-link rrd-check`` in the DoD.
"""

from __future__ import annotations

from collections.abc import Collection
from pathlib import Path
from typing import Any

import numpy as np
import rerun as rr
from rover_link_harness import rrd
from rover_link_harness.cli import app
from typer.testing import CliRunner

runner = CliRunner()

T_NS = 1_700_000_000_000_000_000

EXPECTED_ENTITIES = [
    "/rover/trajectory",
    "/rover/pose",
    "/link/rtt_ms",
    "/link/loss_pct",
    "/link/rx_kbps",
    "/link/rssi_dbm",
    "/classes/rx_hz",
    "/video/bitrate/target_kbps",
    "/video/bitrate/actual_kbps",
    "/video/decoded",
    "/video/stall",
    "/rover/estop_state",
]


def _entities() -> list[tuple[str, Any]]:
    """One loggable value per required entity, some as child entities."""
    return [
        ("/rover/trajectory", rr.Points2D([[0.0, 0.0]], radii=[0.05])),
        ("/rover/pose", rr.Arrows2D(origins=[[0.0, 0.0]], vectors=[[0.5, 0.0]])),
        ("/link/rtt_ms/rover", rr.Scalars([10.0])),
        ("/link/rtt_ms/base", rr.Scalars([12.0])),
        ("/link/loss_pct/rover", rr.Scalars([0.0])),
        ("/link/rx_kbps/rover", rr.Scalars([100.0])),
        ("/link/rssi_dbm/rover", rr.Scalars([-60.0])),
        ("/classes/rx_hz/telemetry", rr.Scalars([10.0])),
        ("/classes/rx_hz/video", rr.Scalars([15.0])),
        ("/video/bitrate/target_kbps", rr.Scalars([2000.0])),
        ("/video/bitrate/actual_kbps", rr.Scalars([1900.0])),
        ("/video/decoded", rr.Image(np.zeros((2, 3, 3), dtype=np.uint8))),
        ("/video/stall", rr.TextLog("ok")),
        ("/rover/estop_state", rr.TextLog("ARMED")),
    ]


def _log_all(rec: rr.RecordingStream, *, skip: Collection[str] = ()) -> None:
    rec.set_time("wall", timestamp=np.datetime64(T_NS, "ns"))
    for entity_path, entity in _entities():
        if entity_path in skip:
            continue
        rec.log(entity_path, entity)


def _write_recording(
    tmp_path: Path,
    log: Any = _log_all,
    name: str = "recording.rrd",
) -> Path:
    path = tmp_path / name
    rec = rr.RecordingStream("test_rrd", recording_id=f"test-rrd-{name}")
    rec.set_sinks(rr.FileSink(path))
    log(rec)
    rec.disconnect()
    del rec
    return path


def test_required_entities_are_exactly_the_prd_paths() -> None:
    assert list(rrd.REQUIRED_ENTITIES) == EXPECTED_ENTITIES
    assert len(set(rrd.REQUIRED_ENTITIES)) == 12


def test_complete_recording_passes(tmp_path: Path) -> None:
    path = _write_recording(tmp_path)

    result = runner.invoke(app, ["rrd-check", str(path)])

    assert result.exit_code == 0, result.output
    assert "RRD CHECK PASSED: 12/12 entities" in result.stdout


def test_entity_paths_lists_data_entities(tmp_path: Path) -> None:
    path = _write_recording(tmp_path)

    paths = rrd.entity_paths(path)

    assert "/rover/trajectory" in paths
    assert "/link/rtt_ms/rover" in paths
    assert not any(entity_path.startswith("/__") for entity_path in paths)
    assert paths == sorted(paths)


def test_missing_entity_is_listed_and_exits_one(tmp_path: Path) -> None:
    path = _write_recording(tmp_path)
    assert "/video/stall" in rrd.entity_paths(path)

    def without_stall(rec: rr.RecordingStream) -> None:
        _log_all(rec, skip={"/video/stall"})

    incomplete = _write_recording(tmp_path, without_stall, name="incomplete.rrd")
    assert "/video/stall" not in rrd.entity_paths(incomplete)

    result = runner.invoke(app, ["rrd-check", str(incomplete)])

    assert result.exit_code == 1, result.output
    assert "/video/stall" in result.stdout
    assert "RRD CHECK PASSED" not in result.stdout


def test_child_entity_counts_as_present(tmp_path: Path) -> None:
    def only_link_children(rec: rr.RecordingStream) -> None:
        _log_all(rec, skip={path for path, _ in _entities() if not path.startswith("/link/")})

    path = _write_recording(tmp_path, only_link_children)
    missing = rrd.missing_entities(rrd.entity_paths(path))

    assert "/link/rtt_ms" not in missing
    assert "/rover/trajectory" in missing


def test_prefix_matching_is_path_aware() -> None:
    present = ["/video/stalling", "/rover/estop_state/extra"]

    missing = rrd.missing_entities(present)

    assert "/video/stall" in missing
    assert "/rover/estop_state" not in missing


def test_missing_file_exits_one(tmp_path: Path) -> None:
    result = runner.invoke(app, ["rrd-check", str(tmp_path / "absent.rrd")])

    assert result.exit_code == 1
    assert "ERROR:" in result.stderr
