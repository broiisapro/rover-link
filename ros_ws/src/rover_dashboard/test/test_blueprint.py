"""Structure of the committed 2x3 dashboard blueprint."""

from __future__ import annotations

import numpy as np
import rerun as rr
import rerun.blueprint as rrb
from rerun.chunk import RrdReader
from rover_dashboard import blueprint as dashboard_blueprint

EXPECTED_ORIGINS = ["/rover", "/link", "/classes", "/video/bitrate", "/video/decoded", "/"]
EXPECTED_TYPES = ["2D", "TimeSeries", "TimeSeries", "TimeSeries", "2D", "TextLog"]
EXPECTED_NAMES = [
    "Trajectory and pose",
    "Link scalars",
    "Class rates",
    "Video bitrate",
    "Decoded video",
    "States and modes",
]


def test_grid_is_six_views_in_three_columns() -> None:
    grid = dashboard_blueprint.grid()

    assert grid.grid_columns == 3
    assert len(grid.contents) == 6


def test_views_cover_the_six_panels() -> None:
    views = dashboard_blueprint.grid().contents

    assert [str(view.origin) for view in views] == EXPECTED_ORIGINS
    assert [view.class_identifier for view in views] == EXPECTED_TYPES
    assert [str(view.name) for view in views] == EXPECTED_NAMES


def test_trajectory_view_pins_its_entities() -> None:
    view = dashboard_blueprint.grid().contents[0]

    assert list(view.contents) == [
        "/rover/trajectory",
        "/rover/pose",
        "/rover/breadcrumbs",
        "/rover/nav_goal",
    ]


def test_text_view_shows_every_state_that_changes() -> None:
    view = dashboard_blueprint.grid().contents[5]

    assert list(view.contents) == [
        "/video/stall",
        "/rover/estop_state",
        "/video/mode",
        "/rover/mode",
    ]


def test_blueprint_wraps_the_grid() -> None:
    blueprint = dashboard_blueprint.blueprint()

    assert isinstance(blueprint, rrb.Blueprint)


def test_default_blueprint_is_stored_in_recordings(tmp_path) -> None:
    path = tmp_path / "blueprint.rrd"
    stream = rr.RecordingStream("blueprint-test")
    stream.set_sinks(rr.FileSink(path), default_blueprint=dashboard_blueprint.blueprint())
    stream.set_time("wall", timestamp=np.datetime64(1_700_000_000_000_000_000, "ns"))
    stream.log("/rover/trajectory", rr.Points2D([[0.0, 0.0]]))
    stream.disconnect()
    del stream

    assert len(RrdReader(path).blueprints()) == 1
