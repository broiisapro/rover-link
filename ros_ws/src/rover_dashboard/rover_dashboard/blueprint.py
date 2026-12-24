"""The committed 2x3 dashboard blueprint (FR-1.21).

Six views in a three-column grid, so the viewer lays them out as two rows:
trajectory and pose with breadcrumbs and goal, link scalars, class rates, video
bitrate, decoded video, and the states and modes that change. Sent as the
default blueprint of every recording.
"""

from __future__ import annotations

import rerun.blueprint as rrb

GRID_COLUMNS = 3


def views() -> list[rrb.View]:
    """The six views, in reading order."""
    return [
        rrb.Spatial2DView(
            origin="/rover",
            contents=[
                "/rover/trajectory",
                "/rover/pose",
                "/rover/breadcrumbs",
                "/rover/nav_goal",
            ],
            name="Trajectory and pose",
        ),
        rrb.TimeSeriesView(origin="/link", name="Link scalars"),
        rrb.TimeSeriesView(origin="/classes", name="Class rates"),
        rrb.TimeSeriesView(origin="/video/bitrate", name="Video bitrate"),
        rrb.Spatial2DView(origin="/video/decoded", name="Decoded video"),
        rrb.TextLogView(
            origin="/",
            contents=["/video/stall", "/rover/estop_state", "/video/mode", "/rover/mode"],
            name="States and modes",
        ),
    ]


def grid() -> rrb.Grid:
    """The 2x3 layout: six views, three per row."""
    return rrb.Grid(*views(), grid_columns=GRID_COLUMNS)


def blueprint() -> rrb.Blueprint:
    """The default blueprint sent with every recording."""
    return rrb.Blueprint(grid())
