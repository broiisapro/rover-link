"""Where the rover is supposed to be, computed on the host.

The rover follows a named drive from ``configs/teleop_profile.yaml`` without any
feedback, so its path is known before the run. The drive is expanded and moved
by the rover's own code, loaded from ``ros_ws/src``, so the plan can't differ
from what the rover does because somebody changed only one of them.

Time zero is when the drive is released (``hold_drive`` set to false).

The plan is not a measurement. Commands go out every 50 ms, which moves each
change of speed by up to that much, and a rover stopped by the failsafe stays
behind the plan by the distance it missed.
"""

from __future__ import annotations

import sys
from collections.abc import Iterable, Sequence
from dataclasses import dataclass
from pathlib import Path

import numpy as np

from rover_link_harness.traces.manifest import REPO_ROOT

DRIVES_PATH = REPO_ROOT / "configs" / "teleop_profile.yaml"

# Pure Python packages: none of the modules used here needs ROS.
for _package in ("rover_link_common", "rover_sim", "rover_teleop"):
    _folder = str(REPO_ROOT / "ros_ws" / "src" / _package)
    if _folder not in sys.path:
        sys.path.append(_folder)

from rover_sim.kinematics import Pose, step  # noqa: E402
from rover_teleop.profile import Segment, expand, load_profile  # noqa: E402


@dataclass(frozen=True)
class PathPoint:
    x_m: float
    y_m: float
    yaw_rad: float
    travelled_m: float


class PlannedPath:
    """Position over time of a rover that starts at the origin, facing +x."""

    def __init__(self, segments: Sequence[Segment]) -> None:
        if not segments:
            raise ValueError("a path needs at least one segment")
        self._segments = tuple(segments)
        self._starts_s = [0.0]
        self._points = [PathPoint(0.0, 0.0, 0.0, 0.0)]
        for segment in self._segments:
            self._points.append(self._after(self._points[-1], segment, segment.duration_s))
            self._starts_s.append(self._starts_s[-1] + segment.duration_s)

    @property
    def duration_s(self) -> float:
        return self._starts_s[-1]

    @staticmethod
    def _after(point: PathPoint, segment: Segment, seconds: float) -> PathPoint:
        pose = Pose(point.x_m, point.y_m, point.yaw_rad)
        moved = step(pose, segment.linear_x, segment.angular_z, seconds)
        travelled = point.travelled_m + abs(segment.linear_x) * seconds
        return PathPoint(moved.x, moved.y, moved.yaw, travelled)

    def at(self, t_s: float) -> PathPoint:
        """The planned position; before the start and after the end it stands still."""
        if t_s <= 0:
            return self._points[0]
        if t_s >= self.duration_s:
            return self._points[-1]
        index = int(np.searchsorted(self._starts_s, t_s, side="right")) - 1
        elapsed_s = t_s - self._starts_s[index]
        return self._after(self._points[index], self._segments[index], elapsed_s)

    def along(self, times_s: Iterable[float]) -> list[PathPoint]:
        return [self.at(t_s) for t_s in times_s]


def planned_path(drive: str, seed: int, drives_path: Path | str = DRIVES_PATH) -> PlannedPath:
    """The path of a named drive for one seed (``RL_SEED`` of the run)."""
    if not drive:
        raise ValueError("a planned path needs a named drive; the default one never ends")
    return PlannedPath(expand(load_profile(drives_path, drive), seed))
