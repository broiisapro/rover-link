"""JSON Lines event streams for measurement.

All timestamps come from the wall clock. ROS time and use_sim_time are never
used for measurement, so this module deliberately has no clock other than
``time.time_ns``.
"""

from __future__ import annotations

import json
import os
import time
from pathlib import Path
from typing import Any, TextIO


def now_ns() -> int:
    """Wall-clock nanoseconds since the Unix epoch."""
    return time.time_ns()


def stream_path(name: str) -> Path:
    """Path of a JSONL stream for the current side.

    The name may be given with or without the ``.jsonl`` suffix; the result is
    always ``$RL_RUN_DIR/$RL_SIDE/<name>.jsonl``.
    """
    run_dir = os.environ.get("RL_RUN_DIR")
    side = os.environ.get("RL_SIDE")
    if not run_dir:
        raise RuntimeError("RL_RUN_DIR is not set")
    if not side:
        raise RuntimeError("RL_SIDE is not set")
    filename = name if name.endswith(".jsonl") else f"{name}.jsonl"
    return Path(run_dir) / side / filename


class EventWriter:
    """Append-only, line-buffered JSONL writer.

    ``write`` serializes exactly the record it is given and adds nothing, so
    callers are responsible for every key including ``t_*_ns``.
    """

    def __init__(self, path: str | Path) -> None:
        self._path = Path(path)
        self._path.parent.mkdir(parents=True, exist_ok=True)
        self._handle: TextIO | None = self._path.open("a", encoding="utf-8", buffering=1)

    def write(self, record: dict[str, Any]) -> None:
        assert self._handle is not None, "writer is closed"
        self._handle.write(json.dumps(record, separators=(",", ":")) + "\n")

    def close(self) -> None:
        if self._handle is not None:
            self._handle.close()
            self._handle = None

    def __enter__(self) -> EventWriter:
        return self

    def __exit__(self, exc_type: Any, exc_value: Any, traceback: Any) -> None:
        self.close()
