"""Short recorded streams for tests that need real encoded frames.

``data/<codec>_keyint<n>.json`` holds nine access units of moving SMPTE bars at
640x480 and 15 frames a second, encoded by libx264 or libx265 through ffmpeg
with the pipeline's own settings (``ultrafast``, ``zerolatency``) at a keyframe
interval of ``n``. ``keyframe`` is ffprobe's packet flag, so it does not depend
on the code under test.

``data/h264_intra_refresh.json`` is the same picture as 35 access units encoded
with the ``intra_refresh`` settings at an interval of 10: one IDR, then refresh
cycles starting at frames 10, 20 and 30 (counted from 0). ffprobe flags the
start of a cycle like a keyframe, so ``keyframe`` is true for those too.
"""

from __future__ import annotations

import base64
import json
from dataclasses import dataclass
from pathlib import Path

DATA_DIR = Path(__file__).parent / "data"
CODECS = ("h264", "h265")
KEY_INTERVALS = (1, 3)


@dataclass(frozen=True)
class RecordedFrame:
    keyframe: bool
    data: bytes


def load(codec: str, key_int: int) -> list[RecordedFrame]:
    return _read(f"{codec}_keyint{key_int}.json")


def load_intra_refresh() -> list[RecordedFrame]:
    return _read("h264_intra_refresh.json")


def _read(name: str) -> list[RecordedFrame]:
    recording = json.loads((DATA_DIR / name).read_text())
    return [
        RecordedFrame(frame["keyframe"], base64.b64decode(frame["data"]))
        for frame in recording["frames"]
    ]
