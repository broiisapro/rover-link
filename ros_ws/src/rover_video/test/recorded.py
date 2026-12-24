"""Short recorded streams for tests that need real encoded frames.

``data/<codec>_keyint<n>.json`` holds nine access units of moving SMPTE bars at
640x480 and 15 frames a second, encoded by libx264 or libx265 through ffmpeg
with the pipeline's own settings (``ultrafast``, ``zerolatency``) at a keyframe
interval of ``n``. ``keyframe`` is ffprobe's packet flag, so it does not depend
on the code under test.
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
    recording = json.loads((DATA_DIR / f"{codec}_keyint{key_int}.json").read_text())
    return [
        RecordedFrame(frame["keyframe"], base64.b64decode(frame["data"]))
        for frame in recording["frames"]
    ]
