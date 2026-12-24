"""The settings file names and explains every setting of the encoder node."""

from __future__ import annotations

import re
from pathlib import Path

PACKAGE = Path(__file__).resolve().parents[1]
SETTING = re.compile(r"^    (\w+): \S+$")


def _declared() -> set[str]:
    source = (PACKAGE / "rover_video" / "encoder_node.py").read_text(encoding="utf-8")
    return set(re.findall(r"declare_parameter\(\s*\"(\w+)\"", source))


def test_every_setting_is_in_the_file_with_a_comment() -> None:
    lines = (PACKAGE / "config" / "params.yaml").read_text(encoding="utf-8").splitlines()
    explained = set()
    for index, line in enumerate(lines):
        if match := SETTING.match(line):
            above = lines[index - 1]
            # Settings that belong together share the comment above the first one.
            previous = SETTING.match(above)
            if above.startswith("    # ") or (previous and previous[1] in explained):
                explained.add(match[1])
    assert _declared()
    assert explained == _declared()
