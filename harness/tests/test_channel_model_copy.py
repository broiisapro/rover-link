"""The rover's channel model must be the same file as the harness's.

The rover's image does not install the harness, so its ROS 2 node carries a copy.
If the two drift apart, the harness no longer analyses what the rover simulated.
"""

from __future__ import annotations

from pathlib import Path

import pytest

REPO_ROOT = Path(__file__).resolve().parents[2]
ORIGINAL = REPO_ROOT / "harness/rover_link_harness/channel/models.py"
ROVER_COPY = REPO_ROOT / "ros_ws/src/link_monitor/link_monitor/channel_model.py"


def assert_identical(original: Path, copy: Path) -> None:
    """Fail unless the two files hold the same bytes."""
    expected, actual = original.read_bytes(), copy.read_bytes()
    if actual == expected:
        return
    pairs = zip(expected, actual, strict=False)
    shorter = min(len(expected), len(actual))
    at = next((i for i, (a, b) in enumerate(pairs) if a != b), shorter)
    line = expected.count(b"\n", 0, at) + 1
    pytest.fail(f"{copy} differs from {original} at line {line}; copy the original over it")


def test_rover_copy_matches_the_harness():
    if not ROVER_COPY.exists():
        pytest.skip(f"the rover's copy, {ROVER_COPY.relative_to(REPO_ROOT)}, is not added yet")
    assert_identical(ORIGINAL, ROVER_COPY)


def test_identical_copy_passes(tmp_path):
    copy = tmp_path / "channel_model.py"
    copy.write_bytes(ORIGINAL.read_bytes())
    assert_identical(ORIGINAL, copy)


@pytest.mark.parametrize("position", ["first", "middle", "last"])
def test_one_changed_byte_fails(tmp_path, position):
    content = bytearray(ORIGINAL.read_bytes())
    index = {"first": 0, "middle": len(content) // 2, "last": len(content) - 1}[position]
    content[index] ^= 1
    copy = tmp_path / "channel_model.py"
    copy.write_bytes(content)
    with pytest.raises(pytest.fail.Exception, match="differs"):
        assert_identical(ORIGINAL, copy)


def test_missing_last_byte_fails(tmp_path):
    copy = tmp_path / "channel_model.py"
    copy.write_bytes(ORIGINAL.read_bytes()[:-1])
    with pytest.raises(pytest.fail.Exception, match="differs"):
        assert_identical(ORIGINAL, copy)
