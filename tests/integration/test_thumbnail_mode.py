"""Thumbnail mode on a real stack, switched by hand-published messages."""

from __future__ import annotations

import json
import time
from collections.abc import Callable
from pathlib import Path

import pytest

MODE_TOPIC = "/rl/video/mode"
MAX_KBPS = 60
S_NS = 1_000_000_000


def _records(path: Path) -> list[dict]:
    if not path.is_file():
        return []
    # A line without its newline is still being written.
    lines = path.read_text(encoding="utf-8").split("\n")[:-1]
    return [json.loads(line) for line in lines if line]


def _wait_for(
    path: Path, wanted: Callable[[dict], bool], count: int, timeout_s: float
) -> list[dict]:
    deadline = time.monotonic() + timeout_s
    while True:
        found = [record for record in _records(path) if wanted(record)]
        if len(found) >= count:
            return found
        assert time.monotonic() < deadline, (
            f"{len(found)} of {count} records in {path.name} after {timeout_s:.0f} s"
        )
        time.sleep(0.5)


def _video_state(stack) -> str:
    """What reached each side, and the end of both logs: where the video stopped."""
    lines = []
    for name in ("rover/video_tx.jsonl", "base/video_rx.jsonl"):
        records = _records(stack.run_dir / name)
        shown = sum(bool(record.get("displayable")) for record in records)
        lines.append(f"{name}: {len(records)} records, {shown} displayable, last {records[-1:]}")
    for service in ("rover", "base"):
        logs = stack.compose("logs", "--no-color", "--tail", "60", service)
        lines.append(f"--- {service}\n{logs.stdout}{logs.stderr}")
    return "\n".join(lines)


def _set_mode(stack, mode: str) -> None:
    result = stack.exec(
        "rover",
        "ros2",
        "topic",
        "pub",
        "--once",
        MODE_TOPIC,
        "rover_link_msgs/msg/VideoMode",
        f"{{mode: {mode}, reason: manual}}",
        timeout=60.0,
    )
    assert result.returncode == 0, result.stderr


@pytest.mark.docker
def test_thumbnails_replace_the_full_stream_and_give_way_to_it_again(stack):
    tx = stack.run_dir / "rover" / "video_tx.jsonl"
    rx = stack.run_dir / "base" / "video_rx.jsonl"
    try:
        _wait_for(rx, lambda r: r["stream"] == "full" and r["displayable"], 30, 90.0)
    except AssertionError as error:
        raise AssertionError(f"{error}\n{_video_state(stack)}") from None
    assert all(record["stream"] == "full" for record in _records(tx))

    _set_mode(stack, "thumbnail")
    _wait_for(rx, lambda r: r["stream"] == "thumbnail" and r["displayable"], 8, 30.0)
    paused = _records(tx)
    first_thumbnail_ns = min(r["t_sent_ns"] for r in paused if r["stream"] == "thumbnail")
    last_full = [r for r in paused if r["stream"] == "full"][-1]
    assert last_full["t_sent_ns"] < first_thumbnail_ns, "a full frame was sent in thumbnail mode"

    _set_mode(stack, "full")
    resumed = _wait_for(
        tx,
        lambda r: r["stream"] == "full" and r["t_sent_ns"] > first_thumbnail_ns,
        30,
        30.0,
    )
    assert resumed[0]["keyframe"] is True
    assert resumed[0]["frame_seq"] == last_full["frame_seq"] + 1, "the pause must not look lost"
    _wait_for(
        rx,
        lambda r: (
            r["stream"] == "full" and r["displayable"] and r["t_recv_ns"] > first_thumbnail_ns
        ),
        15,
        30.0,
    )

    thumbnails = [r for r in _records(tx) if r["stream"] == "thumbnail"]
    assert thumbnails[-1]["t_sent_ns"] < resumed[0]["t_sent_ns"]
    assert all(r["keyframe"] for r in thumbnails)
    for start in (r["t_sent_ns"] for r in thumbnails):
        sent = sum(r["bytes"] for r in thumbnails if start <= r["t_sent_ns"] < start + S_NS)
        assert sent * 8 / 1000 <= MAX_KBPS
    seconds = (thumbnails[-1]["t_sent_ns"] - thumbnails[0]["t_sent_ns"]) / 1e9
    rate = (len(thumbnails) - 1) / seconds
    print(f"{len(thumbnails)} thumbnails in {seconds:.1f} s: {rate:.2f} a second")
    assert 1.5 <= rate <= 2.5
