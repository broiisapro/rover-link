"""Video pipeline stack checks (Epic 02).

Runs against a real stack: the encoder's frame rate at base, displayability
on a clean link, a live bitrate command changing the encoder's byte rate,
receiver reports reaching the rover, the video numbers and the small picture
for the dashboard, and the containers' resource use.
"""

from __future__ import annotations

import json
import re
import subprocess
import time
from pathlib import Path

import pytest

BITRATE_TOPIC = "/rl/video/bitrate_cmd"
REPORT_TOPIC = "/rl/video/receiver_report"

# The production source is scrolling SMPTE bars at 16 px/frame; it fills any
# target between 150 and 2500 kbit/s, so the live bitrate command is exercised
# at 400 kbit/s and the encoded rate has to follow it.
LOW_BITRATE_KBPS = 400
HIGH_BITRATE_KBPS = 2000

# Runs at the base and prints what the receiver publishes there for 10 s.
# One program for both topics, because every `ros2 topic` call first spends
# seconds on finding the others.
LISTENER = """
import json, time, zlib
import rclpy
from rclpy.qos import qos_profile_sensor_data as qos
from rover_link_msgs.msg import VideoStats
from sensor_msgs.msg import Image

stats, pictures = [], []
rclpy.init()
node = rclpy.create_node("video_output_listener")
node.create_subscription(VideoStats, "/rl/video/stats", lambda m: stats.append(
    [time.monotonic(), m.fps_displayable, m.stall_active]), qos)
node.create_subscription(Image, "/rl/video/thumb", lambda m: pictures.append(
    [time.monotonic(), m.width, m.height, m.encoding, len(m.data), zlib.crc32(m.data)]), qos)
waiting_until = time.monotonic() + 20
while not (stats and pictures) and time.monotonic() < waiting_until:
    rclpy.spin_once(node, timeout_sec=0.1)
stats.clear()
pictures.clear()
until = time.monotonic() + 10
while time.monotonic() < until:
    rclpy.spin_once(node, timeout_sec=0.1)
print(json.dumps({"stats": stats, "pictures": pictures}))
"""


def _read_jsonl(path: Path) -> list[dict]:
    if not path.is_file():
        return []
    lines = [line.strip() for line in path.read_text(encoding="utf-8").splitlines() if line.strip()]
    records = []
    for index, line in enumerate(lines):
        try:
            records.append(json.loads(line))
        except json.JSONDecodeError:
            # Reading a live stream can catch the producer's write in progress.
            if index == len(lines) - 1:
                break
            raise
    return records


def _wait_for_records(path: Path, count: int, timeout_s: float = 30.0) -> list[dict]:
    deadline = time.monotonic() + timeout_s
    records = _read_jsonl(path)
    while len(records) < count and time.monotonic() < deadline:
        time.sleep(0.5)
        records = _read_jsonl(path)
    return records


def _recent(records: list[dict], span_s: float) -> list[dict]:
    cutoff_ns = time.time_ns() - int(span_s * 1e9)
    return [record for record in records if record["t_recv_ns"] > cutoff_ns]


def _wait_for_window(
    path: Path, min_records: int, span_s: float, timeout_s: float = 60.0
) -> list[dict]:
    """Wait until the last ``span_s`` seconds hold at least ``min_records``.

    Sampling a live stream at a fixed moment measures startup as well as the
    steady state; waiting for a full window removes that transient and makes
    the rate/ratio assertion independent of when the reader happened to wake.
    """
    deadline = time.monotonic() + timeout_s
    window = _recent(_read_jsonl(path), span_s)
    while len(window) < min_records and time.monotonic() < deadline:
        time.sleep(1.0)
        window = _recent(_read_jsonl(path), span_s)
    return window


def _kbps(records: list[dict], t_lo_ns: int, t_hi_ns: int) -> float:
    """Encoded byte rate over a window: one access unit per ``frame_seq``.

    The encoder may publish a second copy of a frame; that copy
    is wire load and is counted in the receiver report, not in the encoded
    rate this helper measures.
    """
    window = [record for record in records if t_lo_ns <= record["t_sent_ns"] <= t_hi_ns]
    first = {}
    for record in window:
        first.setdefault(record["frame_seq"], record)
    total_bytes = sum(record["bytes"] for record in first.values())
    duration_s = (t_hi_ns - t_lo_ns) / 1e9
    return total_bytes * 8 / 1000 / duration_s


@pytest.mark.docker
def test_frames_rate_at_base(stack):
    """`/rl/video/frames` arrives at base at the nominal 15 Hz.

    The rate is measured from the receiver's own per-frame records over the
    last 10 s, after waiting for a full window. A `ros2 topic hz` one-shot
    pays ROS CLI discovery inside its 8 s window, which understates the rate
    on a loaded machine without saying anything about the video pipeline.
    """
    video_rx = stack.run_dir / "base" / "video_rx.jsonl"
    span_s = 10.0
    window = _wait_for_window(video_rx, min_records=130, span_s=span_s, timeout_s=60.0)
    assert len(window) >= 130, f"only {len(window)} video frames in the last {span_s:.0f} s"
    rate = len(window) / span_s
    print(f"receive rate: {rate:.2f} Hz over {span_s:.0f} s ({len(window)} frames)")
    assert 13.0 <= rate <= 17.0, f"frame rate {rate:.2f} Hz is not about 15 Hz"


@pytest.mark.docker
def test_most_frames_displayable_on_clean_link(stack):
    """At least 95 % of received frames are displayable on an unimpaired link."""
    video_rx = stack.run_dir / "base" / "video_rx.jsonl"
    span_s = 20.0
    window = _wait_for_window(video_rx, min_records=200, span_s=span_s, timeout_s=60.0)
    assert len(window) >= 200, f"only {len(window)} video_rx records in the last {span_s:.0f} s"
    displayable = [record for record in window if record["displayable"]]
    ratio = len(displayable) / len(window)
    print(f"displayable ratio: {ratio:.4f} over {len(window)} frames in {span_s:.0f} s")
    assert ratio >= 0.95, f"displayable ratio {ratio:.3f} below 0.95"
    assert any(record["keyframe"] for record in window), "no keyframe in the window"


@pytest.mark.docker
def test_bitrate_command_changes_frame_bytes_rate(stack):
    """A low BitrateCommand lowers the measured frame byte rate within 5 s.

    The governor republishes its ABR target once per second (the readiness
    contract expects the topic to keep flowing), which would overwrite a
    manual command within a second. The governor is stopped first so this
    test observes the encoder's own live bitrate control; nothing else in
    the stack depends on it.

    The governor starts conservatively and ramps up, so the test waits
    for the target to pass 1500 kbit/s before stopping it; otherwise the
    "before" sample would measure the startup ramp, not the encoder.
    """
    bitrate_log = stack.run_dir / "rover" / "bitrate.jsonl"
    assert len(_wait_for_records(bitrate_log, 1)) >= 1, "no bitrate.jsonl records"
    deadline = time.monotonic() + 90.0
    target = 0
    while time.monotonic() < deadline:
        records = _read_jsonl(bitrate_log)
        if records:
            target = int(records[-1]["bitrate_kbps"])
            if target >= 1500:
                break
        time.sleep(1.0)
    assert target >= 1500, f"the governor target stayed at {target} kbit/s on a clean link"

    stack.exec("rover", "pkill", "-f", "governor_node", timeout=30.0)
    time.sleep(1.0)

    video_tx = stack.run_dir / "rover" / "video_tx.jsonl"
    records = _wait_for_records(video_tx, 90)
    assert len(records) >= 90, f"only {len(records)} video_tx records"

    # The target passed 1500 kbit/s a moment ago; the encoder's byte rate
    # follows it within a few frames. Wait for the measured window to catch
    # up instead of sampling the ramp.
    before = 0.0
    deadline = time.monotonic() + 20.0
    while time.monotonic() < deadline:
        records = _read_jsonl(video_tx)
        now_ns = time.time_ns()
        before = _kbps(records, now_ns - 4_000_000_000, now_ns)
        if before > 1200.0:
            break
        time.sleep(1.0)
    assert before > 1200.0, f"baseline rate {before:.1f} kbit/s is not the encoded target"

    publish = stack.exec(
        "rover",
        "ros2",
        "topic",
        "pub",
        "--once",
        BITRATE_TOPIC,
        "rover_link_msgs/msg/BitrateCommand",
        f"{{bitrate_kbps: {LOW_BITRATE_KBPS}, reason: manual}}",
        timeout=30.0,
    )
    assert publish.returncode == 0, publish.stderr

    after = before
    deadline = time.monotonic() + 15.0
    while time.monotonic() < deadline:
        time.sleep(1.0)
        records = _read_jsonl(video_tx)
        after_ns = time.time_ns()
        after = _kbps(records, after_ns - 4_000_000_000, after_ns)
        if after < 0.8 * before and 300.0 <= after <= 500.0:
            break
    # The rate has to stay there: one that is still falling also passes
    # through the band. This window shares no frame with the one above.
    time.sleep(5.0)
    records = _read_jsonl(video_tx)
    after_ns = time.time_ns()
    after = _kbps(records, after_ns - 4_000_000_000, after_ns)
    assert after < 0.8 * before, f"rate did not drop: {before:.1f} -> {after:.1f} kbit/s"
    assert 300.0 <= after <= 500.0, (
        f"rate after the command is {after:.1f} kbit/s, not near {LOW_BITRATE_KBPS} +/- 25%"
    )

    bitrate_records = _read_jsonl(bitrate_log)
    applied = [record for record in bitrate_records if record["reason"] == "manual"]
    assert applied, "no manual bitrate.jsonl record"
    assert applied[-1]["bitrate_kbps"] == LOW_BITRATE_KBPS

    stack.exec(
        "rover",
        "ros2",
        "topic",
        "pub",
        "--once",
        BITRATE_TOPIC,
        "rover_link_msgs/msg/BitrateCommand",
        f"{{bitrate_kbps: {HIGH_BITRATE_KBPS}, reason: manual}}",
        timeout=30.0,
    )


@pytest.mark.docker
def test_receiver_reports_reach_the_rover(stack):
    """`/rl/video/receiver_report` is received on the rover with sane fields."""
    result = None
    for _attempt in range(2):
        result = stack.exec(
            "rover",
            "bash",
            "-c",
            f"timeout -s KILL 15 ros2 topic echo --once {REPORT_TOPIC} 2>&1",
            timeout=40.0,
        )
        if result.returncode == 0 and "frame_loss_pct" in result.stdout:
            break
        time.sleep(2.0)
    assert result is not None and result.returncode == 0, result.stderr if result else "no result"
    output = result.stdout
    assert "frame_loss_pct" in output, output
    assert re.search(r"packet_loss_pct: \.nan", output), "unknown with whole frames, not 0"
    window_s = re.search(r"window_s: ([0-9.]+)", output)
    loss = re.search(r"frame_loss_pct: ([0-9.]+)", output)
    rx_kbps = re.search(r"video_rx_kbps: ([0-9.]+)", output)
    assert window_s and float(window_s.group(1)) == pytest.approx(2.0, abs=0.1)
    assert loss and float(loss.group(1)) < 10.0, f"clean-link loss is {loss and loss.group(1)}"
    assert rx_kbps and float(rx_kbps.group(1)) > 10.0, f"rx rate is {rx_kbps and rx_kbps.group(1)}"


def _wrong_outputs(heard: dict) -> list[str]:
    """What is wrong with ten seconds of ``VideoStats`` and small pictures."""
    wrong = []
    for name, hz in (("stats", 2.0), ("pictures", 5.0)):
        times = [message[0] for message in heard[name]]
        if len(times) < 3:
            wrong.append(f"{name}: only {len(times)} messages")
            continue
        rate = (len(times) - 1) / (times[-1] - times[0])
        # The pictures come from a 15 Hz stream, so a tick can find no new one.
        if not 0.8 * hz <= rate <= 1.1 * hz:
            wrong.append(f"{name}: {rate:.2f} Hz instead of {hz}")
    fps = [message[1] for message in heard["stats"]]
    if fps and not 13.0 <= sorted(fps)[len(fps) // 2] <= 17.0:
        wrong.append(f"stats: {fps} displayable frames a second instead of 15")
    if sum(message[2] for message in heard["stats"]) > len(fps) / 2:
        wrong.append("stats: stalled most of the time on a clean link")
    shapes = {tuple(message[1:5]) for message in heard["pictures"]}
    if shapes - {(160, 120, "rgb8", 160 * 120 * 3)}:
        wrong.append(f"pictures: {shapes}")
    if len({message[5] for message in heard["pictures"]}) < len(heard["pictures"]):
        wrong.append("pictures: the same one was sent again, but the source always moves")
    return wrong


# Needs no stack, but only tests with this mark run together with the one below.
@pytest.mark.docker
def test_wrong_outputs_are_found() -> None:
    stats = [[0.5 * i, 15.0, False] for i in range(20)]
    pictures = [[0.2 * i, 160, 120, "rgb8", 57600, i] for i in range(50)]
    assert _wrong_outputs({"stats": stats, "pictures": pictures}) == []

    broken = {
        "nothing": ([], pictures),
        "no picture": (stats, []),
        "half the rate": (stats[::2], pictures),
        "too few pictures": (stats, pictures[::2]),
        "no frames shown": ([[t, 0.0, False] for t, _, _ in stats], pictures),
        "stalled": ([[t, fps, True] for t, fps, _ in stats], pictures),
        "wrong size": (stats, [[p[0], 640, 480, *p[3:]] for p in pictures]),
        "frozen": (stats, [[*p[:5], 7] for p in pictures]),
    }
    for name, (some_stats, some_pictures) in broken.items():
        assert _wrong_outputs({"stats": some_stats, "pictures": some_pictures}), name


@pytest.mark.docker
def test_video_numbers_and_small_picture_reach_the_dashboard(stack):
    """The base publishes ``VideoStats`` twice a second and a 160x120 picture at 5 Hz."""
    listen = 'source /opt/rl/env.sh && exec python3 -c "$0"'
    result = stack.exec("base", "bash", "-c", listen, LISTENER, timeout=60.0)
    assert result.returncode == 0, result.stderr
    heard = json.loads(result.stdout.strip().splitlines()[-1])
    print(f"{len(heard['stats'])} VideoStats and {len(heard['pictures'])} pictures in 10 s")
    assert _wrong_outputs(heard) == []


@pytest.mark.docker
def test_container_cpu_and_memory_are_reasonable(stack):
    """Both containers stay well below the project's resource budget."""
    totals = {"cpu_pct": 0.0, "mem_mib": 0.0}
    for _ in range(3):
        for service in ("rover", "base"):
            result = subprocess.run(
                [
                    "docker",
                    "stats",
                    "--no-stream",
                    "--format",
                    "{{.CPUPerc}} {{.MemUsage}}",
                    stack.container_id(service),
                ],
                capture_output=True,
                text=True,
                timeout=60.0,
            )
            assert result.returncode == 0, result.stderr
            cpu_text, mem_text = result.stdout.strip().split(None, 1)
            totals["cpu_pct"] = max(totals["cpu_pct"], float(cpu_text.rstrip("%")))
            match = re.match(r"([0-9.]+)\s*([KMG]iB)", mem_text)
            assert match, f"unparsed docker stats memory: {mem_text!r}"
            mem_value, mem_unit = match.groups()
            mem_mib = float(mem_value) * {"KiB": 1 / 1024, "MiB": 1.0, "GiB": 1024.0}[mem_unit]
            totals["mem_mib"] = max(totals["mem_mib"], mem_mib)
        time.sleep(1.0)

    print(
        f"docker stats: peak cpu {totals['cpu_pct']:.1f} %, "
        f"peak container memory {totals['mem_mib']:.0f} MiB"
    )
    assert totals["cpu_pct"] <= 400.0, f"a container used {totals['cpu_pct']:.0f} % CPU"
    assert totals["mem_mib"] <= 3072.0, f"a container used {totals['mem_mib']:.0f} MiB"
