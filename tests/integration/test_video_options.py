"""Encoder options on a real stack, set the way a measurement sets them.

Each option is off by default, so it is switched on through the settings file
of the run. The governor is stopped: it repeats its own target every second,
which would replace the bitrates these checks ask for.
"""

from __future__ import annotations

import json
import os
import subprocess
import time
import uuid
from collections.abc import Callable, Iterator
from contextlib import contextmanager
from dataclasses import dataclass
from pathlib import Path

import pytest

pytestmark = pytest.mark.docker

REPO_ROOT = Path(__file__).resolve().parents[2]
COMPOSE_BASE = [
    "docker",
    "compose",
    "--project-directory",
    str(REPO_ROOT),
    "-f",
    str(REPO_ROOT / "docker" / "compose.yaml"),
]
OVERRIDE_NAME = "params_override.yaml"
# Frames already encoded when a command arrives still follow the old target.
SETTLE_FRAMES = 3

# Runs beside the base's receiver and notes the picture size in the headers of
# every keyframe that arrives. Frame messages do not carry the size.
SIZE_WATCHER = """
import json, os
import gi
gi.require_version("Gst", "1.0")
from gi.repository import Gst
import rclpy
from rover_link_common.classes import TopicClass
from rover_link_common.qos import profile_for
from rover_link_msgs.msg import VideoFrame
from rover_video.decoder import input_caps
from rover_video.nal import is_keyframe

out = open(os.path.join(os.path.dirname(os.path.abspath(__file__)), "sizes.jsonl"), "a")

def size(data):
    pipeline = Gst.parse_launch("appsrc name=src format=time ! h264parse name=p ! fakesink")
    source = pipeline.get_by_name("src")
    source.set_property("caps", input_caps("h264"))
    pipeline.set_state(Gst.State.PLAYING)
    source.emit("push-buffer", Gst.Buffer.new_wrapped(data))
    source.emit("end-of-stream")
    pipeline.get_bus().timed_pop_filtered(5 * Gst.SECOND, Gst.MessageType.EOS)
    caps = pipeline.get_by_name("p").get_static_pad("src").get_current_caps().get_structure(0)
    pipeline.set_state(Gst.State.NULL)
    return [caps.get_value("width"), caps.get_value("height")]

def on_frame(msg):
    data = bytes(msg.data)
    if is_keyframe("h264", data):
        record = {"frame_seq": msg.frame_seq, "size": size(data)}
        out.write(json.dumps(record) + "\\n")
        out.flush()

rclpy.init()
node = rclpy.create_node("size_watcher")
qos = profile_for(TopicClass.VIDEO, os.environ["RL_PROFILE"], "/rl/video/frames")
subscription = node.create_subscription(VideoFrame, "/rl/video/frames", on_frame, qos)
rclpy.spin(node)
"""


@dataclass
class OptionStack:
    env: dict[str, str]
    run_dir: Path

    def compose(self, *args: str, timeout: float = 120.0) -> subprocess.CompletedProcess:
        return subprocess.run(
            COMPOSE_BASE + list(args),
            env=self.env,
            capture_output=True,
            text=True,
            timeout=timeout,
        )

    def rover(self, *cmd: str) -> subprocess.CompletedProcess:
        return self.compose("exec", "-T", "rover", *cmd, timeout=60.0)

    def records(self, side: str, name: str) -> list[dict]:
        """The records in a side's folder, or in the run folder for ``"."``."""
        path = self.run_dir / side / name
        if not path.is_file():
            return []
        # A line without its newline is still being written.
        lines = path.read_text(encoding="utf-8").split("\n")[:-1]
        return [json.loads(line) for line in lines if line]

    def wait_for(
        self, side: str, name: str, wanted: Callable[[dict], bool], count: int, timeout_s: float
    ) -> list[dict]:
        deadline = time.monotonic() + timeout_s
        while True:
            found = [record for record in self.records(side, name) if wanted(record)]
            if len(found) >= count:
                return found
            if time.monotonic() >= deadline:
                logs = self.compose("logs", *([] if side == "." else [side])).stdout
                raise AssertionError(
                    f"{len(found)} of {count} records in {name} after {timeout_s:.0f} s:\n"
                    f"{logs[-3000:]}"
                )
            time.sleep(0.5)

    def frames_at(self, bitrate_kbps: int, count: int = 40) -> list[dict]:
        """Ask for a bitrate; return the settled frames sent under it."""
        asked_ns = time.time_ns()
        result = self.rover(
            "ros2",
            "topic",
            "pub",
            "--once",
            "/rl/video/bitrate_cmd",
            "rover_link_msgs/msg/BitrateCommand",
            f"{{bitrate_kbps: {bitrate_kbps}, reason: manual}}",
        )
        assert result.returncode == 0, result.stderr
        found = self.wait_for(
            "rover",
            "video_tx.jsonl",
            lambda r: r["t_sent_ns"] > asked_ns and r["bitrate_kbps"] == bitrate_kbps,
            count + SETTLE_FRAMES,
            60.0,
        )
        return found[SETTLE_FRAMES:]


@contextmanager
def option_stack(encoder_settings: dict[str, object]) -> Iterator[OptionStack]:
    """A tuned stack whose encoder runs with the given settings."""
    image = os.environ.get("RL_IMAGE", "rover-link:dev")
    present = subprocess.run(["docker", "image", "inspect", image], capture_output=True, text=True)
    if present.returncode != 0:
        pytest.fail(f"image {image!r} not found; build it first (make image) or set RL_IMAGE")

    run_name = f"it-video-{uuid.uuid4().hex[:8]}"
    run_dir = REPO_ROOT / "runs" / run_name
    run_dir.mkdir(parents=True, exist_ok=True)
    override = {"encoder_node": {"ros__parameters": encoder_settings}}
    # JSON is valid YAML.
    (run_dir / OVERRIDE_NAME).write_text(json.dumps(override), encoding="utf-8")
    env = dict(os.environ)
    env.update(
        COMPOSE_PROJECT_NAME=f"rl-{run_name}",
        RL_IMAGE=image,
        RL_PROFILE="tuned",
        RL_RUN_DIR=f"/runs/{run_name}",
        RL_PARAMS_OVERRIDE=f"/runs/{run_name}/{OVERRIDE_NAME}",
        RL_RERUN_MODE="off",
    )
    stack = OptionStack(env=env, run_dir=run_dir)
    try:
        up = stack.compose("up", "-d", timeout=600.0)
        assert up.returncode == 0, f"compose up failed:\n{up.stdout}\n{up.stderr}"
        stack.wait_for("base", "video_rx.jsonl", lambda r: r["displayable"], 30, 90.0)
        stopped = stack.rover("pkill", "-f", "governor_node")
        assert stopped.returncode == 0, stopped.stderr
        yield stack
    finally:
        stack.compose("down", "-v", "--remove-orphans", timeout=300.0)


def longest_run_without_keyframe(records: list[dict]) -> int:
    pattern = "".join("K" if record["keyframe"] else "." for record in records)
    return max(len(run) for run in pattern.split("K"))


def test_shorter_keyframe_interval_follows_the_bitrate():
    with option_stack({"low_rate_key_int": 1, "low_rate_kbps": 300}) as stack:
        low = stack.frames_at(250)
        assert all(record["keyframe"] for record in low), "at or below the threshold"
        assert longest_run_without_keyframe(stack.frames_at(320)) == 0, "inside the 10 % band"
        # The tuned profile's own interval is 10 frames.
        assert longest_run_without_keyframe(stack.frames_at(800)) >= 8, "back to normal"
        again = stack.frames_at(300)
        assert all(record["keyframe"] for record in again), "and down once more"

        # The base reads the answer from the data, so this is the real stream.
        last = again[-1]["frame_seq"]
        received = stack.wait_for(
            "base",
            "video_rx.jsonl",
            lambda r: again[0]["frame_seq"] <= r["frame_seq"] <= last,
            30,
            20.0,
        )
        assert all(record["keyframe"] for record in received)


def test_intra_refresh_shows_frames_without_further_keyframes():
    with option_stack({"intra_refresh": True}) as stack:
        asked_ns = time.time_ns()
        # Four and a half refresh cycles of the tuned profile.
        stack.wait_for(
            "base",
            "video_rx.jsonl",
            lambda r: r["stream"] == "full" and r["t_recv_ns"] > asked_ns and r["displayable"],
            45,
            60.0,
        )
        # The base may have joined after the first frame, so it may have none.
        for side, name in (("rover", "video_tx.jsonl"), ("base", "video_rx.jsonl")):
            full = [record for record in stack.records(side, name) if record["stream"] == "full"]
            keyframes = {record["frame_seq"] for record in full if record["keyframe"]}
            assert keyframes <= {1}, f"{name} of the {side}"


def test_picture_size_follows_the_bitrate():
    settings = {"low_res_kbps": 300, "low_res_width": 320, "low_res_height": 240}
    with option_stack(settings) as stack:
        (stack.run_dir / "size_watcher.py").write_text(SIZE_WATCHER, encoding="utf-8")
        script = f"{stack.env['RL_RUN_DIR']}/size_watcher.py"
        started = stack.compose(
            "exec",
            "-d",
            "base",
            "bash",
            "-c",
            f"source /opt/rl/env.sh && exec python3 {script} > /proc/1/fd/1 2>&1",
        )
        assert started.returncode == 0, started.stderr
        stack.wait_for(".", "sizes.jsonl", lambda r: True, 1, 60.0)

        for bitrate_kbps, expected in ((800, [640, 480]), (250, [320, 240]), (800, [640, 480])):
            sent = stack.frames_at(bitrate_kbps)
            first, last = sent[0]["frame_seq"], sent[-1]["frame_seq"]
            # At least three keyframes in 40 frames: the tuned interval is 10.
            keyframes = stack.wait_for(
                ".", "sizes.jsonl", lambda r, a=first, b=last: a <= r["frame_seq"] <= b, 3, 30.0
            )
            assert [k["size"] for k in keyframes] == [expected] * len(keyframes), bitrate_kbps
            # The receiver keeps decoding through the change.
            shown = stack.wait_for(
                "base",
                "video_rx.jsonl",
                lambda r, a=first, b=last: r["displayable"] and a <= r["frame_seq"] <= b,
                30,
                20.0,
            )
            assert shown


def test_video_sent_as_shards_is_rebuilt_and_decoded():
    with option_stack({"fec_enabled": True}) as stack:
        asked_ns = time.time_ns()
        rebuilt = stack.wait_for(
            "base",
            "video_rx.jsonl",
            lambda r: r["stream"] == "full" and r["t_recv_ns"] > asked_ns and r["displayable"],
            45,
            60.0,
        )
        assert all(r["fec_k"] >= 1 for r in rebuilt)
        # Without loss, nearly every shard of a frame has to arrive. A queue too
        # short for a burst would lose most of them.
        whole = [r for r in rebuilt if r["shards_rx"] == r["fec_k"] + r["fec_m"]]
        assert len(whole) >= 0.9 * len(rebuilt), [r["shards_rx"] for r in rebuilt]
        sent = [r for r in stack.records("rover", "video_tx.jsonl") if r["stream"] == "full"]
        assert all("fec_m" in r for r in sent)
        # It starts with parity. The link monitor reports a link that loses
        # nothing, so there is none in the end, but its first reports don't count.
        assert all(r["fec_m"] >= 1 for r in sent[:30]), "the first two seconds"
        stack.wait_for("rover", "video_tx.jsonl", lambda r: r.get("fec_m") == 0, 45, 60.0)


def test_h265_works_with_every_option_that_it_can_have():
    settings = {
        "codec": "h265",
        "fec_enabled": True,
        "duplicate_max_kbps": 300,
        "low_rate_key_int": 3,
        "low_rate_kbps": 300,
        "low_res_kbps": 300,
    }
    with option_stack(settings) as stack:
        for bitrate_kbps in (800, 250, 800):
            sent = stack.frames_at(bitrate_kbps)
            assert {record["codec"] for record in sent} == {"h265"}
            # The options act at the low bitrate only. The picture size isn't in
            # the logs; the test with the encoder alone checks it.
            low = bitrate_kbps == 250
            once = list({record["frame_seq"]: record for record in sent}.values())
            assert (len(sent) > 1.5 * len(once)) == low, "sent twice"
            # x265 still holds a few frames of the old interval after the change.
            assert (longest_run_without_keyframe(once[6:]) <= 2) == low, "short interval"
            first, last = sent[0]["frame_seq"], sent[-1]["frame_seq"]
            shown = stack.wait_for(
                "base",
                "video_rx.jsonl",
                lambda r, a=first, b=last: (
                    r["stream"] == "full" and r["displayable"] and a <= r["frame_seq"] <= b
                ),
                3 * (last - first + 1) // 4,
                20.0,
            )
            assert all("shards_rx" in record for record in shown)
