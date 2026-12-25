"""Message -> Rerun entity mapping for the base-side dashboard.

This module is deliberately free of rclpy: it takes the received message
objects, maps them to Rerun archetypes and writes them through a recorder
(the real one is a `rerun.RecordingStream`; tests pass a fake). Keeping the
mapping pure and the logging on a single worker thread is what keeps ROS
callbacks from ever blocking on Rerun.
"""

from __future__ import annotations

import sys
import threading
from collections import deque
from collections.abc import Callable
from queue import Empty, Full, Queue
from typing import Any, Protocol

import numpy as np
import rerun as rr
from rover_link_common.classes import TopicClass
from rover_link_common.events import now_ns

TIMELINE = "wall"
RATE_WINDOW_NS = 1_000_000_000
THUMB_MIN_INTERVAL_NS = 200_000_000
TRAJECTORY_RADIUS_M = 0.05
POSE_ARROW_M = 0.4
BREADCRUMB_RADIUS_M = 0.15
NAV_GOAL_RADIUS_M = 0.4
#: Every crumb redraws the whole trail, so its length is bounded.
MAX_BREADCRUMBS = 1000

ESTOP_LABELS = {0: "ARMED", 1: "LINK_LOSS", 2: "OPERATOR"}

ROVER_STATE_TOPIC = "/rl/rover/state"
LINK_QUALITY_PREFIX = "/rl/link/quality/"
VIDEO_FRAMES_TOPIC = "/rl/video/frames"
VIDEO_SHARD_TOPIC = "/rl/video/shard"
VIDEO_STATS_TOPIC = "/rl/video/stats"
VIDEO_THUMB_TOPIC = "/rl/video/thumb"
RADIO_HEALTH_TOPIC = "/rl/link/radio_health"
VIDEO_MODE_TOPIC = "/rl/video/mode"
ROVER_MODE_TOPIC = "/rl/autonomy/mode"
BREADCRUMB_TOPIC = "/rl/autonomy/breadcrumbs"

RETURN_MODE = "AUTONOMY_RETURN"


class Recorder(Protocol):
    """The subset of `rerun.RecordingStream` the mapper writes through."""

    def set_time(self, timeline: str, *, timestamp: Any) -> None: ...

    def log(self, entity_path: str, entity: Any) -> None: ...


def wall_time(t_ns: int) -> np.datetime64:
    """A wall-clock nanosecond stamp as the rerun time type."""
    return np.datetime64(t_ns, "ns")


def thumbnail_array(message: Any) -> np.ndarray:
    """A sensor_msgs/Image thumbnail as an HxWx3 uint8 array.

    Empty or malformed images (stub publishers, corrupted messages) map to an
    empty array instead of raising, so the entity still updates.
    """
    empty = np.zeros((0, 0, 3), dtype=np.uint8)
    height = int(message.height)
    width = int(message.width)
    if height <= 0 or width <= 0:
        return empty

    encoding = str(message.encoding or "")
    channels = {"mono8": 1, "rgb8": 3, "bgr8": 3}.get(encoding)
    if channels is None:
        return empty
    row_bytes = width * channels
    step = int(message.step) or row_bytes
    if step != row_bytes:
        return empty

    data = np.array(message.data, dtype=np.uint8)
    if data.size < height * row_bytes:
        return empty
    frame = data[: height * row_bytes].reshape((height, width, channels))
    if encoding == "bgr8":
        frame = frame[:, :, ::-1]
    if channels == 1:
        frame = np.repeat(frame, 3, axis=2)
    return np.ascontiguousarray(frame)


class EntityMapper:
    """Maps one message per topic to the required Rerun entities.

    All `handle` calls must happen on one thread so the time context and the
    rolling windows stay consistent.
    """

    def __init__(self, recorder: Recorder) -> None:
        self._rec = recorder
        self._class_times: dict[str, deque[int]] = {cls.value: deque() for cls in TopicClass}
        self._frame_bytes: deque[tuple[int, int]] = deque()
        self._last_shard_frame: int | None = None
        self._last_thumb_ns: int | None = None
        self._last_estop: str | None = None
        self._last_stall: str | None = None
        self._last_video_mode: str | None = None
        self._last_rover_mode: str | None = None
        self._breadcrumbs: deque[list[float]] = deque(maxlen=MAX_BREADCRUMBS)
        self._nav_goal: list[float] | None = None

    def handle(self, topic: str, cls: str, message: Any, t_ns: int) -> None:
        """Count the message for its class, then map it by topic."""
        self._class_times.setdefault(str(cls), deque()).append(t_ns)

        if topic == ROVER_STATE_TOPIC:
            self.on_rover_state(message, t_ns)
        elif topic.startswith(LINK_QUALITY_PREFIX):
            self.on_link_quality(topic.removeprefix(LINK_QUALITY_PREFIX), message, t_ns)
        elif topic == VIDEO_FRAMES_TOPIC:
            self.on_video_frame(message, t_ns)
        elif topic == VIDEO_SHARD_TOPIC:
            self.on_video_shard(message, t_ns)
        elif topic == VIDEO_STATS_TOPIC:
            self.on_video_stats(message, t_ns)
        elif topic == VIDEO_THUMB_TOPIC:
            self.on_thumbnail(message, t_ns)
        elif topic == RADIO_HEALTH_TOPIC:
            self.on_radio_health(message, t_ns)
        elif topic == VIDEO_MODE_TOPIC:
            self._log_mode("/video/mode", message, "_last_video_mode", t_ns)
        elif topic == ROVER_MODE_TOPIC:
            self.on_rover_mode(message, t_ns)
        elif topic == BREADCRUMB_TOPIC:
            self.on_breadcrumb(message, t_ns)

    def on_rover_state(self, message: Any, t_ns: int) -> None:
        x = float(message.x)
        y = float(message.y)
        yaw = float(message.yaw)
        self._rec.set_time(TIMELINE, timestamp=wall_time(t_ns))
        self._rec.log(
            "/rover/trajectory",
            rr.Points2D([[x, y]], radii=[TRAJECTORY_RADIUS_M]),
        )
        self._rec.log(
            "/rover/pose",
            rr.Arrows2D(
                origins=[[x, y]],
                vectors=[[POSE_ARROW_M * float(np.cos(yaw)), POSE_ARROW_M * float(np.sin(yaw))]],
            ),
        )
        state = int(message.estop_state)
        label = ESTOP_LABELS.get(state, f"UNKNOWN_{state}")
        self._log_change("/rover/estop_state", label, "_last_estop", t_ns)

    def on_link_quality(self, side: str, message: Any, t_ns: int) -> None:
        self._rec.set_time(TIMELINE, timestamp=wall_time(t_ns))
        values = (
            ("rtt_ms", message.rtt_p50_ms),
            ("loss_pct", message.probe_loss_pct),
            ("rx_kbps", message.rx_kbps),
            ("rssi_dbm", message.rssi_dbm),
        )
        for name, value in values:
            self._rec.log(f"/link/{name}/{side}", rr.Scalars([float(value)]))

    def on_video_frame(self, message: Any, t_ns: int) -> None:
        self._frame_bytes.append((t_ns, len(message.data)))
        actual_kbps = self.actual_kbps(t_ns)
        self._rec.set_time(TIMELINE, timestamp=wall_time(t_ns))
        self._rec.log(
            "/video/bitrate/target_kbps",
            rr.Scalars([float(message.bitrate_kbps)]),
        )
        self._rec.log("/video/bitrate/actual_kbps", rr.Scalars([actual_kbps]))

    def on_video_shard(self, message: Any, t_ns: int) -> None:
        """A piece of a frame, or parity for it; both are video on the link.

        One point per frame. A target of 0 means that the sender left it out.
        """
        self._frame_bytes.append((t_ns, len(message.data)))
        if message.frame_seq == self._last_shard_frame:
            return
        self._last_shard_frame = message.frame_seq
        self._rec.set_time(TIMELINE, timestamp=wall_time(t_ns))
        if message.bitrate_kbps:
            target_kbps = float(message.bitrate_kbps)
            self._rec.log("/video/bitrate/target_kbps", rr.Scalars([target_kbps]))
        self._rec.log("/video/bitrate/actual_kbps", rr.Scalars([self.actual_kbps(t_ns)]))

    def on_video_stats(self, message: Any, t_ns: int) -> None:
        label = "stall" if message.stall_active else "ok"
        self._log_change("/video/stall", label, "_last_stall", t_ns)

    def on_thumbnail(self, message: Any, t_ns: int) -> None:
        if self._last_thumb_ns is not None and t_ns - self._last_thumb_ns < THUMB_MIN_INTERVAL_NS:
            return
        self._last_thumb_ns = t_ns
        self._rec.set_time(TIMELINE, timestamp=wall_time(t_ns))
        self._rec.log("/video/decoded", rr.Image(thumbnail_array(message)))

    def on_radio_health(self, message: Any, t_ns: int) -> None:
        self._rec.set_time(TIMELINE, timestamp=wall_time(t_ns))
        for name in ("up", "loss_pct", "rtt_ms"):
            value = float(getattr(message, name))
            self._rec.log(f"/link/radio/{message.radio}/{name}", rr.Scalars([value]))

    def on_rover_mode(self, message: Any, t_ns: int) -> None:
        """The mode on change, and the goal while the rover drives back to it."""
        self._log_mode("/rover/mode", message, "_last_rover_mode", t_ns)
        returning = message.mode == RETURN_MODE
        goal = [float(message.target_x), float(message.target_y)] if returning else None
        if goal == self._nav_goal:
            return
        self._nav_goal = goal
        self._rec.set_time(TIMELINE, timestamp=wall_time(t_ns))
        self._rec.log(
            "/rover/nav_goal",
            rr.Clear(recursive=False)
            if goal is None
            else rr.Points2D([goal], radii=[NAV_GOAL_RADIUS_M]),
        )

    def on_breadcrumb(self, message: Any, t_ns: int) -> None:
        self._breadcrumbs.append([float(message.x), float(message.y)])
        self._rec.set_time(TIMELINE, timestamp=wall_time(t_ns))
        self._rec.log(
            "/rover/breadcrumbs",
            rr.Points2D(list(self._breadcrumbs), radii=[BREADCRUMB_RADIUS_M]),
        )

    def actual_kbps(self, t_ns: int) -> float:
        """Received frame bytes in the trailing second, in kbit/s."""
        cutoff = t_ns - RATE_WINDOW_NS
        while self._frame_bytes and self._frame_bytes[0][0] <= cutoff:
            self._frame_bytes.popleft()
        total_bytes = sum(size for _, size in self._frame_bytes)
        return total_bytes * 8.0 / 1000.0 / (RATE_WINDOW_NS / 1e9)

    def emit_rates(self, t_ns: int) -> None:
        """What no message can say: how much arrived in the last second, or that nothing did.

        One child series per class, and one point of 0 for the received bitrate
        when full video has stopped.
        """
        self._rec.set_time(TIMELINE, timestamp=wall_time(t_ns))
        for cls in TopicClass:
            events = self._class_times.setdefault(cls.value, deque())
            cutoff = t_ns - RATE_WINDOW_NS
            while events and events[0] <= cutoff:
                events.popleft()
            self._rec.log(f"/classes/rx_hz/{cls.value}", rr.Scalars([float(len(events))]))
        # Reading the rate forgets the old frames, so this happens once per stop.
        if self._frame_bytes and self.actual_kbps(t_ns) == 0.0:
            self._rec.log("/video/bitrate/actual_kbps", rr.Scalars([0.0]))

    def _log_mode(self, entity_path: str, message: Any, attr: str, t_ns: int) -> None:
        """Log a mode with its reason; a new reason alone is not a change."""
        mode, reason = str(message.mode), str(message.reason)
        self._log_change(entity_path, mode, attr, t_ns, f"{mode}: {reason}" if reason else mode)

    def _log_change(
        self, entity_path: str, label: str, attr: str, t_ns: int, text: str | None = None
    ) -> None:
        if getattr(self, attr) == label:
            return
        setattr(self, attr, label)
        self._rec.set_time(TIMELINE, timestamp=wall_time(t_ns))
        self._rec.log(entity_path, rr.TextLog(text or label))


class DashboardLogger:
    """Bounded-queue worker: ROS callbacks submit, the worker logs.

    `submit` never blocks: when the queue is full the message is dropped and
    counted. A 1 Hz tick emits the per-class receive rates even when no
    message arrives.
    """

    def __init__(
        self,
        recorder: Recorder,
        *,
        queue_size: int = 4096,
        clock: Callable[[], int] = now_ns,
    ) -> None:
        self._mapper = EntityMapper(recorder)
        self._queue: Queue[tuple[str, str, Any, int]] = Queue(maxsize=queue_size)
        self._clock = clock
        self._stop = threading.Event()
        self._thread: threading.Thread | None = None
        self._next_tick_ns = 0
        self.dropped = 0
        self.errors = 0

    def submit(self, topic: str, cls: str, message: Any, t_ns: int) -> bool:
        try:
            self._queue.put_nowait((topic, cls, message, t_ns))
        except Full:
            self.dropped += 1
            return False
        return True

    def start(self) -> None:
        self._next_tick_ns = self._clock() + RATE_WINDOW_NS
        self._thread = threading.Thread(target=self._run, name="dashboard-logger", daemon=True)
        self._thread.start()

    def stop(self, timeout: float = 5.0) -> None:
        self._stop.set()
        thread = self._thread
        if thread is not None:
            thread.join(timeout)
            self._thread = None

    def _run(self) -> None:
        while not (self._stop.is_set() and self._queue.empty()):
            try:
                item = self._queue.get(timeout=0.05)
            except Empty:
                item = None
            if item is not None:
                self._apply(item)
            now = self._clock()
            if now >= self._next_tick_ns:
                self._guard(lambda tick=now: self._mapper.emit_rates(tick), "rates")
                self._next_tick_ns = now + RATE_WINDOW_NS

    def _apply(self, item: tuple[str, str, Any, int]) -> None:
        topic, cls, message, t_ns = item
        self._guard(lambda: self._mapper.handle(topic, cls, message, t_ns), topic)

    def _guard(self, call: Callable[[], None], where: str) -> None:
        try:
            call()
        except Exception as exc:  # keep one bad message from killing the worker
            self.errors += 1
            print(f"dashboard: failed to log {where}: {exc}", file=sys.stderr)
