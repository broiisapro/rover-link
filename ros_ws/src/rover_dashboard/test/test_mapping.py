"""Message-to-entity mapping for the dashboard, with a fake recorder.

These tests run inside the ROS container (``make test-ros``), so messages are
real rover_link_msgs and sensor_msgs instances.
"""

from __future__ import annotations

import time

import pytest
import rerun as rr
import sensor_msgs.msg
from fake_recorder import FakeRecorder
from rover_dashboard.mapping import (
    RATE_WINDOW_NS,
    THUMB_MIN_INTERVAL_NS,
    DashboardLogger,
    EntityMapper,
    thumbnail_array,
)
from rover_link_msgs.msg import (
    Breadcrumb,
    LinkMode,
    LinkQuality,
    RadioHealth,
    RoverState,
    VideoFrame,
    VideoMode,
    VideoStats,
)

T0 = 1_700_000_000_000_000_000


def _rover_state(x: float = 0.0, y: float = 0.0, yaw: float = 0.0, estop: int = 0) -> RoverState:
    message = RoverState()
    message.x = x
    message.y = y
    message.yaw = yaw
    message.estop_state = estop
    return message


def _link_quality() -> LinkQuality:
    message = LinkQuality()
    message.rtt_p50_ms = 104.5
    message.rtt_p95_ms = 120.0
    message.probe_loss_pct = 1.25
    message.rx_kbps = 250.0
    message.rssi_dbm = -57.5
    return message


def _video_frame(bitrate_kbps: int = 2000, nbytes: int = 1000) -> VideoFrame:
    message = VideoFrame()
    message.bitrate_kbps = bitrate_kbps
    message.data = bytes(nbytes)
    return message


def _video_stats(stall_active: bool) -> VideoStats:
    message = VideoStats()
    message.stall_active = stall_active
    return message


def _image(height: int, width: int, encoding: str, data: bytes) -> sensor_msgs.msg.Image:
    message = sensor_msgs.msg.Image()
    message.height = height
    message.width = width
    message.encoding = encoding
    message.is_bigendian = 0
    message.step = width * (len(data) // (height * width)) if height and width else 0
    message.data = data
    return message


def test_rover_state_logs_trajectory_pose_and_estop() -> None:
    recorder = FakeRecorder()
    mapper = EntityMapper(recorder)

    mapper.handle(
        "/rl/rover/state",
        "telemetry",
        _rover_state(x=1.5, y=-2.0, yaw=3.141592653589793 / 2, estop=0),
        T0,
    )

    assert recorder.path_count("/rover/trajectory") == 1
    assert recorder.path_count("/rover/pose") == 1
    trajectory = recorder.entity("/rover/trajectory")
    assert isinstance(trajectory, rr.Points2D)
    assert trajectory.positions.as_arrow_array().to_pylist() == [[1.5, -2.0]]
    arrow = recorder.entity("/rover/pose")
    assert isinstance(arrow, rr.Arrows2D)
    origins = arrow.origins.as_arrow_array().to_pylist()[0]
    vectors = arrow.vectors.as_arrow_array().to_pylist()[0]
    assert origins == [1.5, -2.0]
    assert vectors[0] == pytest.approx(0.0, abs=1e-9)
    assert vectors[1] == pytest.approx(0.4)
    assert recorder.text("/rover/estop_state") == "ARMED"


def test_estop_textlog_only_on_change() -> None:
    recorder = FakeRecorder()
    mapper = EntityMapper(recorder)

    mapper.on_rover_state(_rover_state(estop=0), T0)
    mapper.on_rover_state(_rover_state(estop=0), T0 + 1)
    mapper.on_rover_state(_rover_state(estop=2), T0 + 2)

    assert recorder.path_count("/rover/estop_state") == 2
    assert recorder.text("/rover/estop_state") == "OPERATOR"


def test_link_quality_logs_scalars_per_side() -> None:
    recorder = FakeRecorder()
    mapper = EntityMapper(recorder)

    mapper.handle("/rl/link/quality/rover", "link", _link_quality(), T0)
    mapper.handle("/rl/link/quality/base", "link", _link_quality(), T0)

    assert recorder.scalar("/link/rtt_ms/rover") == pytest.approx(104.5)
    assert recorder.scalar("/link/rtt_ms/base") == pytest.approx(104.5)
    assert recorder.scalar("/link/loss_pct/rover") == pytest.approx(1.25)
    assert recorder.scalar("/link/rx_kbps/rover") == pytest.approx(250.0)
    assert recorder.scalar("/link/rssi_dbm/rover") == pytest.approx(-57.5)


def test_video_frame_logs_target_and_actual_bitrate() -> None:
    recorder = FakeRecorder()
    mapper = EntityMapper(recorder)

    mapper.handle("/rl/video/frames", "video", _video_frame(bitrate_kbps=1500, nbytes=1000), T0)
    mapper.handle(
        "/rl/video/frames", "video", _video_frame(bitrate_kbps=1500, nbytes=1000), T0 + 500_000_000
    )

    assert recorder.path_count("/video/bitrate/target_kbps") == 2
    assert recorder.scalar("/video/bitrate/target_kbps") == pytest.approx(1500.0)
    assert recorder.scalar("/video/bitrate/actual_kbps") == pytest.approx(16.0)


def test_video_stall_textlog_only_on_change() -> None:
    recorder = FakeRecorder()
    mapper = EntityMapper(recorder)

    mapper.on_video_stats(_video_stats(False), T0)
    mapper.on_video_stats(_video_stats(False), T0 + 1)
    mapper.on_video_stats(_video_stats(True), T0 + 2)

    assert recorder.path_count("/video/stall") == 2
    assert recorder.text("/video/stall") == "stall"


def test_thumbnail_is_decimated_to_five_hz() -> None:
    recorder = FakeRecorder()
    mapper = EntityMapper(recorder)
    message = _image(1, 1, "rgb8", bytes([1, 2, 3]))

    mapper.on_thumbnail(message, T0)
    mapper.on_thumbnail(message, T0 + THUMB_MIN_INTERVAL_NS // 2)
    mapper.on_thumbnail(message, T0 + THUMB_MIN_INTERVAL_NS)
    mapper.on_thumbnail(message, T0 + 3 * THUMB_MIN_INTERVAL_NS + 1)

    assert recorder.path_count("/video/decoded") == 3


def test_empty_thumbnail_still_updates_entity() -> None:
    recorder = FakeRecorder()
    mapper = EntityMapper(recorder)

    mapper.on_thumbnail(sensor_msgs.msg.Image(), T0)

    entity = recorder.entity("/video/decoded")
    assert isinstance(entity, rr.Image)
    assert len(entity.buffer.as_arrow_array().to_pylist()[0]) == 0


def test_class_rates_use_a_one_second_window() -> None:
    recorder = FakeRecorder()
    mapper = EntityMapper(recorder)

    mapper.handle("/rl/rover/state", "telemetry", _rover_state(), T0)
    mapper.handle("/rl/link/quality/rover", "link", _link_quality(), T0 + 500_000_000)
    mapper.emit_class_rates(T0 + 999_000_000)
    assert recorder.scalar("/classes/rx_hz/telemetry") == pytest.approx(1.0)
    assert recorder.scalar("/classes/rx_hz/link") == pytest.approx(1.0)

    mapper.emit_class_rates(T0 + 2 * RATE_WINDOW_NS)
    assert recorder.scalar("/classes/rx_hz/telemetry") == pytest.approx(0.0)
    assert recorder.scalar("/classes/rx_hz/link") == pytest.approx(0.0)
    assert recorder.scalar("/classes/rx_hz/science") == pytest.approx(0.0)


def test_thumbnail_array_converts_known_pixels() -> None:
    rgb = thumbnail_array(_image(1, 2, "rgb8", bytes([1, 2, 3, 4, 5, 6])))
    assert rgb.tolist() == [[[1, 2, 3], [4, 5, 6]]]

    bgr = thumbnail_array(_image(1, 2, "bgr8", bytes([1, 2, 3, 4, 5, 6])))
    assert bgr.tolist() == [[[3, 2, 1], [6, 5, 4]]]

    mono = thumbnail_array(_image(1, 2, "mono8", bytes([7, 8])))
    assert mono.shape == (1, 2, 3)
    assert mono.tolist() == [[[7, 7, 7], [8, 8, 8]]]


def test_thumbnail_array_rejects_malformed_images() -> None:
    padded = _image(1, 2, "rgb8", bytes([1, 2, 3, 4, 5, 6, 0, 0]))
    padded.step = 8
    assert thumbnail_array(padded).shape == (0, 0, 3)

    truncated = _image(2, 2, "rgb8", bytes([1, 2, 3]))
    assert thumbnail_array(truncated).shape == (0, 0, 3)

    unknown = _image(1, 1, "yuyv", bytes([1, 2, 3, 4]))
    assert thumbnail_array(unknown).shape == (0, 0, 3)


def test_submit_drops_when_the_queue_is_full() -> None:
    logger = DashboardLogger(FakeRecorder(), queue_size=1)

    assert logger.submit("/rl/rover/state", "telemetry", _rover_state(), T0)
    assert not logger.submit("/rl/rover/state", "telemetry", _rover_state(), T0)
    assert logger.dropped == 1


def test_worker_logs_submitted_messages_and_ticks_class_rates() -> None:
    recorder = FakeRecorder()
    logger = DashboardLogger(recorder, queue_size=64)
    try:
        logger.start()
        logger.submit("/rl/rover/state", "telemetry", _rover_state(x=3.0), T0)
        deadline = time.monotonic() + 5.0
        while time.monotonic() < deadline:
            if "/classes/rx_hz/telemetry" in recorder.paths():
                break
            time.sleep(0.05)
    finally:
        logger.stop()

    assert "/rover/trajectory" in recorder.paths()
    assert "/classes/rx_hz/telemetry" in recorder.paths()
    assert logger.errors == 0


def test_new_states_map_from_the_real_messages() -> None:
    """The other tests for these use stand-ins; this one notices a renamed field."""
    recorder = FakeRecorder()
    mapper = EntityMapper(recorder)

    radio = RadioHealth(radio="radio24", up=True, loss_pct=5.0, rtt_ms=11.0)
    mapper.handle("/rl/link/radio_health", "link", radio, T0)
    mapper.handle("/rl/video/mode", "link", VideoMode(mode="thumbnail", reason="outage"), T0)
    mode = LinkMode(mode="AUTONOMY_RETURN", target_x=4.0, target_y=-1.0)
    mapper.handle("/rl/autonomy/mode", "telemetry", mode, T0)
    mapper.handle("/rl/autonomy/breadcrumbs", "telemetry", Breadcrumb(x=4.0, y=-1.0), T0)

    assert recorder.scalar("/link/radio/radio24/up") == 1.0
    assert recorder.text("/video/mode") == "thumbnail: outage"
    assert recorder.text("/rover/mode") == "AUTONOMY_RETURN"
    goal = recorder.entity("/rover/nav_goal")
    assert goal.positions.as_arrow_array().to_pylist() == [[4.0, -1.0]]
    crumbs = recorder.entity("/rover/breadcrumbs")
    assert crumbs.positions.as_arrow_array().to_pylist() == [[4.0, -1.0]]
