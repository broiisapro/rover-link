"""Radios, modes and breadcrumbs on the dashboard, with stand-in messages."""

from __future__ import annotations

from types import SimpleNamespace

import pytest
import rerun as rr
from fake_recorder import FakeRecorder
from rover_dashboard.mapping import MAX_BREADCRUMBS, EntityMapper

T0 = 1_700_000_000_000_000_000
SECOND = 1_000_000_000

RADIO_TOPIC = "/rl/link/radio_health"
VIDEO_MODE_TOPIC = "/rl/video/mode"
MODE_TOPIC = "/rl/autonomy/mode"
CRUMB_TOPIC = "/rl/autonomy/breadcrumbs"


@pytest.fixture
def recorder() -> FakeRecorder:
    return FakeRecorder()


@pytest.fixture
def mapper(recorder: FakeRecorder) -> EntityMapper:
    return EntityMapper(recorder)


def _radio(name: str, up: bool, loss_pct: float, rtt_ms: float) -> SimpleNamespace:
    return SimpleNamespace(radio=name, up=up, loss_pct=loss_pct, rtt_ms=rtt_ms)


def _mode(mode: str, x: float = 0.0, y: float = 0.0, reason: str = "") -> SimpleNamespace:
    return SimpleNamespace(mode=mode, reason=reason, target_x=x, target_y=y)


def _crumb(x: float, y: float) -> SimpleNamespace:
    return SimpleNamespace(x=x, y=y, rssi_dbm=-60.0, probe_loss_pct=0.0)


def _positions(entity: object) -> list[list[float]]:
    assert isinstance(entity, rr.Points2D)
    return entity.positions.as_arrow_array().to_pylist()


def test_each_radio_gets_its_own_series(mapper: EntityMapper, recorder: FakeRecorder) -> None:
    mapper.handle(RADIO_TOPIC, "link", _radio("radio900", True, 1.0, 62.0), T0)
    mapper.handle(RADIO_TOPIC, "link", _radio("radio24", False, 100.0, 11.0), T0)

    assert recorder.scalar("/link/radio/radio900/up") == 1.0
    assert recorder.scalar("/link/radio/radio900/loss_pct") == pytest.approx(1.0)
    assert recorder.scalar("/link/radio/radio900/rtt_ms") == pytest.approx(62.0)
    assert recorder.scalar("/link/radio/radio24/up") == 0.0
    assert recorder.scalar("/link/radio/radio24/loss_pct") == pytest.approx(100.0)
    assert recorder.scalar("/link/radio/radio24/rtt_ms") == pytest.approx(11.0)


@pytest.mark.parametrize(
    ("topic", "path", "first", "second"),
    [
        (VIDEO_MODE_TOPIC, "/video/mode", "full", "thumbnail"),
        (MODE_TOPIC, "/rover/mode", "TELEOP", "LINK_DEGRADED"),
    ],
)
def test_mode_is_logged_on_change_only(
    mapper: EntityMapper, recorder: FakeRecorder, topic: str, path: str, first: str, second: str
) -> None:
    mapper.handle(topic, "link", _mode(first, reason="start"), T0)
    mapper.handle(topic, "link", _mode(first, reason="still here"), T0 + SECOND)
    assert recorder.path_count(path) == 1
    assert recorder.text(path) == f"{first}: start"

    mapper.handle(topic, "link", _mode(second), T0 + 2 * SECOND)
    assert recorder.path_count(path) == 2
    assert recorder.text(path) == second


def test_breadcrumbs_accumulate(mapper: EntityMapper, recorder: FakeRecorder) -> None:
    mapper.handle(CRUMB_TOPIC, "telemetry", _crumb(0.0, 0.0), T0)
    mapper.handle(CRUMB_TOPIC, "telemetry", _crumb(2.0, 0.5), T0 + SECOND)

    assert _positions(recorder.entity("/rover/breadcrumbs")) == [[0.0, 0.0], [2.0, 0.5]]


def test_old_breadcrumbs_are_forgotten(mapper: EntityMapper, recorder: FakeRecorder) -> None:
    for i in range(MAX_BREADCRUMBS + 5):
        mapper.handle(CRUMB_TOPIC, "telemetry", _crumb(float(i), 0.0), T0 + i)

    positions = _positions(recorder.entity("/rover/breadcrumbs"))
    assert len(positions) == MAX_BREADCRUMBS
    assert positions[-1] == [float(MAX_BREADCRUMBS + 4), 0.0]


def test_goal_shows_only_while_the_rover_drives_back(
    mapper: EntityMapper, recorder: FakeRecorder
) -> None:
    goal = "/rover/nav_goal"
    mapper.handle(MODE_TOPIC, "telemetry", _mode("TELEOP"), T0)
    mapper.handle(MODE_TOPIC, "telemetry", _mode("LINK_DEGRADED"), T0 + 1)
    assert recorder.path_count(goal) == 0

    mapper.handle(MODE_TOPIC, "telemetry", _mode("AUTONOMY_RETURN", 4.0, -1.0), T0 + 2)
    mapper.handle(MODE_TOPIC, "telemetry", _mode("AUTONOMY_RETURN", 4.0, -1.0), T0 + 3)
    assert recorder.path_count(goal) == 1
    assert _positions(recorder.entity(goal)) == [[4.0, -1.0]]

    mapper.handle(MODE_TOPIC, "telemetry", _mode("AUTONOMY_RETURN", 2.0, 0.0), T0 + 4)
    assert _positions(recorder.entity(goal)) == [[2.0, 0.0]]

    mapper.handle(MODE_TOPIC, "telemetry", _mode("TELEOP"), T0 + 5)
    mapper.handle(MODE_TOPIC, "telemetry", _mode("TELEOP"), T0 + 6)
    assert isinstance(recorder.entity(goal), rr.Clear)
    assert recorder.path_count(goal) == 3


def test_thumbnail_stream_does_not_count_as_full_video(
    mapper: EntityMapper, recorder: FakeRecorder
) -> None:
    frame = SimpleNamespace(bitrate_kbps=60, data=bytes(500))

    mapper.handle("/rl/video/thumb_stream", "video_thumb", frame, T0)

    assert recorder.paths() == []


def _shard(frame_seq: int, nbytes: int, bitrate_kbps: int = 0) -> SimpleNamespace:
    return SimpleNamespace(frame_seq=frame_seq, data=b"x" * nbytes, bitrate_kbps=bitrate_kbps)


def test_bitrate_is_counted_from_shards_too() -> None:
    """With error correction on, no whole frame is ever sent."""
    recorder = FakeRecorder()
    mapper = EntityMapper(recorder)
    path = "/video/bitrate/actual_kbps"

    for index in range(4):
        mapper.handle("/rl/video/shard", "video", _shard(1, 500), T0 + index)
    assert recorder.path_count(path) == 1, "one point per frame, not per shard"

    mapper.handle("/rl/video/shard", "video", _shard(2, 500), T0 + 500_000_000)
    assert recorder.path_count(path) == 2
    assert recorder.scalar(path) == pytest.approx(5 * 500 * 8 / 1000)

    mapper.handle("/rl/video/shard", "video", _shard(3, 500), T0 + 1_200_000_000)
    assert recorder.scalar(path) == pytest.approx(2 * 500 * 8 / 1000)


def test_target_bitrate_comes_from_shards_too() -> None:
    recorder = FakeRecorder()
    mapper = EntityMapper(recorder)
    path = "/video/bitrate/target_kbps"

    mapper.handle("/rl/video/shard", "video", _shard(1, 500), T0)
    assert recorder.path_count(path) == 0, "0 means that the sender did not say"

    for index in range(3):
        mapper.handle("/rl/video/shard", "video", _shard(2, 500, bitrate_kbps=1500), T0 + index)
    assert recorder.path_count(path) == 1, "one point per frame, not per shard"
    assert recorder.scalar(path) == pytest.approx(1500.0)


def test_the_received_bitrate_falls_to_zero_when_full_video_stops() -> None:
    """Without a frame there is nobody else to say it: the last rate would stay on screen."""
    recorder = FakeRecorder()
    mapper = EntityMapper(recorder)
    path = "/video/bitrate/actual_kbps"

    mapper.emit_rates(T0)
    assert recorder.path_count(path) == 0, "no curve before the first video"

    mapper.handle("/rl/video/shard", "video", _shard(1, 500), T0)
    mapper.emit_rates(T0 + 900_000_000)
    assert recorder.path_count(path) == 1, "video of the last second still counts"

    mapper.emit_rates(T0 + 1_900_000_000)
    assert recorder.scalar(path) == 0.0
    mapper.emit_rates(T0 + 2_900_000_000)
    assert recorder.path_count(path) == 2, "one point is enough"

    mapper.handle("/rl/video/shard", "video", _shard(2, 500), T0 + 3_000_000_000)
    assert recorder.scalar(path) == pytest.approx(500 * 8 / 1000)
