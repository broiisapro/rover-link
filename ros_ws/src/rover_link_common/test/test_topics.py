"""The topic table contract."""

import math

import pytest
from rclpy.serialization import deserialize_message, serialize_message
from rover_link_common import topics
from rover_link_common.classes import TopicClass
from rover_link_msgs.msg import ReceiverReport, VideoFrame, VideoShard

PUBLISHER_NODES = {
    "rover_sim/sim_node",
    "rover_sim/science_node",
    "rover_teleop/driver_node",
    "rover_teleop/heartbeat_node",
    "rover_teleop/teleop_receiver_node",
    "rover_teleop/base_logger_node",
    "rover_video/encoder_node",
    "rover_video/video_receiver_node",
    "link_monitor/monitor_node",
    "link_governor/governor_node",
    "rover_dashboard/dashboard_node",
    "rover_teleop/resume_node",
    "rover_autonomy/mode_manager_node",
}

EXPECTED_NAMES = {
    "/rl/estop/heartbeat",
    "/rl/estop/cmd",
    "/rl/teleop/cmd",
    "/rl/rover/state",
    "/rl/science/sample",
    "/rl/video/frames",
    "/rl/video/receiver_report",
    "/rl/video/stats",
    "/rl/video/bitrate_cmd",
    "/rl/video/thumb",
    "/rl/video/keyframe_request",
    "/rl/link/probe/rover",
    "/rl/link/probe/base",
    "/rl/link/echo/rover",
    "/rl/link/echo/base",
    "/rl/link/quality/rover",
    "/rl/link/quality/base",
    "/rl/budget/allocation",
    "/rl/video/shard",
    "/rl/video/thumb_stream",
    "/rl/link/radio_health",
    "/rl/video/mode",
    "/rl/link/probe_radio900",
    "/rl/link/probe_radio24",
    "/rl/autonomy/resume",
    "/rl/autonomy/mode",
    "/rl/autonomy/breadcrumbs",
}

# Topics a healthy stack may stay silent on: they carry a message only when
# something happens, or only when an optional feature is on.
NOT_WAITED_FOR = {
    "/rl/video/keyframe_request",
    "/rl/video/shard",
    "/rl/video/thumb_stream",
    "/rl/link/radio_health",
    "/rl/video/mode",
    "/rl/link/probe_radio900",
    "/rl/link/probe_radio24",
    "/rl/autonomy/resume",
    "/rl/autonomy/mode",
    "/rl/autonomy/breadcrumbs",
}


def test_topic_table_contract():
    specs = topics.load()
    assert len(specs) == len(EXPECTED_NAMES)
    assert {spec.name for spec in specs} == EXPECTED_NAMES

    for spec in specs:
        assert isinstance(spec.cls, TopicClass)
        assert spec.pub in ("rover", "base")
        assert spec.sub
        assert spec.pub_node in PUBLISHER_NODES
        topics.msg_class(spec)


def test_by_name_covers_every_topic():
    table = topics.by_name()
    assert set(table) == EXPECTED_NAMES
    assert table["/rl/video/thumb"].type == "sensor_msgs/msg/Image"
    assert table["/rl/rover/state"].sub == ("base", "rover")


def test_readiness_waits_only_for_topics_that_always_publish():
    assert {spec.name for spec in topics.load() if not spec.wait_ready} == NOT_WAITED_FOR


def test_radio_is_set_only_on_the_per_radio_probes():
    radios = {spec.name: spec.radio for spec in topics.load() if spec.radio is not None}
    assert radios == {
        "/rl/link/probe_radio900": "radio900",
        "/rl/link/probe_radio24": "radio24",
    }


def test_radio_probes_reach_both_sides():
    # The base answers on the topic it was probed on, so the reply crosses the
    # radio under test. Both sides therefore have to receive it.
    table = topics.by_name()
    for name in ("/rl/link/probe_radio900", "/rl/link/probe_radio24"):
        assert set(table[name].sub) == {"rover", "base"}


def test_messages_have_the_fields_error_correction_needs():
    report = ReceiverReport.get_fields_and_field_types()
    assert report["packet_loss_pct"] == "float"
    # With error correction no VideoFrame is sent, so the shards carry the target.
    frame = VideoFrame.get_fields_and_field_types()
    shard = VideoShard.get_fields_and_field_types()
    assert shard["bitrate_kbps"] == frame["bitrate_kbps"] == "uint32"


def test_unknown_packet_loss_can_be_sent_as_nan():
    report = ReceiverReport(packet_loss_pct=math.nan)
    copy = deserialize_message(serialize_message(report), ReceiverReport)
    assert math.isnan(copy.packet_loss_pct)


def _write_table(tmp_path, **fields):
    entry = {
        "name": "/rl/x",
        "type": "rover_link_msgs/msg/LinkProbe",
        "class": "link",
        "pub": "rover",
        "pub_node": "link_monitor/monitor_node",
        "sub": "[base]",
        **fields,
    }
    body = "".join(f"    {key}: {value}\n" for key, value in entry.items())
    path = tmp_path / "topics.yaml"
    path.write_text("topics:\n  -\n" + body, encoding="utf-8")
    return str(path)


def test_optional_fields_have_defaults(tmp_path):
    (spec,) = topics.load(_write_table(tmp_path))
    assert spec.radio is None
    assert spec.wait_ready is True


@pytest.mark.parametrize(
    ("fields", "message"),
    [
        ({"radio": "radio5"}, "unknown radio"),
        ({"wait_ready": '"false"'}, "wait_ready"),
        ({"surprise": "1"}, "unknown field"),
    ],
)
def test_bad_optional_fields_raise(tmp_path, fields, message):
    with pytest.raises(ValueError, match=message):
        topics.load(_write_table(tmp_path, **fields))


def test_heartbeat_carries_the_estop_state():
    # Off by default, so a sender that does not know the field yet stops nothing.
    heartbeat = topics.msg_class(topics.by_name()["/rl/estop/heartbeat"])()
    assert heartbeat.estop_engaged is False
