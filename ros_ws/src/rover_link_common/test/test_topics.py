"""The topic table contract."""

from rover_link_common import topics
from rover_link_common.classes import TopicClass

LAUNCH_NODES = {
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
}


def test_topic_table_contract():
    specs = topics.load()
    assert len(specs) == 18
    assert {spec.name for spec in specs} == EXPECTED_NAMES

    for spec in specs:
        assert isinstance(spec.cls, TopicClass)
        assert spec.pub in ("rover", "base")
        assert spec.sub
        assert spec.pub_node in LAUNCH_NODES
        topics.msg_class(spec)


def test_by_name_covers_every_topic():
    table = topics.by_name()
    assert set(table) == EXPECTED_NAMES
    assert table["/rl/video/thumb"].type == "sensor_msgs/msg/Image"
    assert table["/rl/rover/state"].sub == ("base", "rover")
