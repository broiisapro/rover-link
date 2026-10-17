"""ByteCounter counts serialized message sizes."""

from rclpy.serialization import serialize_message
from rover_link_common.bytes import ByteCounter
from rover_link_common.classes import TopicClass
from rover_link_msgs.msg import RoverState


def test_counts_serialized_sizes():
    msg = RoverState()
    msg.seq = 5
    msg.x = 1.5
    size = len(serialize_message(msg))

    counter = ByteCounter()
    assert counter.snapshot() == {cls: 0 for cls in TopicClass}

    counter.count(TopicClass.TELEMETRY, 10)
    counter.count(TopicClass.TELEMETRY, size)
    assert counter.snapshot()[TopicClass.TELEMETRY] == 10 + size

    seen = []
    wrapped = counter.wrap(TopicClass.LINK, seen.append)
    wrapped(msg)
    assert seen == [msg]
    assert counter.snapshot()[TopicClass.LINK] == size

    before = counter.snapshot()[TopicClass.TELEMETRY]
    counter.count("telemetry", 7)
    assert counter.snapshot()[TopicClass.TELEMETRY] == before + 7
