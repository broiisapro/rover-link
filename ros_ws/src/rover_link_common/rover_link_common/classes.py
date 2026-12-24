"""Traffic classes that order every topic in the system."""

from enum import Enum


class TopicClass(str, Enum):  # noqa: UP042
    """The traffic classes, in priority order from highest to lowest."""

    ESTOP = "estop"
    TELEOP = "teleop"
    TELEMETRY = "telemetry"
    SCIENCE = "science"
    VIDEO_THUMB = "video_thumb"
    VIDEO = "video"
    LINK = "link"
