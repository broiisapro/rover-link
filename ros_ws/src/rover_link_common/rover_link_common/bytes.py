"""Per-class byte accounting for received messages."""

from __future__ import annotations

import threading
from collections.abc import Callable
from typing import Any

from rclpy.serialization import serialize_message

from rover_link_common.classes import TopicClass


class ByteCounter:
    """Thread-safe per-class totals of serialized message sizes."""

    def __init__(self) -> None:
        self._lock = threading.Lock()
        self._totals: dict[TopicClass, int] = {cls: 0 for cls in TopicClass}

    def wrap(self, cls: TopicClass, callback: Callable[[Any], Any]) -> Callable[[Any], Any]:
        """Wrap a subscription callback so len(serialize_message(msg)) is counted."""

        def wrapped(msg: Any) -> Any:
            self.count(cls, len(serialize_message(msg)))
            return callback(msg)

        return wrapped

    def count(self, cls: TopicClass, nbytes: int) -> None:
        """Add nbytes to the given class's total."""
        topic_cls = cls if isinstance(cls, TopicClass) else TopicClass(str(cls))
        with self._lock:
            self._totals[topic_cls] += int(nbytes)

    def snapshot(self) -> dict[TopicClass, int]:
        """A copy of the current per-class totals."""
        with self._lock:
            return dict(self._totals)
