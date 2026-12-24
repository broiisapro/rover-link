"""Send one goal to Nav2 and report how it ended.

Nav2 may still be starting when the link is lost: its action server can be
missing, or be there and refuse goals. Both are tried again for 5 s. After
that the return has failed and the rover holds where it is.

ROS-free: the action client and the function that builds a goal are passed in.
"""

from __future__ import annotations

from collections.abc import Callable
from typing import Any

#: action_msgs/GoalStatus.STATUS_SUCCEEDED
SUCCEEDED = 4
START_LIMIT_NS = 5_000_000_000


class Navigator:
    """Drives to one place at a time. ``client`` is None where Nav2 isn't installed."""

    def __init__(
        self,
        client: Any | None,
        make_goal: Callable[[float, float], Any] | None,
        on_done: Callable[[bool, str], None],
    ) -> None:
        self._client = client
        self._make_goal = make_goal
        self._on_done = on_done
        self._trip = 0  # answers that belong to an earlier trip are ignored
        self._active = False
        self._goal: Any = None
        self._handle: Any = None
        self._asked = False
        self._problem = ""
        self._deadline_ns = 0

    def go(self, now_ns: int, x: float, y: float) -> None:
        """Start driving to a place; ``on_done`` is called once, unless cancelled."""
        self.cancel()
        self._active = True
        if self._client is None:
            self._finish(False, "navigation is not installed")
            return
        self._goal = self._make_goal(x, y)
        self._deadline_ns = now_ns + START_LIMIT_NS
        self._asked = False
        self._problem = "navigation is not running"
        self.update(now_ns)

    def cancel(self) -> None:
        """Stop the trip, if there is one, without a report."""
        self._trip += 1
        self._active = False
        if self._handle is not None:
            self._handle.cancel_goal_async()
            self._handle = None

    def update(self, now_ns: int) -> None:
        """Try again, or give up; call it a few times a second."""
        if not self._active or self._handle is not None:
            return
        if now_ns >= self._deadline_ns:
            self._finish(False, self._problem)
            return
        if self._asked or not self._client.server_is_ready():
            return
        self._asked = True
        self._problem = "navigation did not answer"
        trip = self._trip
        future = self._client.send_goal_async(self._goal)
        future.add_done_callback(lambda done: self._on_answer(trip, done))

    def _on_answer(self, trip: int, future: Any) -> None:
        try:
            handle = future.result()
        except Exception as error:  # noqa: BLE001 - whatever went wrong, the return failed
            if trip == self._trip:
                self._finish(False, f"navigation failed: {error}")
            return
        if trip != self._trip:
            if handle.accepted:
                handle.cancel_goal_async()
            return
        if not handle.accepted:
            self._asked = False
            self._problem = "navigation refused the goal"
            return
        self._handle = handle
        handle.get_result_async().add_done_callback(lambda done: self._on_result(trip, done))

    def _on_result(self, trip: int, future: Any) -> None:
        if trip != self._trip:
            return
        self._handle = None
        try:
            status = future.result().status
        except Exception as error:  # noqa: BLE001 - whatever went wrong, the return failed
            self._finish(False, f"navigation failed: {error}")
            return
        reached = status == SUCCEEDED
        self._finish(reached, "" if reached else f"navigation ended with status {status}")

    def _finish(self, reached: bool, why: str) -> None:
        self._trip += 1  # a late answer to this trip must not count
        self._active = False
        self._on_done(reached, why)
