"""Operator, Nav2 and e-stop competing for the wheels on the real stack.

Stand-ins inside the rover container play the mode manager and Nav2, so this
needs neither. Nav2's speed is one the default drive never uses: whoever drives
can be read off the rover's state.
"""

from __future__ import annotations

import re
import time

import pytest
from test_heartbeat_estop import rover_state, wait_until_armed

pytestmark = pytest.mark.docker

NAV_SPEED = 0.77
ARMED, LINK_LOSS, OPERATOR = "0", "1", "2"


def _publish(stack, rate_hz: int, topic: str, kind: str, message: str) -> None:
    result = stack.compose(
        "exec", "-d", "rover", "ros2", "topic", "pub", "-r", str(rate_hz), topic, kind, message
    )
    assert result.returncode == 0, result.stderr


def _announce(stack, mode: str | None) -> None:
    """Replace the stand-in mode manager; None leaves the rover without one.

    Returns once the rover has heard the new mode. The stand-in takes a second or
    more to start, and one that is replaced before that never says anything.
    """
    stack.exec("rover", "pkill", "-f", "topic pub .*autonomy/mode")
    if mode is not None:
        message = f"{{mode: {mode}}}"
        _publish(stack, 5, "/rl/autonomy/mode", "rover_link_msgs/msg/LinkMode", message)
        _wait_until_heard(stack, mode)


def _wait_until_heard(stack, mode: str, timeout_s: float = 20.0) -> None:
    deadline = time.monotonic() + timeout_s
    heard: list[str] = []
    while time.monotonic() < deadline:
        log = stack.compose("logs", "--no-color", "rover").stdout
        heard = re.findall(r"mode: \S+ -> (\S+)", log)
        if heard[-1:] == [mode]:
            return
        time.sleep(0.2)
    raise AssertionError(f"the rover never heard {mode}, only {heard}")


def _operator_stop(stack, engaged: bool) -> None:
    value = str(engaged).lower()
    result = stack.exec("base", "ros2", "param", "set", "/heartbeat_node", "estop_engaged", value)
    assert "successful" in result.stdout, result.stdout + result.stderr


def _wait_for(stack, speed: float, estop: str, timeout_s: float = 20.0) -> None:
    deadline = time.monotonic() + timeout_s
    state: dict[str, str] = {}
    while time.monotonic() < deadline:
        state = rover_state(stack)
        if state.get("estop_state") == estop and float(state["v"]) == pytest.approx(speed):
            return
    raise AssertionError(f"expected v={speed}, estop_state={estop}; the rover says {state}")


def test_one_driver_at_a_time(stack) -> None:
    wait_until_armed(stack)

    odometry = stack.exec("rover", "timeout", "15", "ros2", "topic", "echo", "--once", "/odom")
    assert re.search(r"frame_id: odom\nchild_frame_id: base_link", odometry.stdout), odometry
    transform = stack.exec("rover", "timeout", "15", "ros2", "topic", "echo", "--once", "/tf")
    assert "child_frame_id: base_link" in transform.stdout, transform

    # Nav2 talks all the time from here on. In TELEOP nobody listens.
    twist = f"{{linear: {{x: {NAV_SPEED}}}}}"
    _publish(stack, 10, "/cmd_vel_nav", "geometry_msgs/msg/Twist", twist)
    time.sleep(3.0)
    speeds = [float(rover_state(stack)["v"]) for _ in range(4)]
    assert pytest.approx(NAV_SPEED) not in speeds

    _announce(stack, "AUTONOMY_RETURN")
    _wait_for(stack, NAV_SPEED, ARMED)

    _operator_stop(stack, True)
    _wait_for(stack, 0.0, OPERATOR)
    # Lifting the stop doesn't send the rover off again: the return is over.
    _operator_stop(stack, False)
    _wait_for(stack, 0.0, ARMED)
    speeds = [float(rover_state(stack)["v"]) for _ in range(4)]
    assert speeds == [0.0] * 4

    # Only a new one drives.
    _announce(stack, "AUTONOMY_HOLD")
    _announce(stack, "AUTONOMY_RETURN")
    _wait_for(stack, NAV_SPEED, ARMED)

    # The base is gone, commands and heartbeats with it: Nav2 drives on.
    assert stack.compose("stop", "-t", "20", "base").returncode == 0
    _wait_for(stack, NAV_SPEED, LINK_LOSS)

    _announce(stack, "AUTONOMY_HOLD")
    _wait_for(stack, 0.0, LINK_LOSS)
    _announce(stack, "AUTONOMY_RETURN")
    _wait_for(stack, NAV_SPEED, LINK_LOSS)

    # Without a mode manager the rover may not go on by itself.
    _announce(stack, None)
    _wait_for(stack, 0.0, LINK_LOSS)
