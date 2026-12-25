"""The browser dashboard's bridge: it connects, shows live data and only reads."""

from __future__ import annotations

import base64
import json
import os
import random
import socket
import struct
import subprocess
import time
import uuid
from contextlib import contextmanager
from pathlib import Path

import pytest
from rover_link_harness.compose import Compose

REPO_ROOT = Path(__file__).resolve().parents[2]
OVERLAY = "docker/compose.foxglove.yaml"
# What Lichtblick offers. The bridge in the image (3.7.1) knows only the second one.
OFFERED = "foxglove.websocket.v1, foxglove.sdk.v1"
TEXT, BINARY = 1, 2


@contextmanager
def _stack(**extra: str):
    run_name = f"it-foxglove-{uuid.uuid4().hex[:8]}"
    (REPO_ROOT / "runs" / run_name).mkdir(parents=True)
    env = os.environ | {
        "COMPOSE_PROJECT_NAME": f"rl-it-foxglove-{random.randrange(0, 1 << 32):08x}",
        "RL_RUN_DIR": f"/runs/{run_name}",
        "RL_RERUN_MODE": "off",
        **extra,
    }
    files = (OVERLAY,) if extra else ()
    stack = Compose(repo_root=REPO_ROOT, env=env, compose_files=files)
    try:
        stack.up(profile="tuned", run_dir=env["RL_RUN_DIR"])
        yield stack
    finally:
        stack.down()


class _Socket:
    """Just enough of a WebSocket client; the server's frames are not masked."""

    def __init__(self, port: int) -> None:
        self._socket = socket.create_connection(("127.0.0.1", port), timeout=10)
        key = base64.b64encode(os.urandom(16)).decode()
        self._socket.sendall(
            (
                f"GET / HTTP/1.1\r\nHost: localhost:{port}\r\nUpgrade: websocket\r\n"
                f"Connection: Upgrade\r\nSec-WebSocket-Key: {key}\r\n"
                f"Sec-WebSocket-Version: 13\r\nSec-WebSocket-Protocol: {OFFERED}\r\n\r\n"
            ).encode()
        )
        self._stream = self._socket.makefile("rb")
        self.status = self._stream.readline().decode().strip()
        lines = iter(lambda: self._stream.readline().decode().strip(), "")
        self.headers = {k.lower(): v.strip() for k, v in (line.split(":", 1) for line in lines)}

    def send(self, message: dict) -> None:
        payload = json.dumps(message).encode()
        assert len(payload) < 65536
        size = bytes([0x80 | len(payload)]) if len(payload) < 126 else b"\xfe"
        size += struct.pack(">H", len(payload)) if len(payload) >= 126 else b""
        # Clients must mask; a mask of zeros leaves the payload as it is.
        self._socket.sendall(bytes([0x80 | TEXT]) + size + bytes(4) + payload)

    def frame(self) -> tuple[int, bytes]:
        first, size = self._stream.read(2)
        if size >= 126:
            code, length = (">H", 2) if size == 126 else (">Q", 8)
            size = struct.unpack(code, self._stream.read(length))[0]
        return first & 0x0F, self._stream.read(size)

    def close(self) -> None:
        self._socket.close()


def _connect(port: int) -> _Socket:
    deadline = time.monotonic() + 30
    while True:
        try:
            return _Socket(port)
        except (OSError, ValueError):  # the bridge has not opened its port yet
            assert time.monotonic() < deadline, "the bridge did not answer within 30 s"
            time.sleep(0.5)


@pytest.mark.docker
@pytest.mark.foxglove
def test_foxglove_bridge_shows_live_topics_and_only_reads():
    with socket.socket() as free:
        free.bind(("127.0.0.1", 0))
        port = free.getsockname()[1]
    with _stack(RL_FOXGLOVE_PORT=str(port)):
        client = _connect(port)
        try:
            assert client.status.startswith("HTTP/1.1 101"), client.status
            assert client.headers["sec-websocket-protocol"] == "foxglove.sdk.v1"
            info, channels, wanted = None, {}, None
            deadline = time.monotonic() + 30
            while time.monotonic() < deadline:
                kind, payload = client.frame()
                if kind == TEXT:
                    message = json.loads(payload)
                    if message["op"] == "serverInfo":
                        info = message
                    elif message["op"] == "advertise":
                        channels |= {c["topic"]: c for c in message["channels"]}
                    if wanted is None and "/rl/rover/state" in channels:
                        wanted = channels["/rl/rover/state"]["id"]
                        subscription = {"id": 7, "channelId": wanted}
                        client.send({"op": "subscribe", "subscriptions": [subscription]})
                # A data message: 1, the subscription's id, the time, the payload.
                elif kind == BINARY and payload[:5] == struct.pack("<BI", 1, 7):
                    break
            else:
                pytest.fail(f"no rover state within 30 s; offered: {sorted(channels)}")
        finally:
            client.close()
    assert "clientPublish" not in info["capabilities"]
    assert not [topic for topic in channels if not topic.startswith("/rl/")]
    assert "/rl/teleop/cmd" not in channels


@pytest.mark.docker
@pytest.mark.foxglove
def test_two_stacks_without_the_overlay_run_at_once():
    with _stack() as first, _stack() as second:
        for stack in (first, second):
            for side in ("rover", "base"):
                ready = stack.exec_in(side, ["/opt/rl/ready.sh", "--timeout", "30"])
                assert ready.returncode == 0, ready.stdout + ready.stderr
            ports = subprocess.run(
                stack.command("ps", "--format", "{{.Ports}}"),
                env=stack.env,
                capture_output=True,
                text=True,
            )
            assert ports.returncode == 0 and "->" not in ports.stdout, ports.stdout
