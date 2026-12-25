"""In-process GStreamer H.264/H.265 decoder for the video receiver.

The decoder turns the encoder's access units back into small RGB frames
(160x120) for the dashboard thumbnails. One access unit in produces at most
one decoded frame out, and the decoder preserves the PTS the caller assigned
when pushing, so the receiver can map a decoded frame back to the exact
``frame_seq`` it came from even when some access units never decode.

The appsink callback only copies bytes onto a thread-safe queue; a GLib main
loop runs in its own daemon thread for bus messages, so nothing here blocks an
rclpy executor.
"""

from __future__ import annotations

import queue
import threading
import time
from collections.abc import Callable
from dataclasses import dataclass

import gi

gi.require_version("Gst", "1.0")
gi.require_version("GstApp", "1.0")
from gi.repository import GLib, Gst, GstApp  # noqa: E402

Gst.init(None)

THUMB_WIDTH = 160
THUMB_HEIGHT = 120
CODECS = ("h264", "h265")


class DecoderError(RuntimeError):
    """Raised when the decode pipeline cannot be built or started."""


@dataclass(frozen=True)
class DecodedFrame:
    """One decoded RGB frame plus the bookkeeping the receiver needs."""

    pts_index: int
    t_decoded_ns: int
    data: bytes
    width: int
    height: int
    # Bus messages (warnings or errors) seen when this frame was pulled.
    # The receiver compares it with the previous frame's count to decide
    # whether the frame decoded cleanly.
    message_count: int


def build_decode_description(
    codec: str,
    width: int = THUMB_WIDTH,
    height: int = THUMB_HEIGHT,
) -> str:
    """The gst-launch description for the decode pipeline of one codec."""
    if codec not in CODECS:
        raise ValueError(f"unknown codec {codec!r} (expected one of {CODECS})")
    parser = "h264parse" if codec == "h264" else "h265parse"
    decoder = "avdec_h264" if codec == "h264" else "avdec_h265"
    # thread-type=slice keeps the decode delay at one frame; libav's default
    # frame threading holds nine frames, which is useless for live video.
    # discard-corrupted-frames makes avdec drop corrupt output instead of
    # concealing it, which is what "decoded without error" needs to mean.
    return (
        "appsrc name=src is-live=false format=time do-timestamp=false "
        "stream-type=stream block=true ! "
        f"{parser} ! {decoder} thread-type=slice discard-corrupted-frames=true ! "
        "videoconvert ! videoscale ! "
        f"video/x-raw,width={width},height={height},format=RGB ! "
        "appsink name=sink emit-signals=true sync=false max-buffers=60 drop=true"
    )


def input_caps(codec: str) -> Gst.Caps:
    """The byte-stream access-unit caps for one codec."""
    if codec not in CODECS:
        raise ValueError(f"unknown codec {codec!r} (expected one of {CODECS})")
    return Gst.Caps.from_string(f"video/x-{codec},stream-format=byte-stream,alignment=au")


class VideoDecoder:
    """A running decode pipeline feeding a queue of :class:`DecodedFrame`."""

    def __init__(
        self,
        codec: str = "h264",
        *,
        width: int = THUMB_WIDTH,
        height: int = THUMB_HEIGHT,
        on_warning: Callable[[str], None] | None = None,
    ) -> None:
        if codec not in CODECS:
            raise ValueError(f"unknown codec {codec!r} (expected one of {CODECS})")
        self.codec = codec
        self.width = width
        self.height = height
        self._on_warning = on_warning

        self._queue: queue.Queue[DecodedFrame] = queue.Queue()
        self._pipeline: Gst.Pipeline | None = None
        self._appsrc: Gst.Element | None = None
        self._sink: GstApp.AppSink | None = None
        self._loop: GLib.MainLoop | None = None
        self._loop_thread: threading.Thread | None = None
        self._bus: Gst.Bus | None = None
        self._message_count = 0
        self.last_error: str | None = None

    @property
    def running(self) -> bool:
        return self._pipeline is not None

    @property
    def failed(self) -> bool:
        """True after an error on the bus, which stops the pipeline for good."""
        return self.last_error is not None

    @property
    def message_count(self) -> int:
        """How many bus warnings or errors the pipeline has reported."""
        return self._message_count

    def start(self) -> None:
        if self._pipeline is not None:
            raise DecoderError("decoder is already running")

        pipeline = Gst.parse_launch(build_decode_description(self.codec, self.width, self.height))
        if pipeline is None:
            raise DecoderError(f"could not parse decode pipeline for {self.codec}")
        self._pipeline = pipeline
        self._appsrc = pipeline.get_by_name("src")
        self._sink = pipeline.get_by_name("sink")
        if self._appsrc is None or self._sink is None:
            self._teardown()
            raise DecoderError("decode pipeline is missing appsrc or appsink")
        self._appsrc.set_property("caps", input_caps(self.codec))
        self._sink.connect("new-sample", self._on_sample)

        self._loop = GLib.MainLoop()
        self._loop_thread = threading.Thread(
            target=self._loop.run, name=f"rover-video-decode-{self.codec}", daemon=True
        )
        self._loop_thread.start()

        self._bus = pipeline.get_bus()
        self._bus.add_signal_watch()
        self._bus.connect("message", self._on_bus_message)

        result = pipeline.set_state(Gst.State.PLAYING)
        if result == Gst.StateChangeReturn.FAILURE:
            self._teardown()
            raise DecoderError("decode pipeline failed to reach PLAYING")

    def stop(self) -> None:
        if self._pipeline is None:
            return
        self._pipeline.set_state(Gst.State.NULL)
        self._teardown()

    def _teardown(self) -> None:
        if self._bus is not None:
            self._bus.remove_signal_watch()
            self._bus = None
        if self._loop is not None:
            self._loop.quit()
            self._loop = None
        if self._loop_thread is not None:
            self._loop_thread.join(timeout=2.0)
            self._loop_thread = None
        self._appsrc = None
        self._sink = None
        self._pipeline = None

    def push(self, data: bytes, pts_index: int, keyframe: bool) -> None:
        """Queue one access unit; ``pts_index`` comes back on the decoded frame."""
        if self._appsrc is None:
            raise DecoderError("decoder is not running")
        buffer = Gst.Buffer.new_wrapped(bytes(data))
        buffer.pts = int(pts_index)
        buffer.duration = 0
        result = self._appsrc.emit("push-buffer", buffer)
        if result != Gst.FlowReturn.OK:
            raise DecoderError(f"appsrc push failed: {result.value_nick}")

    def pull(self, timeout: float | None = None) -> DecodedFrame | None:
        try:
            return self._queue.get(timeout=timeout)
        except queue.Empty:
            return None

    def drain(self) -> list[DecodedFrame]:
        frames: list[DecodedFrame] = []
        while True:
            try:
                frames.append(self._queue.get_nowait())
            except queue.Empty:
                return frames

    def _on_sample(self, sink: GstApp.AppSink) -> Gst.FlowReturn:
        sample = sink.pull_sample()
        if sample is None:
            return Gst.FlowReturn.OK
        buffer = sample.get_buffer()
        caps = sample.get_caps()
        structure = caps.get_structure(0) if caps is not None else None
        width = structure.get_value("width") if structure is not None else self.width
        height = structure.get_value("height") if structure is not None else self.height
        self._queue.put(
            DecodedFrame(
                pts_index=int(buffer.pts),
                t_decoded_ns=time.time_ns(),
                data=bytes(buffer.extract_dup(0, buffer.get_size())),
                width=int(width),
                height=int(height),
                message_count=self._message_count,
            )
        )
        return Gst.FlowReturn.OK

    def _on_bus_message(self, _bus: Gst.Bus, message: Gst.Message) -> None:
        if message.type == Gst.MessageType.ERROR:
            error, debug = message.parse_error()
            self._message_count += 1
            self.last_error = f"{error.message} ({debug})"
            if self._on_warning is not None:
                self._on_warning(f"gstreamer decode error: {self.last_error}")
        elif message.type == Gst.MessageType.WARNING:
            warning, debug = message.parse_warning()
            self._message_count += 1
            if self._on_warning is not None:
                self._on_warning(f"gstreamer decode warning: {warning.message} ({debug})")
