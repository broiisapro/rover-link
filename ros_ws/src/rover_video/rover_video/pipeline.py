"""In-process GStreamer H.264/H.265 encoder pipeline.

The module is deliberately ROS-free: it can be exercised from a plain Python
script, a unit test or the encoder node. All GStreamer calls happen either in
the streaming thread (the appsink callback, which only copies bytes onto a
thread-safe queue) or in the caller's thread; a GLib main loop runs in its own
daemon thread for bus messages, so nothing here ever blocks an rclpy executor.

Timestamps: access units carry the encoder's PTS. The first delivered AU
anchors the PTS timeline to the wall clock, and every later AU is
``anchor_wall_ns + (pts - anchor_pts_ns)``, so inter-frame spacing comes from
the encoder and the absolute capture time is accurate to within the first
frame's encode latency (tens of milliseconds).

Bitrate changes are applied live on both encoders: x264enc and x265enc both
declare ``bitrate`` as changeable in the PLAYING state, and
``test_encoder.py::test_bitrate_change_applied_live`` verifies that a change
actually takes effect for each codec (so no rebuild path is needed).

The keyframe interval is different: both encoders refuse a new ``key-int-max``
in PLAYING. The shorter interval for low bitrates is therefore kept by asking
for individual keyframes, just before the due frame enters the encoder.

The picture size can also change while the target is low. Both encoders finish
the frames they hold and open again for a new input size, and a newly opened
encoder starts with a keyframe, so a change of size is always at one.

With ``intra_refresh`` (H.264 only) x264 sends no keyframe after the first. A
band of intra blocks crosses the picture once per ``key-int-max`` frames
instead, and a forced keyframe asks for the next pass. x264 lets a running pass
finish first, so with an interval of up to 39 frames, where the next pass
follows at once anyway, asking gains nothing except right after the keyframe.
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
gi.require_version("GstVideo", "1.0")
from gi.repository import GLib, Gst, GstApp, GstVideo  # noqa: E402

from rover_video.low_rate import KeyframeCounter, LowRateInterval, SmallPicture  # noqa: E402
from rover_video.nal import is_keyframe  # noqa: E402

Gst.init(None)

WIDTH = 640
HEIGHT = 480
FPS = 15
KEY_INT_MAX = 15

# VBV buffer for x264enc CBR mode. 500 ms is short enough that a live bitrate
# change is visible in the output within about half a second, and long enough
# not to starve the encoder on the synthetic content.
VBV_BUF_CAPACITY_MS = 500

# x265enc defaults to a single frame thread, which cannot keep up with
# 640x480@15 in the Docker VM; four frame threads were measured to roughly
# double the throughput. The bitrate property stays live-changeable with it.
X265_OPTION_STRING = "frame-threads=4"

# x264 keeps motion vectors behind the refresh band from pointing at the part
# that is not refreshed yet, but its early skip decision does not check this.
# On content moving left, damage then survived the refresh. Without the early
# decision the picture was exact where the stream says it is.
X264_INTRA_REFRESH = 'intra-refresh=true option-string="fast-pskip=0" '
SIZE_FILTER = "size"

DEFAULT_PATTERN = "smpte"
# Pixels per frame that the test pattern scrolls. The SMPTE bars carry enough
# detail to fill every bitrate target, and the scroll adds real motion, so a
# stall shows up as frozen movement as well as a frozen timestamp and the
# demo recording is not a still image. 16 px/frame was chosen by measurement
# (0-64 px/frame all fill 2500 kbit/s; 16 moves one frame width in 2.7 s and
# tracks every target within 3 %). See the measured table in
# docs/epic-02-video-pipeline.md.
DEFAULT_HORIZONTAL_SPEED = 16
CODECS = ("h264", "h265")

# Thumbnails: every picture is a keyframe, so each one can be shown by itself
# and a lost one costs only itself. Always H.264, whatever the full stream
# uses. The encoder aims below the 60 kbit/s limit that `sender` enforces, so
# that limit rarely has to hold a picture back. The scroll speed matches the
# full picture's movement across the frame.
THUMBNAIL_WIDTH = 160
THUMBNAIL_HEIGHT = 120
THUMBNAIL_FPS = 2
THUMBNAIL_KBPS = 48
THUMBNAIL_HORIZONTAL_SPEED = 30


class PipelineError(RuntimeError):
    """Raised when the pipeline cannot be built or started."""


@dataclass(frozen=True)
class AccessUnit:
    """One encoded access unit, ready to publish."""

    data: bytes
    keyframe: bool
    pts_ns: int
    capture_ns: int


def timeoverlay_available() -> bool:
    """Whether the timestamp overlay element exists in this GStreamer install.

    ``timeoverlay`` lives in the pango plugin (Ubuntu package
    ``gstreamer1.0-x``), which the image does not install. The pipeline
    includes it whenever it is present and degrades to no burned-in timestamp
    otherwise; see docs/epic-02-video-pipeline.md for the recorded gap.
    """
    return Gst.ElementFactory.find("timeoverlay") is not None


def size_caps(width: int, height: int) -> str:
    return f"video/x-raw,width={width},height={height}"


def build_pipeline_description(
    codec: str = "h264",
    bitrate_kbps: int = 2000,
    *,
    pattern: str = DEFAULT_PATTERN,
    horizontal_speed: int = DEFAULT_HORIZONTAL_SPEED,
    key_int_max: int = KEY_INT_MAX,
    width: int = WIDTH,
    height: int = HEIGHT,
    fps: int = FPS,
    overlay: bool | None = None,
    intra_refresh: bool = False,
    resizable: bool = False,
    encoder_name: str = "enc",
    appsink_name: str = "sink",
) -> str:
    """Build the gst-launch description for the encoder pipeline.

    ``overlay=None`` means "use timeoverlay if this install has it".
    ``resizable`` adds a scaler whose output size can be changed while running.
    """
    if codec not in CODECS:
        raise ValueError(f"unknown codec {codec!r} (expected one of {CODECS})")
    if bitrate_kbps < 1:
        raise ValueError("bitrate_kbps must be positive")
    if key_int_max < 1:
        raise ValueError("key_int_max must be positive")
    if intra_refresh and codec != "h264":
        raise ValueError("intra_refresh needs h264")
    if overlay is None:
        overlay = timeoverlay_available()

    head = (
        f"videotestsrc pattern={pattern} is-live=true "
        f"horizontal-speed={horizontal_speed} ! "
        f"video/x-raw,width={width},height={height},framerate={fps}/1 ! "
    )
    if overlay:
        head += "timeoverlay ! "
    head += "videoconvert ! "
    if resizable:
        head += f"videoscale ! capsfilter name={SIZE_FILTER} caps={size_caps(width, height)} ! "

    if codec == "h264":
        refresh = X264_INTRA_REFRESH if intra_refresh else ""
        encoder = (
            f"x264enc name={encoder_name} tune=zerolatency speed-preset=ultrafast "
            f"key-int-max={key_int_max} bitrate={bitrate_kbps} "
            f"vbv-buf-capacity={VBV_BUF_CAPACITY_MS} {refresh}! "
            f"video/x-h264,stream-format=byte-stream,alignment=au ! "
        )
    else:
        # x265enc writes the stream headers once. config-interval=-1 repeats them
        # at every keyframe, as x264enc does; otherwise a receiver that missed
        # the first frame could never decode the stream.
        encoder = (
            f"x265enc name={encoder_name} tune=zerolatency speed-preset=ultrafast "
            f"key-int-max={key_int_max} bitrate={bitrate_kbps} "
            f'option-string="{X265_OPTION_STRING}" ! '
            f"h265parse config-interval=-1 ! video/x-h265,stream-format=byte-stream,alignment=au ! "
        )

    return (
        head
        + encoder
        + f"appsink name={appsink_name} emit-signals=true sync=false "
        + "max-buffers=100 drop=false"
    )


class EncoderPipeline:
    """A running encoder pipeline feeding a thread-safe queue of access units.

    ``start()`` brings the pipeline up and starts the GLib main loop thread.
    The caller drains access units with :meth:`get_au` or :meth:`drain` and
    controls the encoder with :meth:`set_bitrate` and :meth:`force_keyframe`.
    ``low_rate`` shortens the keyframe interval while the target is low; it has
    no effect unless its interval is below ``key_int_max``, and none with
    ``intra_refresh``, where the encoder makes no keyframes on request.
    ``small_picture`` lowers the picture size while the target is low.
    """

    def __init__(
        self,
        codec: str = "h264",
        bitrate_kbps: int = 2000,
        *,
        pattern: str = DEFAULT_PATTERN,
        horizontal_speed: int = DEFAULT_HORIZONTAL_SPEED,
        key_int_max: int = KEY_INT_MAX,
        width: int = WIDTH,
        height: int = HEIGHT,
        fps: int = FPS,
        overlay: bool | None = None,
        low_rate: LowRateInterval | None = None,
        intra_refresh: bool = False,
        small_picture: SmallPicture | None = None,
        on_warning: Callable[[str], None] | None = None,
    ) -> None:
        if codec not in CODECS:
            raise ValueError(f"unknown codec {codec!r} (expected one of {CODECS})")
        if bitrate_kbps < 1:
            raise ValueError("bitrate_kbps must be positive")
        if key_int_max < 1:
            raise ValueError("key_int_max must be positive")
        if intra_refresh and codec != "h264":
            raise ValueError("intra_refresh needs h264")
        if small_picture is not None and small_picture.enabled:
            if small_picture.width > width or small_picture.height > height:
                raise ValueError(f"low_res_width x low_res_height must fit inside {width}x{height}")
        self.codec = codec
        self.pattern = pattern
        self.horizontal_speed = int(horizontal_speed)
        self.key_int_max = int(key_int_max)
        self.width = int(width)
        self.height = int(height)
        self.fps = int(fps)
        self.overlay = timeoverlay_available() if overlay is None else overlay
        self.bitrate_kbps = int(bitrate_kbps)
        self.intra_refresh = bool(intra_refresh)
        if low_rate is None or intra_refresh:
            low_rate = LowRateInterval()
        self._low_rate = low_rate
        self._keyframe_counter = KeyframeCounter()
        self._small_picture = small_picture if small_picture is not None else SmallPicture()
        self._size_filter: Gst.Element | None = None
        self._size = (self.width, self.height)
        self._on_warning = on_warning

        self._queue: queue.Queue[AccessUnit] = queue.Queue()
        self._lock = threading.Lock()
        self._pipeline: Gst.Pipeline | None = None
        self._sink: GstApp.AppSink | None = None
        self._encoder: Gst.Element | None = None
        self._loop: GLib.MainLoop | None = None
        self._loop_thread: threading.Thread | None = None
        self._bus: Gst.Bus | None = None
        self._anchor_wall_ns: int | None = None
        self._anchor_pts_ns: int | None = None
        self._last_pts_ns: int | None = None
        self.last_error: str | None = None

    @classmethod
    def for_thumbnails(cls, on_warning: Callable[[str], None] | None = None) -> EncoderPipeline:
        """The small stream sent while the video radio is down."""
        return cls(
            "h264",
            THUMBNAIL_KBPS,
            horizontal_speed=THUMBNAIL_HORIZONTAL_SPEED,
            key_int_max=1,
            width=THUMBNAIL_WIDTH,
            height=THUMBNAIL_HEIGHT,
            fps=THUMBNAIL_FPS,
            on_warning=on_warning,
        )

    # -- lifecycle ----------------------------------------------------------

    @property
    def running(self) -> bool:
        return self._pipeline is not None

    def start(self) -> None:
        """Build the pipeline, bring it to PLAYING and start the GLib loop."""
        if self._pipeline is not None:
            raise PipelineError("pipeline is already running")

        description = build_pipeline_description(
            self.codec,
            self.bitrate_kbps,
            pattern=self.pattern,
            horizontal_speed=self.horizontal_speed,
            key_int_max=self.key_int_max,
            width=self.width,
            height=self.height,
            fps=self.fps,
            overlay=self.overlay,
            intra_refresh=self.intra_refresh,
            resizable=self._small_picture.enabled,
        )
        pipeline = Gst.parse_launch(description)
        if pipeline is None:
            raise PipelineError(f"could not parse pipeline: {description}")
        self._pipeline = pipeline
        self._sink = pipeline.get_by_name("sink")
        self._encoder = pipeline.get_by_name("enc")
        if self._sink is None or self._encoder is None:
            self._teardown_pipeline()
            raise PipelineError("pipeline is missing the named encoder or appsink")
        self._sink.connect("new-sample", self._on_sample)
        self._size_filter = pipeline.get_by_name(SIZE_FILTER)
        self._size = (self.width, self.height)
        self._apply_size()
        self._low_rate.update(self.bitrate_kbps)
        if self._low_rate.enabled and self._low_rate.key_int < self.key_int_max:
            self._keyframe_counter = KeyframeCounter()
            encoder_input = self._encoder.get_static_pad("sink")
            encoder_input.add_probe(Gst.PadProbeType.BUFFER, self._on_first_encoder_input)
            encoder_input.add_probe(Gst.PadProbeType.BUFFER, self._on_encoder_input)

        self._loop = GLib.MainLoop()
        self._loop_thread = threading.Thread(
            target=self._loop.run, name="rover-video-glib", daemon=True
        )
        self._loop_thread.start()

        self._bus = pipeline.get_bus()
        self._bus.add_signal_watch()
        self._bus.connect("message", self._on_bus_message)

        result = pipeline.set_state(Gst.State.PLAYING)
        if result == Gst.StateChangeReturn.FAILURE:
            self._teardown_pipeline()
            raise PipelineError("pipeline failed to reach PLAYING")

    def stop(self) -> None:
        """Bring the pipeline down and stop the GLib loop thread."""
        pipeline = self._pipeline
        if pipeline is None:
            return
        pipeline.set_state(Gst.State.NULL)
        self._teardown_pipeline()

    def _teardown_pipeline(self) -> None:
        if self._bus is not None:
            self._bus.remove_signal_watch()
            self._bus = None
        if self._loop is not None:
            self._loop.quit()
            self._loop = None
        if self._loop_thread is not None:
            self._loop_thread.join(timeout=2.0)
            self._loop_thread = None
        self._sink = None
        self._encoder = None
        self._size_filter = None
        self._pipeline = None
        self._anchor_wall_ns = None
        self._anchor_pts_ns = None
        self._last_pts_ns = None

    # -- control ------------------------------------------------------------

    def set_bitrate(self, bitrate_kbps: int) -> None:
        """Apply a new target bitrate on the live encoder.

        Both encoders accept the property in PLAYING and the test suite
        verifies the change takes effect, so no rebuild is performed.
        """
        if bitrate_kbps < 1:
            raise ValueError("bitrate_kbps must be positive")
        if self._encoder is None:
            raise PipelineError("pipeline is not running")
        self._encoder.set_property("bitrate", int(bitrate_kbps))
        self.bitrate_kbps = int(bitrate_kbps)
        self._low_rate.update(self.bitrate_kbps)
        self._apply_size()

    def _apply_size(self) -> None:
        """Scale to the size that suits the current target, if it changed."""
        self._small_picture.update(self.bitrate_kbps)
        size = self._small_picture.size((self.width, self.height))
        if self._size_filter is not None and size != self._size:
            self._size_filter.set_property("caps", Gst.Caps.from_string(size_caps(*size)))
            self._size = size

    def force_keyframe(self) -> bool:
        """Ask the encoder for an immediate keyframe (upstream force-key-unit)."""
        if self._sink is None:
            raise PipelineError("pipeline is not running")
        event = GstVideo.video_event_new_upstream_force_key_unit(Gst.CLOCK_TIME_NONE, True, 0)
        return bool(self._sink.send_event(event))

    # -- access units -------------------------------------------------------

    def get_au(self, timeout: float | None = None) -> AccessUnit | None:
        """Return the next access unit, or None on timeout."""
        try:
            return self._queue.get(timeout=timeout)
        except queue.Empty:
            return None

    def drain(self) -> list[AccessUnit]:
        """Return every access unit currently queued, oldest first."""
        units: list[AccessUnit] = []
        while True:
            try:
                units.append(self._queue.get_nowait())
            except queue.Empty:
                return units

    def qsize(self) -> int:
        return self._queue.qsize()

    # -- callbacks ----------------------------------------------------------

    def _on_first_encoder_input(self, _pad: Gst.Pad, _info: Gst.PadProbeInfo) -> Gst.PadProbeReturn:
        """Let the encoder keep the source's timestamps, then remove itself.

        Both encoders shift timestamps by 1000 hours to leave room for B-frame
        reordering, which this pipeline does not use. Until the first output
        the encoder's base class misreads the shift as running time. A keyframe
        forced in that period (x265 takes several frames in before one comes
        out) would make it ignore every later request that names a time.
        """
        GstVideo.VideoEncoder.set_min_pts(self._encoder, Gst.CLOCK_TIME_NONE)
        return Gst.PadProbeReturn.REMOVE

    def _on_encoder_input(self, _pad: Gst.Pad, info: Gst.PadProbeInfo) -> Gst.PadProbeReturn:
        """Request a keyframe for this very frame when the short interval is due.

        The request names the frame's time. One without a time, as in
        :meth:`force_keyframe`, is dropped while an earlier one is still inside
        the encoder, and x265 with frame threads holds several frames. The
        source's segment starts at zero, so the PTS is the running time.
        """
        if self._keyframe_counter.keyframe_due(self._low_rate.interval):
            event = GstVideo.video_event_new_upstream_force_key_unit(info.get_buffer().pts, True, 0)
            self._encoder.get_static_pad("src").send_event(event)
        return Gst.PadProbeReturn.OK

    def _on_sample(self, sink: GstApp.AppSink) -> Gst.FlowReturn:
        sample = sink.pull_sample()
        if sample is None:
            return Gst.FlowReturn.OK
        buffer = sample.get_buffer()
        data = bytes(buffer.extract_dup(0, buffer.get_size()))
        keyframe = not bool(buffer.get_flags() & Gst.BufferFlags.DELTA_UNIT)
        if self.intra_refresh:
            # The flag is also missing on the start of every refresh cycle.
            keyframe = is_keyframe(self.codec, data)
        pts_ns = buffer.pts
        if pts_ns is None or pts_ns == Gst.CLOCK_TIME_NONE:
            interval = Gst.SECOND // self.fps
            pts_ns = (self._last_pts_ns or 0) + interval

        now_ns = time.time_ns()
        with self._lock:
            if self._anchor_pts_ns is None:
                self._anchor_wall_ns = now_ns
                self._anchor_pts_ns = pts_ns
            capture_ns = self._anchor_wall_ns + (pts_ns - self._anchor_pts_ns)
            self._last_pts_ns = pts_ns

        self._queue.put(
            AccessUnit(
                data=data,
                keyframe=keyframe,
                pts_ns=int(pts_ns),
                capture_ns=int(capture_ns),
            )
        )
        return Gst.FlowReturn.OK

    def _on_bus_message(self, _bus: Gst.Bus, message: Gst.Message) -> None:
        if message.type == Gst.MessageType.ERROR:
            error, debug = message.parse_error()
            self.last_error = f"{error.message} ({debug})"
            if self._on_warning is not None:
                self._on_warning(f"gstreamer error: {self.last_error}")
        elif message.type == Gst.MessageType.WARNING:
            warning, debug = message.parse_warning()
            if self._on_warning is not None:
                self._on_warning(f"gstreamer warning: {warning.message} ({debug})")
