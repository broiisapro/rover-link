"""H.265 with every option that works with it, from the encoder to the picture.

One run per combination: a lost frame at the normal bitrate and one at the low
bitrate, where the options act, then thumbnails, and back.
"""

from __future__ import annotations

import time
from itertools import pairwise
from types import SimpleNamespace

import pytest
from rover_video.decoder import VideoDecoder
from rover_video.duplicate import FrameDuplicator
from rover_video.low_rate import LowRateInterval, SmallPicture
from rover_video.nal import is_keyframe
from rover_video.pipeline import EncoderPipeline
from rover_video.sender import FULL, THUMBNAIL, VideoSender
from rover_video.shards import ProtectedEncoder
from rover_video.stream_receiver import THUMBNAIL_TIMEOUT_NS, StreamReceiver
from test_small_picture_pipeline import _keyframe_size

KEY_INT = 10
SHORT_KEY_INT = 3
NORMAL_KBPS = 500
LOW_KBPS = 150
# The low bitrate starts after frame 25 and lasts for 25 frames.
LOST_FRAMES = (14, 40)
MEDIA_TIMEOUT_S = 60.0


class KeepingDecoder(VideoDecoder):
    """Remembers its pictures by the frame number the receiver gave them."""

    def __init__(self, codec: str, pictures: dict[int, bytes], numbers: list[int]) -> None:
        super().__init__(codec)
        self._pictures = pictures
        self._numbers = numbers

    def drain(self):
        frames = super().drain()
        self._pictures.update({self._numbers[f.pts_index]: f.data for f in frames})
        return frames


class Link:
    """Both encoders, the sender and both receivers, with a link that loses things."""

    def __init__(self, fec: bool, low_rate: bool, low_res: bool, duplicate: bool) -> None:
        self.fec = fec
        self.duplicate = duplicate
        self.sent: dict[int, bytes] = {}
        self.records: dict[str, dict[int, dict]] = {FULL: {}, THUMBNAIL: {}}
        self.pictures: dict[int, bytes] = {}
        self._arrived: list[int] = []
        self.pipeline = EncoderPipeline(
            "h265",
            NORMAL_KBPS,
            key_int_max=KEY_INT,
            low_rate=LowRateInterval(SHORT_KEY_INT, LOW_KBPS) if low_rate else None,
            small_picture=SmallPicture(LOW_KBPS, 320, 240) if low_res else None,
        )
        self.thumbnail_pipeline = EncoderPipeline.for_thumbnails()
        self.receivers = {name: self._receiver(name) for name in (FULL, THUMBNAIL)}

    def _receiver(self, name: str) -> StreamReceiver:
        def make_decoder(codec: str) -> VideoDecoder:
            pictures = self.pictures if name == FULL else {}
            decoder = KeepingDecoder(codec, pictures, self._arrived if name == FULL else [0] * 999)
            decoder.start()
            return decoder

        extra = {"pending_timeout_ns": THUMBNAIL_TIMEOUT_NS} if name == THUMBNAIL else {}
        return StreamReceiver(
            make_decoder=make_decoder,
            write_record=lambda record: self.records[name].update({record["frame_seq"]: record}),
            send_request=None,
            log_info=lambda _: None,
            log_warning=lambda _: None,
            stream=name,
            **extra,
        )

    def __enter__(self) -> Link:
        self.pipeline.start()
        self.thumbnail_pipeline.start()
        self.encoder = ProtectedEncoder(self.pipeline, 0.5) if self.fec else self.pipeline
        duplicator = FrameDuplicator(LOW_KBPS if self.duplicate else 0)
        self.sender = VideoSender(self.encoder, self.thumbnail_pipeline, duplicator, self._send)
        return self

    def __exit__(self, *_: object) -> None:
        self.pipeline.stop()
        self.thumbnail_pipeline.stop()
        for receiver in self.receivers.values():
            receiver.stop()

    def _send(self, stream: str, unit, frame_seq: int, codec: str, bitrate_kbps: int) -> int:
        t_ns = time.time_ns()
        fields = {"frame_seq": frame_seq, "codec": codec, "t_sent_ns": t_ns}
        if stream == THUMBNAIL:
            self.receivers[THUMBNAIL].on_frame(SimpleNamespace(**fields, data=unit.data), t_ns)
            return t_ns
        first = frame_seq not in self.sent
        self.sent[frame_seq] = unit.data
        copied = self.duplicate and bitrate_kbps <= LOW_KBPS
        if frame_seq in LOST_FRAMES or (copied and first and frame_seq % 3 == 0):
            return t_ns  # nothing arrives, or only the copy does
        if not self._arrived or self._arrived[-1] != frame_seq:
            self._arrived.append(frame_seq)
        if not self.fec:
            self.receivers[FULL].on_frame(SimpleNamespace(**fields, data=unit.data), t_ns)
            return t_ns
        shards = self.encoder.split(frame_seq, unit.data)
        for shard in shards:
            if shard["shard_index"] != frame_seq % len(shards):  # one is always lost
                self.receivers[FULL].on_shard(SimpleNamespace(**fields, **shard), t_ns)
        return t_ns

    def run(self, frames: int = 0, thumbnails: int = 0) -> range:
        """Let this many more frames be sent, or thumbnails shown; return their numbers."""
        start = len(self.sent)
        shown = len(self.records[THUMBNAIL])
        deadline = time.monotonic() + MEDIA_TIMEOUT_S
        while len(self.sent) < start + frames or len(self.records[THUMBNAIL]) < shown + thumbnails:
            assert time.monotonic() < deadline, self.pipeline.last_error
            self.drain()
        return range(start + 1, len(self.sent) + 1)

    def run_to_a_keyframe(self) -> None:
        """Until the encoder made a keyframe, so that none is due for a while."""
        made: list = []
        drain = self.pipeline.drain
        self.pipeline.drain = lambda: made.extend(units := drain()) or units
        deadline = time.monotonic() + MEDIA_TIMEOUT_S
        while not (made and made[-1].keyframe):
            assert time.monotonic() < deadline, self.pipeline.last_error
            self.drain()
        self.pipeline.drain = drain

    def drain(self) -> None:
        self.sender.drain(time.time_ns())
        for receiver in self.receivers.values():
            receiver.drain(time.time_ns())
        time.sleep(0.005)


def _undamaged(units: dict[int, bytes]) -> dict[int, bytes]:
    """The picture of every frame when nothing is lost."""
    pictures: dict[int, bytes] = {}
    numbers = sorted(units)
    decoder = KeepingDecoder("h265", pictures, numbers)
    decoder.start()
    try:
        for index, number in enumerate(numbers):
            decoder.push(units[number], index, is_keyframe("h265", units[number]))
        deadline = time.monotonic() + 20.0
        while len(pictures) < len(units) - 1 and time.monotonic() < deadline:
            decoder.drain()
            time.sleep(0.01)
    finally:
        decoder.stop()
    return pictures


# All eight combinations of three options. Sending twice is on in four of them,
# so that it meets each of the others both on and off.
@pytest.mark.parametrize("low_res", [False, True], ids=["full-size", "small"])
@pytest.mark.parametrize("low_rate", [False, True], ids=["normal-interval", "short-interval"])
@pytest.mark.parametrize("fec", [False, True], ids=["whole", "shards"])
def test_every_option_works_with_h265(fec: bool, low_rate: bool, low_res: bool) -> None:
    duplicate = (fec + low_rate + low_res) % 2 == 1
    with Link(fec, low_rate, low_res, duplicate) as link:
        link.run(frames=25)
        link.encoder.set_bitrate(LOW_KBPS)
        low = link.run(frames=25)
        link.sender.set_mode(THUMBNAIL)
        link.run(thumbnails=3)
        link.run_to_a_keyframe()
        link.sender.set_mode(FULL)
        back = link.run(frames=15)
        link.encoder.set_bitrate(NORMAL_KBPS)
        if fec:
            link.encoder.set_ratio(0.25)
        link.run(frames=20)
        deadline = time.monotonic() + 2.0
        while time.monotonic() < deadline:
            link.drain()

    keyframes = [seq for seq, data in link.sent.items() if is_keyframe("h265", data)]
    assert back[0] in keyframes, "the stream has to come back with a keyframe"
    assert LOST_FRAMES[1] in low[5:-5], "lost while the options act"
    hidden = {
        seq
        for lost in LOST_FRAMES
        for seq in range(lost, next(seq for seq in keyframes if seq > lost))
    }
    # The decoder may hold the last frame before each pause until it is too late.
    held = {back[0] - 1, len(link.sent)}
    records = link.records[FULL]
    shown = {seq for seq, record in records.items() if record["displayable"]}
    print(f"{len(link.sent)} sent, keyframes {keyframes}, not shown {set(link.sent) - shown}")
    assert shown | held == (set(link.sent) - hidden) | held
    assert not shown & hidden

    intact = _undamaged(link.sent)
    assert [seq for seq in sorted(shown & intact.keys()) if link.pictures[seq] != intact[seq]] == []

    settled = [seq for seq in keyframes if low[10] <= seq <= low[-1]]
    interval = SHORT_KEY_INT if low_rate else KEY_INT
    assert all(after - before <= interval for before, after in pairwise(settled))
    if low_rate:
        assert len(settled) >= 4
    sizes = {_keyframe_size("h265", link.sent[seq]) for seq in settled}
    assert sizes == {(320, 240) if low_res else (640, 480)}
    if fec:
        assert all(r["shards_rx"] < r["fec_k"] + r["fec_m"] for r in records.values())
    assert all(record["displayable"] for record in link.records[THUMBNAIL].values())
