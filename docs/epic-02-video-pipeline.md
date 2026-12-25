# Epic 02 — Video pipeline

## Goal

Give the emulated rover a live camera path with honest accounting: an in-process GStreamer H.264/H.265 encoder on the rover whose bitrate changes at runtime, a base-side receiver that decodes every access unit, decides whether each frame is actually displayable, reports link and stall statistics back to the rover, and hands thumbnails to the dashboard. Every number the sweep publishes about video comes from this path.

**About the numbers here.** Unless a run is linked, measured numbers in this document come from local tests and trials during development. They explain a decision or show a direction. They are not published results, and nothing else should be built on them.

## How it works

- **Encoder pipeline** (`rover_video/pipeline.py`). `EncoderPipeline` builds `videotestsrc pattern=smpte is-live=true horizontal-speed=16 ! video/x-raw,width=640,height=480,framerate=15/1 ! timeoverlay ! videoconvert ! x264enc tune=zerolatency speed-preset=ultrafast key-int-max=15 bitrate=<kbps> vbv-buf-capacity=500 ! video/x-h264,stream-format=byte-stream,alignment=au ! appsink` (or the `x265enc option-string="frame-threads=4" ! h265parse config-interval=-1` variant, which repeats the stream headers at every keyframe so a receiver that missed the first one can still start), runs a GLib main loop in its own daemon thread for bus messages, and hands `(data, keyframe, pts, capture time)` access units to a thread-safe queue. The sender marks keyframes from the buffer's `DELTA_UNIT` flag. Capture time is the first AU's wall clock anchored to the encoder PTS, so frame spacing is exact and the absolute stamp is accurate to the first frame's encode latency. `set_bitrate()` writes the live property; `force_keyframe()` sends an upstream force-key-unit event. `key_int_max` is a parameter so a profile can shorten the keyframe interval.
- **Encoder node** (`rover_video/encoder_node.py`). A 60 Hz timer drains the queue and publishes one `VideoFrame` per access unit on `/rl/video/frames` (class `video`), appends `video_tx.jsonl`, subscribes to `/rl/video/bitrate_cmd`, applies every command to the running encoder and logs `bitrate.jsonl` with the command's reason. Every parameter is explained in `ros_ws/src/rover_video/config/params.yaml`, and a test keeps that file complete. The stream starts at `bitrate_kbps` 500 until the governor's first command arrives, which is 155 kbit/s on the tuned profile. Invalid commands (including a zero target) are ignored with one warning per distinct bad value.
- **Displayability** (`rover_video/displayable.py`). A frame is displayable only if it decoded and every frame since the last keyframe arrived and decoded. After a `frame_seq` gap or a frame that failed to decode, frames stay suppressed until the next keyframe that decodes, because they are predicted from the missing or broken picture. The receiver decides what a keyframe is from the encoded bytes (`rover_video/nal.py`: an IDR slice in H.264, a random-access picture in H.265), not from the message's `keyframe` field, so a wrong flag cannot end the suppression early. Nothing is displayable before the first keyframe; duplicates and out-of-order frames never clear suppression. With `intra_refresh` a complete refresh cycle that started after the gap ends it too. When the encoder starts again and counts from 1, the state starts afresh. A new encoder can also continue the old numbers by chance, so a frame sent more than a second after the one before it waits for a keyframe too, and so does the first frame of a new decoder. Until 24 December 2026 a frame that arrived but failed to decode hid only itself. In 16 recorded local runs at 5 % loss (about 28,700 frames, H.264) that made no difference: every such frame came while the picture was hidden anyway. The receiver also asks for a keyframe after one. This is the classic-bug guard against counting concealed output as delivered.
- **Stall accounting** (`rover_video/stall.py`). With `T = 1/15 s`, a stall is a gap between displayable frames above `3T`; stall time is `gap - T` per stall; the 10 s percentage uses a sliding window clamped to the first received frame. The start and the end of the window count as displayable frames, so of a longer gap only the part inside the window counts, and the percentage can't pass 100. In the first second the displayable rate is at most 15 a second. The harness `metrics.stall_stats` does the same over `video_rx.jsonl` for the sweep, but over the whole measured window instead of 10 s.
- **Decoder** (`rover_video/decoder.py`). `appsrc ! h264parse|h265parse ! avdec_h264|avdec_h265 ! videoconvert ! videoscale ! video/x-raw,width=160,height=120,format=RGB ! appsink`. The caller assigns each pushed AU a PTS; decoded frames carry it back, so a frame maps to its exact `frame_seq` even when other AUs never decode. `thread-type=slice` keeps the decode delay at one frame (libav's default frame threading holds nine), and `discard-corrupted-frames=true` drops corrupt output instead of concealing it. A decoder that reports an error or takes no more data is replaced, at most once a second, and the receiver asks for a keyframe. An encoder that reports an error is started again the same way and goes on with a keyframe. Both are tested with errors made on purpose; no input is known that causes one.
- **Receiver node** (`rover_video/video_receiver_node.py`, with the receive path of a stream in `rover_video/stream_receiver.py`). One `video_rx.jsonl` record per received frame (frame_seq, t_recv_ns, t_decoded_ns, decode_ok, displayable, keyframe). `decode_ok` is "a decoded buffer was produced and the decoder bus reported no warning or error since the previous decoded frame"; an AU that never produces a buffer is reported failed when a later frame decodes or after a 1 s pending timeout. Every 500 ms it publishes `VideoStats` (displayable fps, stall state, 10 s stall percentage) on `/rl/video/stats` and `ReceiverReport` (window_s, video_rx_kbps, total_rx_kbps, frame_loss_pct, max_gap_ms, packet_loss_pct) on `/rl/video/receiver_report`; `frame_loss_pct` comes from `frame_seq` gaps, not from the nominal rate, so a slow encoder is not counted as loss. A frame or shard with an unknown codec counts as received bytes and is dropped, with one warning. `packet_loss_pct` is NaN unless frames are sent with error correction ([Epic 09](epic-09-video-fec.md)). Thumbnails go to `/rl/video/thumb` at up to 5 Hz, only from cleanly decoded frames.
- **Thumbnail mode** (`rover_video/sender.py`). A second encoder always makes 160x120 pictures at 2 frames a second, H.264, every one a keyframe. A `VideoMode` message on `/rl/video/mode` picks the stream that is sent: `thumbnail` sends the small pictures on `/rl/video/thumb_stream` and pauses the full stream, `full` goes back and starts with a forced keyframe. Payload never passes 60 kbit/s in any second: a picture that would is held back. Each stream has its own `frame_seq`, decoder and displayable state, and its records carry `stream`. `VideoStats` and the video fields of `ReceiverReport` describe the full stream only, so a pause shows up as a stall. It is not reported as frame loss, and no keyframe is requested meanwhile. `total_rx_kbps` counts both. The dashboard shows the newest picture of either. Not to be confused with `/rl/video/thumb`, which carries decoded pictures to the dashboard. On the profile with two radios (`tuned-dual`) the governor switches the mode when the video radio fails and when it is back. The other profiles always send full video.
- **Stack checks** (`tests/integration/test_video.py`). A real stack must show `/rl/video/frames` at about 15 Hz at base, at least 95 % displayable frames on a clean link, a live `BitrateCommand` lowering the measured frame byte rate, receiver reports reaching the rover, and container CPU/memory within budget.

## Key decisions and reasoning

- **Live bitrate, no rebuild path.** Both encoders honour the `bitrate` property in PLAYING, measured: switching 2000 -> 400 kbit/s moves the 3–6 s output window from 2049.8 to 408.9 kbit/s for H.264 and from 2204.3 to 430.3 kbit/s for H.265. The rebuild-at-keyframe path from the plan is therefore not implemented. The x265 element does start its encoder again by itself, which drops about four frames each time (note of 2026-12-24); `force_keyframe()` stays available.
- **The bitrate tests use the production source, not a test-only pattern.** The previous `ball` pattern produced at most about 287 kbit/s even at constant quantizer 0 (measured), so a 400 kbit/s target could not be exercised on it. The source is now scrolling SMPTE bars, which fill every target in [150, 2500] kbit/s, so `test_bitrate_change_applied_live` runs the pipeline the stack runs and the integration check changes the live target to 400 kbit/s.
- **`vbv-buf-capacity=500`** on x264enc (default 600) so a live change shows up within about half a second, and **`frame-threads=4`** on x265enc because a single frame thread cannot sustain 640x480@15 in the Docker VM.
- **`thread-type=slice` + `discard-corrupted-frames`** in the decoder, for live latency and honest `decode_ok`.
- **Decode to the thumbnail size in the pipeline** (160x120 RGB): the dashboard only needs thumbnails, and the GStreamer scale keeps per-frame Python work small.
- **Report window 2 s**, loss from sequence gaps, `max_gap_ms` from receipt intervals, `total_rx_kbps` is `video_rx_kbps` plus the thumbnails, because this node subscribes only to video.

## Interfaces for future epics

- `/rl/video/frames` carries `codec`, `bitrate_kbps` and `keyframe` per frame; the governor (Epic 03) reads `ReceiverReport.frame_loss_pct` and `max_gap_ms` and publishes `BitrateCommand`; the tuned profile work (Epic 06) moves the video class to UDP without touching this code. In a running stack the governor is the effective owner of the bitrate: it republishes the ABR target once per second (the frozen readiness contract expects the topic to keep flowing), so a manual command is overwritten within a second. The integration test stops the governor to observe a manual command on the encoder.
- `video_tx.jsonl`, `video_rx.jsonl` and `bitrate.jsonl` are the sweep's inputs: `video_bitrate_mean_kbps` from `video_tx`, `video_stall_pct`/`video_stalls_per_min`/`video_displayable_fps` from `video_rx` via `metrics.stall_stats` (windowed by `t_recv_ns`).
- The dashboard (Epic 05) consumes `/rl/video/thumb`, `VideoStats` and `VideoFrame.bitrate_kbps`.
- `tests/integration/test_video.py` is this epic's stack gate; `test_encoder.py::test_bitrate_change_applied_live` and `test_displayable.py::test_frames_after_gap_marked_non_displayable_until_keyframe` are the named classic-bug tests.

## Deviations from the plan

- **`timeoverlay` was missing from the image at first.** The element lives in the pango plugin (Ubuntu package `gstreamer1.0-x`), which the frozen apt list did not install; the encoder included it whenever the element existed and ran without it otherwise. Issue #89 added the one apt line, so the element is in the production pipeline and `gst-inspect-1.0 timeoverlay` succeeds.
- **H.265 live change verified instead of assumed**, so the rebuild path was dropped (see decisions).
- **`frame_loss_pct` is gap-based**, not nominal-rate-based, so encoder slowness is not reported as loss; this is the definition the ABR consumes.
- **The ball pattern capped the video class at about 134 kbit/s** at the default 2000 kbit/s target, so the rate caps could not bite and the ABR never climbed. Issue #89 replaced it with the scrolling SMPTE source; the measured table is below.

## Correction note (issue #89): richer moving test source

Issue #89 replaced `videotestsrc pattern=ball` with `videotestsrc pattern=smpte is-live=true horizontal-speed=16`, and `docker/apt-packages.txt` gained `gstreamer1.0-x` so `timeoverlay` is really in the pipeline. Both are needed for gate G5 and the closed-loop ABR: the ball content never reached 0.9 x target, so the video target sat at the 150 kbit/s floor in every sweep cell.

Steady-state encoder output, one `EncoderPipeline` per row, 6 s window after a 1 s warm-up, 640x480@15 with the production `timeoverlay` chain. Host load average 1.9-2.5 (quiet), `x264enc` ultrafast/zerolatency, `vbv-buf-capacity=500`.

| Target kbit/s | H.264 measured | ratio | H.265 measured | ratio | H.265 CPU |
|---|---|---|---|---|---|
| 150 | 153.2 | 1.02 | 155.7 | 1.04 | 70 % |
| 400 | 390.5 | 0.98 | 407.0 | 1.02 | 71 % |
| 800 | 790.5 | 0.99 | 912.6 | 1.14 | 75 % |
| 1500 | 1465.6 | 0.98 | 1702.2 | 1.13 | 75 % |
| 2000 | 1970.5 | 0.99 | 2169.1 | 1.09 | 75 % |
| 2500 | 2497.1 | 1.00 | 2605.6 | 1.04 | 76 % |

H.264 tracks every target within 3 % and uses 14-15 % of one core at 2500 kbit/s; H.265 tracks within 14 % at 70-76 % of a core, consistent with the existing H.265 throughput limitation. `horizontal-speed=16` was chosen by measurement: 0, 8, 16, 32 and 64 px/frame all fill 2500 kbit/s, and 16 gives visible motion without the CPU cost of 32 or 64. The scrolling content also makes a stall visible as frozen motion as well as a frozen timestamp.

## Known limitations and deferred items

- **H.265 throughput.** With `frame-threads=4`, x265enc sustains about 8.5 fps on the high-entropy smpte pattern and about 15 fps on ball in this VM; a full 15 fps H.265 stream on rich content is not achievable here. H.264 is the default and the measured configuration.
- **Burned-in timestamp** is in the pipeline since issue #89 (`gstreamer1.0-x`); earlier recordings had none, so stalls were visible only as frozen frames.
- **The SMPTE source is synthetic** and its rate tracks the encoder target by design; it is not evidence that real camera content would compress the same way.
- **Decoded-tail handling.** The parser holds the last AU until another arrives; with a stream that stops, up to one received frame is reported failed after the 1 s pending timeout (10 s for thumbnails, which are further apart). It is suppressed from displayability anyway once a gap follows.
- **`decode_ok` attribution is approximate.** A decoder warning is attributed to the frame that follows it in the output stream, not by content hash.
- **Error correction and UDP transport are described elsewhere** ([Epic 09](epic-09-video-fec.md) and Epic 06). Without error correction, packet loss amplifies to frame loss (10 % packet loss measured about 24 % frame loss at this frame size).
- The 640x480 `videotestsrc` feed is synthetic; there is no camera, and nothing here is measured on hardware.

## Correction note (issues #119 and #120): keyframe requests and the measured 5 % loss behaviour

The receiver now asks for keyframes itself, because waiting for the next regular one kept video frozen for up to a full interval after each lost frame: the base receiver sends `KeyframeRequest` on `/rl/video/keyframe_request` when the first frame arrives and whenever `frame_seq` skips, repeats every 150 ms until a keyframe arrives, and the rover forces a keyframe at most once per 200 ms (logged in `bitrate.jsonl` with reason `keyframe_request`). The rate limit exists because a forced keyframe is the largest frame in the stream and a request storm would make a lossy link worse.

Measured recovery after a 300 ms 100 % blackout of the rover's radio egress (tuned, clean link otherwise, RTT p50 2.7 ms, three runs each): with requests 52-67 ms from the first detected gap to the next displayable frame (median 66 ms); with `force_keyframes: false` 198-736 ms (median 334 ms). In-process, against the real encoder, a forced keyframe lands on the next frame (66.7 ms) where the regular interval took 733.3 ms.

The tuned profile now uses a 10-frame keyframe interval (the `key_int_max` parameter; 0 means the profile default), so a lost request costs at most 10 frames of suppression instead of 15; baseline keeps 15.

Stack check (`tests/integration/test_video_resilience.py`): tuned, 5 % loss on both radio egress paths, 30 to 100 s to let the closed loop settle (until the displayable rate is stable), then a 30 s window. The test asserts at most 20 % stall and at least 10 displayable frames a second. Five early runs with a fixed 60 s of settling measured 9.4-16.3 % and 12.1-12.8 fps, but four later ones on a quiet machine (2026-10-26) measured 11.6 to 12.0 fps, so the first limit of 12 was inside the noise. The settling is deliberate: when these runs were made the ABR started at 2000 kbit/s and needed about 45 s of loss to reach the 150 kbit/s floor, so the first 30 s after the loss step measured that transient (29.4 % stall and 9.8 fps), not steady-state resilience. The stream now starts at 500 kbit/s. The sweep's 5 s warm-up is the transient definition gate G5 uses.

## Note (2026-12-24): options against frozen video

Several ways to shorten freezes on a lossy link now exist. **None has been chosen yet.** Every one is off by default, and only a comparison on a quiet machine decides which is switched on.

**Already in use.** The source is the scrolling SMPTE pattern (correction note for issue #89), and the receiver asks for a keyframe after a gap (correction note for issues #119 and #120).

**Options, all parameters of `encoder_node`:**

| Parameter | What it does | What it costs |
|---|---|---|
| `duplicate_max_kbps` | Sends every frame twice, half a frame apart or just before the next one, at or below this bitrate; tuned profiles only | Twice the video traffic, on top of the bitrate target |
| `low_rate_key_int`, `low_rate_kbps` | A keyframe at least every so many frames, at or below this bitrate | Fewer bits for each picture |
| `low_res_kbps`, `low_res_width`, `low_res_height` | A smaller picture at or below this bitrate: more bits for each pixel and smaller keyframes, but other frames as large as before | Detail |
| `intra_refresh` | H.264 only: refreshes the picture band by band, so there are no large frames after the first | Recovery after a loss is slower than with a keyframe: usually 10 to 19 frames |
| `fec_enabled` | Sends every frame in pieces with spare ones, described in [Epic 09](epic-09-video-fec.md) | Up to half of the bitrate goes to the spare pieces |

- The 10 to 19 frames follow from the rule at an interval of 10: the receiver waits for a complete refresh that started after the loss. When the decoder holds pictures back it can take up to about 33.
- The two low-bitrate options may rarely be active. They do nothing while the governor asks for more than their limit, so a comparison has to report how many frames were sent below it.

**Frame duplication was measured, and stays off.** Sweep of 2026-10-27, tuned profile, quick matrix, three repetitions, duplication at or below 400 kbit/s:

| Condition | Stall without | Stall with |
|---|---|---|
| c01 (5 % loss) | 70.0 % | 57.9 % |
| c03 (20 % loss, 2000 kbit/s) | 67.8 % | 42.3 % |
| c04 (5 % loss, 800 kbit/s) | 29.0 % | 40.0 % |

At c04 it also cut science delivery to 0.39. These numbers need measuring again, for two reasons:

- The emulated queue counted packets that were only waiting out their delay. On a link with a rate limit it dropped small packets that there was room for, which punishes a second copy most. This applies to c03 and c04, not to c01.
- The recording also pulled the dashboard's pictures from base to rover over the same link. That is the opposite direction to the video, but it can delay keyframe requests and receiver reports.

By how much either changed the result is not known. In a short local trial on 24 December 2026, correcting the queue alone lowered the frozen share at 5 % loss and 800 kbit/s from 39 and 40 % to 25 and 26 %, without any option. That is two runs of 40 s each, on a laptop that was also running other work. The load was not noted and there is no run link, so it shows a direction only.

**A fault found on the way.** The H.265 stream carried its headers only in the very first frame. A receiver that missed that frame decoded 0 of the 44 that followed (in-process, real encoder and decoder). The headers now come with every keyframe.

**A clock that is set back** used to stop requested keyframes and thumbnails, and made the receiver's rates wrong, for as long as the step was. Now waits end at once and the statistics start again (`rover_video/clock.py`), and the timers of both nodes run on a clock that is never set. Checked in unit tests, not with a real clock step on a stack.

**With H.265, every bitrate change drops about four frames** (in-process, real encoder): the encoder starts again and loses the frames it holds. Options that change the bitrate more often pay this each time.

**Which options work with H.265.** Only `intra_refresh` needs H.264: the encoder node warns and runs without it. Thumbnails are always H.264, whatever the full stream uses, and work next to an H.265 stream. The others work with both: `low_rate_kbps`, `low_res_kbps`, `fec_enabled` and `duplicate_max_kbps`. All eight combinations of the first three run with the real encoder and decoder through two lost frames, one of them at the low bitrate where the options act, two bitrate changes and a thumbnail phase; the second copy is on in four of them. Every frame that counts as shown is compared with an undamaged picture (`test_h265_options.py`). One stack test switches them all on together and checks that at the low bitrate frames are sent twice and the interval is short (`test_video_options.py`). It does not check the picture size. None of this says that H.265 is worth using: it still cannot keep up with 15 frames a second on rich content here.

**Cost of the Python code.** Measured on a busy machine, as CPU time, with recorded 640x480 frames of about 1.8 kB at 15 a second. This is the best of several runs.

| Work for one frame | CPU time | Share of a core |
|---|---|---|
| Receiving a whole frame | 10 to 12 µs | 0.02 % |
| Splitting into 8 + 4 pieces | 3 µs | below 0.01 % |
| Receiving 8 + 4 pieces | 25 to 36 µs | 0.04 to 0.06 % |
| The same, with two pieces to repair | 190 µs | 0.28 % |
| Whole encoder pipeline, H.264 at 1000 kbit/s (container) | | 14.5 % |
| Whole decoder pipeline, scaling to 160x120 (container) | | 6.4 % |

The first four rows ran on the host without ROS or GStreamer. The Python code is too small a part to be worth making faster. Sending through the middleware is not included.
