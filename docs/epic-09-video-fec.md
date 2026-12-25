# Epic 09 — Video error correction

**Status: 24 December 2026.** Built and shown to repair frames on running stacks. Off by default: whether it is worth switching on has not been measured on a quiet machine yet, see [Still to be measured](#still-to-be-measured). Unless a run is linked, the numbers here come from local tests and trials and are not published results.

## Goal

A lost packet costs a whole frame, and a lost frame freezes the picture until the next keyframe. Epic 02 measured about 24 % lost frames at 10 % packet loss. With error correction each frame is sent in pieces plus a few spare ones, so that the base can rebuild a frame although some pieces are missing. A frame that cannot be rebuilt completely is never shown.

| Word | Meaning |
|---|---|
| shard | one piece of a frame, about one packet, sent as its own message |
| `k` data shards | the frame itself, cut into pieces |
| `m` parity shards | spare pieces; any `k` of the `k + m` rebuild the frame |

## How frames travel as shards

With `fec_enabled: true` on the encoder node, each frame of the full stream is sent as `k` data and `m` parity `VideoShard` messages on `/rl/video/shard`, and nothing is sent on `/rl/video/frames`. The receiver needs no setting: it listens to both topics. Thumbnails are never split.

- **How many.** A frame gets as many data shards as it needs packets anyway: one for every 1200 bytes, at most 32. A fixed 8 would turn a 2500-byte frame from 2 packets into 8, plus parity. Many queues count packets and not bytes, so at a low bitrate those extra packets alone could fill them.
- **Spacing.** The shards of a frame leave 4 ms apart, closer for more than 11 of them, so that the last one is out 45 ms after the first, or up to 48 ms with the 1 ms timer that sends them. Zenoh merges messages that leave together into one packet, and shards in one packet are lost together. Sent all at once, hardly any frame lost only a part of its shards, so the parity did almost nothing (see below).
- **Rebuilding.** A frame goes to the decoder as soon as any `k` of its shards are there. A frame that is not complete 133 ms (two frame intervals) after its first shard is given up and counts as lost, with the usual consequences: a keyframe request, and nothing displayable until the next keyframe. No part of an incomplete frame reaches the decoder. The deadline also ends a frame that is sent too slowly: if the encoder program stands still for longer than that between two shards, the frame is lost on a perfect link. Seen once, on a busy machine.
- **Order.** The decoder needs frames in order, so a complete frame waits for an older one that can still be completed, at most until that one's deadline. A frame of which nothing arrived holds nothing back.
- **Bitrate.** The bitrate the governor allows covers the parity too: the encoder gets the share `k`/(`k` + `m`) of an average frame. Without parity that is everything. With parity it is half of a target up to 215 kbit/s, because a frame is a single shard there and parity can't be less than one whole shard. Above that it is between 60 and about 90 %, depending on the loss. Otherwise turning error correction on would send more than the budget allows. The picture gets fewer bits in return. This holds for average frames. With keyframes six times as large as the others, a calculation gives between 13 % under and 20 % over the target, because frames are cut into whole shards.
- **Target.** Each shard names the encoder's whole target, parity included, as `bitrate_kbps`, like a whole frame does.
- **Load.** Every shard that arrives counts in the receiver report: parity, copies, and shards of frames that were given up. Message headers do not count, as before, but they matter more now, with one message for each packet instead of one for each frame.
- **Loss.** `frame_loss_pct` in the receiver report counts frames that were not rebuilt. While parity repairs everything it stays 0, even with a third of the packets lost. `packet_loss_pct` is the share of shards that were lost before any repair, over the same two seconds. A frame counts once all its shards are there or 133 ms have passed. A frame of which nothing arrived counts with the median number of shards, which is too many if mostly small frames vanish. The number is NaN with whole frames, before the first shard and while thumbnails replace the video. With a copy of each frame, a copy that vanished entirely is not counted.
- **Parity.** `m = ceil(k * r)`. The ratio `r` is `min(0.5, 2 * loss)`, rounded up to eighths. It starts at a quarter. It rises at most once a second, and falls only after ten seconds in which less was enough, to the most that was needed in them. Otherwise one lost probe among thirty would move it, and the encoder's bitrate with it, all the time. The link monitor reports no loss at all until its first probes are two seconds old, so what it says in the first 2.5 seconds is ignored. The loss is `probe_loss_pct` from `/rl/link/quality/rover`, or with two radios `loss_pct` of `radio24` from `/rl/link/radio_health`; never the emulator's settings. A probe counts as lost when it or its echo is, so the number covers both directions: 10 % each way reads as 19 %. It is used as it is.
- **Copies.** A frame that is sent twice (`duplicate_max_kbps`) is split the same way both times, because shards made with different parity can't be combined.
- **Limits of the parity.** The number rests on about 30 probes, so it is coarse and a few seconds old. At no measured loss there is no parity, and the first losses after a quiet time hit unprotected frames. With H.265 each change of parity changes the encoder's bitrate, which reopens x265 and drops the frames it holds. On a link that loses packets because it is full, parity adds packets and can keep the loss, and with it itself, up.
- **Queue.** The video class keeps only the newest few messages: one or two on the tuned profiles, ten on baseline. The shards of one frame arrive together, so this topic keeps 96: two frames of the largest size.
- **Records.** `video_tx` and `video_rx` carry `fec_k` and `fec_m`, and `video_rx` also `shards_rx`, the number of different shards that arrived before the deadline. A receive record is written once that number is final, up to 133 ms after the frame was decoded.

## Interfaces

- `VideoShard` on `/rl/video/shard`: frame number, send time, codec, keyframe flag, index, `k`, `m`, frame length, target bitrate and the bytes of one shard.
- `ReceiverReport.packet_loss_pct` on `/rl/video/receiver_report`: loss before repair, for the governor. It uses the larger of this and the loss it works out from missing frames.
- `fec_enabled` in `ros_ws/src/rover_video/config/params.yaml` is the only setting. The base needs none.
- The readiness check accepts whole frames or shards, so a stack with error correction on becomes ready like any other.

- `rover_video.fec.encode(frame, k, m)` returns `k` data shards and then `m` parity shards, all of the same even length. With `m = 0`, which the package rejects, it returns the data shards alone.
- `rover_video.fec.decode(shards, k, m, frame_bytes)` takes the shards that arrived, keyed by index, and the original frame length. It returns the exact frame or `None`, and does not raise on numbers that make no sense, because they come from the network.
- **A damaged shard is not detected.** Changing one shard gave wrong output with no error. The package only fills in missing shards, so shards from different frames must never be mixed. So `encode` stores a CRC-32 of the frame behind it, which adds 4 bytes before padding, and `decode` returns `None` when it does not match.

## Key decisions

- **Sized by packets, not a fixed 8 shards.** A small frame would otherwise become 8 to 12 packets instead of 1 or 2.
- **Sent apart, not all at once.** Otherwise the transport puts the shards of a frame into one packet, and they are lost together.
- **The parity is paid for out of the video's own bitrate**, so switching it on does not send more than the budget allows.
- **The governor sees the loss before repair.** Otherwise it takes a repaired link for a good one and raises the bitrate until packets of other classes are lost. In the second trial below only 37 % of the science arrived that way on the 800 kbit/s link. The price: above about 5 % packet loss the default governor now goes down to 150 kbit/s although the frames are repaired. With `loss_aware: true` it does not, in a simulation without a rate limit.
- **The library is `reed-solomon-leopard==0.2.1`**, chosen because any `k` shards are always enough and it has a wheel for this runtime. The comparison is in the [appendix](#appendix-choosing-the-library).

## Trials so far

**None of this decides anything.** The trials ran on a busy machine or on shared CI runners, with few runs. They show large effects and which mistakes to avoid.

### First trial: the loss hidden from the governor

On 24 December 2026, before 06:22, on a laptop that was also running other work. The load was not noted, and the runs were local, so there is no link to them. One tuned stack at a time with the governor running, 5 % loss and 100 ms in each direction, 40 s for each value, two runs where two values are given. **The machine was busy and there are only one or two runs of each, so this shows large effects and decides nothing.** The rate limits use a queue that counts bytes, like the corrected emulator.

| Rate limit | Without: video frozen | 8 fixed shards, sent at once | Sized by packets, 4 ms apart |
|---|---|---|---|
| none | 29 % | not run | 5 and 20 % |
| 2000 kbit/s | 28 and 29 % | 28 and 32 % | 8 and 18 % |
| 800 kbit/s | 25 and 26 % | 34 and 36 % | 20 and 24 % |

- **Sent at once, parity doesn't help.** Only 0.2 to 1.7 % of the frames lost a part of their shards, while 9 to 11 % lost everything. Sent apart, 23 to 37 % lost a part, and most of those were rebuilt.
- **The bitrate rises with it.** Without error correction the governor stayed at its lower limit of 150 kbit/s. With it the target reached 1250 to 1390 kbit/s on the 2000 kbit/s link and 490 to 535 kbit/s on the 800 kbit/s one, because few frames were reported lost.
- **Little gain on the narrow link.** At 800 kbit/s 9 to 13 % of the packets were dropped with it, against 5 % without: the governor didn't see the losses that parity repaired and climbed too far. `packet_loss_pct` was added because of this.

### Second trial: the loss visible to the governor

On 24 December 2026, with the same links and loss, 45 s for each run and three runs of each, on [shared CI runners](https://github.com/broiisapro/rover-link/actions/runs/51583257141). A direction, not a result.

| Rate limit | Error correction | Video frozen | Bitrate target | Science that arrived |
|---|---|---|---|---|
| 800 kbit/s | off (6 runs) | 21 to 30 % | 162 to 172 kbit/s | all |
| 800 kbit/s | on, loss hidden from the governor | 14.5, 21.9 and 25.7 % | 543 kbit/s | 37 % |
| 800 kbit/s | on, governor reads `packet_loss_pct` | 2.5, 3.1 and 7.4 % | 153 kbit/s | all |
| 2000 kbit/s | off (6 runs) | 23 to 28 % | 154 to 173 kbit/s | all |
| 2000 kbit/s | on, loss hidden from the governor | 1.5, 9.3 and 13.3 % | 1142 kbit/s | all |
| 2000 kbit/s | on, governor reads `packet_loss_pct` | 2.7, 5.7 and 4.7 % | 160 kbit/s | all |

Target and science are medians. So error correction must not be used without a governor that reads `packet_loss_pct`. The price is the picture: the target stays at its lower limit, and half of it is parity.

### What that costs the picture

At a target of 150 kbit/s with parity the encoder gets about 75. The quality at such rates was measured outside the stack, with the encoder settings of this package (H.264, 640x480, 15 frames a second, a keyframe every 10 frames), 10 seconds for each value, without the first second. Nothing was lost on the way, and the load of the machine doesn't change these numbers. The 320x240 pictures were scaled back to 640x480 before comparing. Higher is better; PSNR and SSIM are medians over the frames, for brightness only.

| Encoder bitrate | Test bars 640x480 | Test bars 320x240 | Texture 640x480 | Texture 320x240 |
|---|---|---|---|---|
| 75 kbit/s | 21.0 dB, 0.84 | 23.6 dB, 0.90 | 23.4 dB, 0.33 | 26.3 dB, 0.51 |
| 100 kbit/s | 23.0 dB, 0.89 | 23.8 dB, 0.90 | 25.5 dB, 0.46 | 26.9 dB, 0.56 |
| 150 kbit/s | 23.6 dB, 0.91 | 24.0 dB, 0.92 | 26.7 dB, 0.55 | 27.8 dB, 0.63 |
| 300 kbit/s | 24.9 dB, 0.94 | 24.3 dB, 0.93 | 28.2 dB, 0.69 | 29.3 dB, 0.73 |
| 500 kbit/s | 27.4 dB, 0.96 | 24.3 dB, 0.94 | 29.8 dB, 0.79 | 30.2 dB, 0.79 |
| 1000 kbit/s | 35.8 dB, 0.99 | 24.4 dB, 0.94 | 32.5 dB, 0.89 | 30.7 dB, 0.81 |

- **640x480 at 75 kbit/s falls apart.** The texture turns into blocks of 16 pixels. On the test bars one frame in twenty is at 11 dB or less.
- **320x240 makes up for most of it.** At 75 kbit/s it comes close to 640x480 at 150, which is what the picture gets without error correction: 0.4 dB and 0.04 lower on the texture, the same on the bars.
- **So the two belong together.** With `fec_enabled`, `low_res_kbps: 150` switches to the small picture while the encoder's share is that low. Checked with the real encoder: small at targets of 155 and 200 kbit/s, full size again at 500. On a busy machine at 10 % loss, one run at a target of 155 kbit/s showed 347 of 356 frames that arrived. Both are off by default, and the pair has not been compared on a quiet machine.

The texture is random noise with the brightness spectrum of natural scenes, moving 4 pixels a frame with some shaking. **No real camera picture was used**, so whether a driver can steer by the result is not known.

## Limits

- **It needs the governor's help.** Without a governor that reads `packet_loss_pct` it must not be used. The one in this repository does; an older or different one takes a repaired link for a good one.
- **Little is left for the picture at a low target**, half of it below about 215 kbit/s.
- **No parity without measured loss.** The first losses after a quiet time hit unprotected frames.
- **A long burst takes a whole frame.** The shards of a frame leave within 48 ms, so an outage of that length loses all of them, whatever the parity.
- **H.265 loses about four frames at each change of parity**, because the encoder starts again.
- **The licence notice** of the library's Rust code has to be added to an image that is passed on to others, see the appendix.

## Still to be measured

- On a quiet machine: frozen video with and without it at 10 and 20 % loss, and what the extra packets cost driving, telemetry and science. Then the same with the smaller picture.
- The cost of sending several messages for each frame. Splitting and rebuilding take under 0.3 % of a core (Epic 02), but sending is not included in that.
- Coding speed inside the Linux image and on rover hardware.
- Whether a driver can steer by the picture that is left at a low target.

## Appendix: choosing the library

### Requirements

- `encode(frame, k, m) -> list[bytes]` and `decode(shards, k, m, frame_bytes) -> bytes | None`.
- `m = ceil(k * min(0.5, 2 * loss))`, compared here at `k = 8`, so `m` is 0 to 4. Frames are sent with 1 to 32 data shards, see [How frames travel as shards](#how-frames-travel-as-shards).
- Any `m` lost shards give back the exact frame. With `m + 1` lost, `decode` returns `None`, never a wrong frame.
- H.264 at 15 frames/s and 150-2500 kbit/s: frames of roughly 1-25 kB, keyframes larger, one frame every 66.7 ms.
- Python 3.12 on Ubuntu 24.04, linux/aarch64, installed by uv from `docker/requirements-ros.txt`. No compiler or Rust toolchain should have to be added to the image.
- A licence that fits an Apache-2.0 repository, for the package and for what it bundles. No GPL or AGPL.

Lost shards are known by their index, so this is erasure decoding at known positions. "MDS" below means that any `k` of the `k + m` shards are always enough.

### Candidates

Versions, dates, licences and wheel names were read on 2026-12-24 from the [PyPI JSON API](https://docs.pypi.org/api/json/) (`https://pypi.org/pypi/<name>/json`), the wheels and source archives, and the project repositories. "Wheel" means one that fits CPython 3.12 on manylinux aarch64.

| Package | Licence, including bundled code | Wheel | Last release and upkeep | Recovery | Size limits | Result |
|---|---|---|---|---|---|---|
| [reed-solomon-leopard 0.2.1](https://pypi.org/project/reed-solomon-leopard/0.2.1/) | MIT; contains reed-solomon-simd 3.0.1, MIT AND BSD-3-Clause | yes, `cp312`, manylinux 2.17 | 2024-11-25; one contributor, no commits since. The [Rust crate](https://github.com/AndersTrier/reed-solomon-simd) under it was released 2025-10-14 | MDS | equal shards, even length, at least 2 bytes; `m = 0` rejected | **chosen** |
| [raptorq 2.0.2](https://pypi.org/project/raptorq/2.0.2/) | Apache-2.0; compiled-in crates MIT, Apache-2.0 or Unicode-3.0 | yes, `abi3`, manylinux 2.17 | 2026-11-19; commits this week | probabilistic | the packet-size argument is rounded down to a multiple of 8; 4 extra bytes per shard | rejected |
| [pyeclib 1.8.0](https://pypi.org/project/pyeclib/1.8.0/) | BSD-2-Clause; bundles liberasurecode (BSD-2-Clause) and ISA-L (BSD-3-Clause) | yes, `abi3`, manylinux 2.17 | 2026-04-22; maintained in OpenStack | MDS with its Reed-Solomon backends at this `k` and `m` | 80-byte header on every shard | rejected |
| [reedsolo 1.7.0](https://pypi.org/project/reedsolo/1.7.0/) | Unlicense or MIT-0, user's choice | pure Python | 2023-01-17; later 2.x releases are yanked or beta, repository active | MDS | 255-byte codewords, so frames must be interleaved | rejected: too slow |
| [pyfinite 1.9.1](https://pypi.org/project/pyfinite/1.9.1/) | MIT | source only, pure Python | 2022-11-02 | MDS | one byte per shard per call | rejected: too slow |
| [galois 0.5.1](https://pypi.org/project/galois/0.5.1/) | MIT; needs numba and llvmlite (licences of the code bundled in those: not checked) | pure Python, but numba and llvmlite are compiled | 2026-12-21; active | MDS | 255-byte codewords | rejected: far too slow |
| [unireedsolomon 1.0.6](https://pypi.org/project/unireedsolomon/1.0.6/) | MIT | source only | 2023-04-15 | MDS | 255-byte codewords | rejected: same design as reedsolo; speed not checked |
| [erasure-coding 0.2.1](https://pypi.org/project/erasure-coding/0.2.1/) | Apache-2.0; other compiled-in crates not checked | yes, `cp312` | 2025-02-17 | MDS | needs only a third of the shards, a [fixed ratio](https://github.com/paritytech/erasure-coding/blob/main/src/lib.rs) | rejected: `k` cannot be chosen, and the general decode call is commented out in the source |
| [pyjerasure 1.0.1](https://pypi.org/project/pyjerasure/1.0.1/) | Apache-2.0; licences of the Jerasure and gf-complete code it links: not checked | none for 3.12; source needs the Jerasure headers | 2022-05-06; [repository archived](https://github.com/ktnrg45/pyjerasure) | not checked | not checked | rejected: does not build without extra system packages |
| [zfec 1.6.0.0](https://pypi.org/project/zfec/1.6.0.0/) | GPL-2.0-or-later, or [TGPPL 1.0](https://github.com/tahoe-lafs/zfec/blob/master/COPYING.TGPPL.rst) or later | none for linux aarch64 | 2024-11-15 (a 2025 post-release is yanked) | MDS | not checked | rejected: licence |
| [zfex 1.6.0.1](https://pypi.org/project/zfex/1.6.0.1/) | GPL-2.0-or-later on PyPI; a fork of zfec | none for 3.12 | 2022-12-07 | not checked | not checked | rejected: licence |
| [pyreedsolomon 1.0.3](https://pypi.org/project/pyreedsolomon/1.0.3/) | GPL-3.0-or-later | not checked | 2021-01-29 | not checked | not checked | rejected: licence |
| [pyraptorq 0.1.7](https://pypi.org/project/pyraptorq/0.1.7/) | none stated on PyPI or in the [repository](https://github.com/yungwine/pyraptorq) | bundles an aarch64 library | 2024-03-06 | probabilistic | not checked | rejected: no licence to use it under |
| Own GF(256) code | this repository's | no dependency, or numpy only | ours to maintain | MDS (Cauchy matrix) | none | fallback |

Four more were ruled out from their PyPI entry alone: `libraptorq` 18.3.0 (Python 2 wheel), `reed-solomon-py` 0.1.0 (no aarch64 wheel), `reed-solomon-ccsds` 1.0.3 (fixed 255/223 code) and `py-jam-erasure-bindings` 0.1.0 (GPL-3.0-only).

Two licences needed a closer look:

- **zfec** is dual-licensed, but the second option does not help. The TGPPL is also copyleft: it lets a derived work stay closed for up to 12 months and then requires it to be released under the same licence.
- **reed-solomon-leopard** declares MIT, and its `Cargo.lock` pins what is compiled in. The part that matters most is reed-solomon-simd, whose [licence file](https://github.com/AndersTrier/reed-solomon-simd/blob/master/LICENSE) covers code derived from Leopard-RS under BSD-3-Clause. All 29 of its non-Windows crates were looked up on crates.io ([for example](https://crates.io/api/v1/crates/reed-solomon-simd/3.0.1)) and none is copyleft. The wheel ships only the binding's own MIT text, so anyone distributing an image that contains it should add the reed-solomon-simd licence file, which carries the BSD-3-Clause notice.

### Recovery checks

Each codec was wrapped in the two-function interface above and tested at `k = 8`:

- **Every loss pattern.** All 1088 ways to lose 1 to `m` shards for `m` = 1 to 4, with fresh random bytes each time and the surviving shards in random order.
- **Too few shards.** All 1278 ways to lose exactly `m + 1`.
- **Random drops.** 5000 frames of 1 to 30000 random bytes, with random `m` and 0 to `m` random losses.

| Codec | Frame size for the pattern tests | Up to `m` lost: exact | `m + 1` lost: `None` | Random drops: exact |
|---|---|---|---|---|
| reed-solomon-leopard 0.2.1 | 1499 bytes | 1088 / 1088 | 1278 / 1278 | 5000 / 5000 |
| raptorq 2.0.2 | 1499 bytes | 1088 / 1088 | 1278 / 1278 | 5000 / 5000 |
| Own code, pure Python | 1499 bytes | 1088 / 1088 | 1278 / 1278 | 5000 / 5000 |
| Own code, numpy | 1499 bytes | 1088 / 1088 | 1278 / 1278 | 5000 / 5000 |
| reedsolo 1.7.0 | 41 bytes | 1088 / 1088 | 1278 / 1278 | not checked |
| pyfinite 1.9.1 | 41 bytes | 1088 / 1088 | 1278 / 1278 | not checked |

The wrappers count shards and return `None` below `k`, except for raptorq and reedsolo, which report it themselves. Called directly with too few shards, reed-solomon-leopard raises `ValueError: not enough shards`; it does not return bytes.

**RaptorQ passes only because `k` is 8.** Its [README](https://github.com/cberner/raptorq) gives a 1 in 256 chance of failure when exactly `k` packets arrive, and [RFC 6330](https://www.rfc-editor.org/rfc/rfc6330) says that "in rare cases" more than `k` are needed. Which packet sets fail depends on their numbers, not on the data, so a small code can be tested completely. With `m = 4`, every choice of `k` packets decoded for `k` from 2 to 8, and some failed for every `k` from 9 to 16 (3 of 715 at `k = 9`, 19 of 4845 at `k = 16`).

### Benchmark

**These numbers show feasibility only.** They come from a busy machine on macOS arm64 and were not taken inside the Linux image or on rover hardware.

- Machine: Apple M5, 10 cores, 32 GB, macOS 27.3, CPython 3.12.13.
- `uptime` load averages: 55.4 / 55.4 / 39.1 before and 52.3 / 54.8 / 39.2 after the main run (2026-12-24, 00:40 local time). That is over five times the core count, so the p95 values mostly show waiting for a core.
- Method: one process, random bytes as the frame, `time.perf_counter_ns` around each call. "Encode" includes splitting and padding. "Decode" is the worst case: `m` random data shards missing, everything rebuilt and joined. For each frame the four codecs ran one after another in random order, so they shared the same load. 1000 frames per row after 10 warm-up frames.
- "Share" is encode plus decode as a percentage of the 66.7 ms frame interval, from the medians and from the two p95 values added together.

Times are milliseconds per frame.

| Codec | Frame (bytes) | m | Encode median | Encode p95 | Decode median | Decode p95 | Share, median | Share, p95 |
|---|---|---|---|---|---|---|---|---|
| reed-solomon-leopard | 1500 | 1 | 0.003 | 0.014 | 0.171 | 0.798 | 0.26 % | 1.22 % |
| reed-solomon-leopard | 1500 | 2 | 0.002 | 0.011 | 0.111 | 0.665 | 0.17 % | 1.01 % |
| reed-solomon-leopard | 1500 | 4 | 0.002 | 0.014 | 0.112 | 0.813 | 0.17 % | 1.24 % |
| reed-solomon-leopard | 6000 | 1 | 0.002 | 0.014 | 0.113 | 0.763 | 0.17 % | 1.17 % |
| reed-solomon-leopard | 6000 | 2 | 0.005 | 0.013 | 0.123 | 0.761 | 0.19 % | 1.16 % |
| reed-solomon-leopard | 6000 | 4 | 0.006 | 0.014 | 0.125 | 0.454 | 0.20 % | 0.70 % |
| reed-solomon-leopard | 25000 | 1 | 0.005 | 0.015 | 0.120 | 0.460 | 0.19 % | 0.71 % |
| reed-solomon-leopard | 25000 | 2 | 0.008 | 0.027 | 0.127 | 0.821 | 0.20 % | 1.27 % |
| reed-solomon-leopard | 25000 | 4 | 0.019 | 0.067 | 0.289 | 1.197 | 0.46 % | 1.89 % |
| raptorq | 1500 | 1 | 0.029 | 0.125 | 0.021 | 0.098 | 0.07 % | 0.33 % |
| raptorq | 1500 | 2 | 0.017 | 0.112 | 0.017 | 0.066 | 0.05 % | 0.27 % |
| raptorq | 1500 | 4 | 0.016 | 0.111 | 0.017 | 0.068 | 0.05 % | 0.27 % |
| raptorq | 6000 | 1 | 0.023 | 0.165 | 0.021 | 0.089 | 0.07 % | 0.38 % |
| raptorq | 6000 | 2 | 0.036 | 0.156 | 0.026 | 0.086 | 0.09 % | 0.36 % |
| raptorq | 6000 | 4 | 0.039 | 0.121 | 0.028 | 0.080 | 0.10 % | 0.30 % |
| raptorq | 25000 | 1 | 0.052 | 0.187 | 0.049 | 0.159 | 0.15 % | 0.52 % |
| raptorq | 25000 | 2 | 0.071 | 0.389 | 0.055 | 0.334 | 0.19 % | 1.08 % |
| raptorq | 25000 | 4 | 0.149 | 0.761 | 0.109 | 0.560 | 0.39 % | 1.98 % |
| own, pure Python | 1500 | 1 | 0.007 | 0.020 | 0.010 | 0.040 | 0.02 % | 0.09 % |
| own, pure Python | 1500 | 2 | 0.007 | 0.024 | 0.012 | 0.056 | 0.03 % | 0.12 % |
| own, pure Python | 1500 | 4 | 0.012 | 0.044 | 0.026 | 0.149 | 0.06 % | 0.29 % |
| own, pure Python | 6000 | 1 | 0.008 | 0.040 | 0.011 | 0.057 | 0.03 % | 0.15 % |
| own, pure Python | 6000 | 2 | 0.018 | 0.057 | 0.026 | 0.098 | 0.07 % | 0.23 % |
| own, pure Python | 6000 | 4 | 0.031 | 0.085 | 0.054 | 0.179 | 0.13 % | 0.40 % |
| own, pure Python | 25000 | 1 | 0.025 | 0.070 | 0.031 | 0.095 | 0.08 % | 0.25 % |
| own, pure Python | 25000 | 2 | 0.049 | 0.284 | 0.067 | 0.343 | 0.17 % | 0.94 % |
| own, pure Python | 25000 | 4 | 0.169 | 1.104 | 0.246 | 1.038 | 0.62 % | 3.21 % |
| own, numpy | 1500 | 1 | 0.022 | 0.082 | 0.018 | 0.083 | 0.06 % | 0.25 % |
| own, numpy | 1500 | 2 | 0.019 | 0.131 | 0.024 | 0.130 | 0.06 % | 0.39 % |
| own, numpy | 1500 | 4 | 0.034 | 0.238 | 0.051 | 0.282 | 0.13 % | 0.78 % |
| own, numpy | 6000 | 1 | 0.017 | 0.125 | 0.018 | 0.135 | 0.05 % | 0.39 % |
| own, numpy | 6000 | 2 | 0.038 | 0.181 | 0.041 | 0.310 | 0.12 % | 0.74 % |
| own, numpy | 6000 | 4 | 0.067 | 0.267 | 0.084 | 0.346 | 0.23 % | 0.92 % |
| own, numpy | 25000 | 1 | 0.040 | 0.174 | 0.044 | 0.219 | 0.12 % | 0.59 % |
| own, numpy | 25000 | 2 | 0.087 | 0.634 | 0.091 | 0.717 | 0.27 % | 2.03 % |
| own, numpy | 25000 | 4 | 0.405 | 2.699 | 0.487 | 3.356 | 1.34 % | 9.08 % |

The two slow packages ran separately, a minute or two earlier, at a one-minute load of 58 to 60. They got 12 frames per row at 1500 bytes and 8 at the larger sizes, too few for a p95, so the slowest call is given instead.

| Codec | Frame (bytes) | m | Encode median | Encode slowest | Decode median | Decode slowest | Share, median | Share, slowest |
|---|---|---|---|---|---|---|---|---|
| reedsolo | 1500 | 1 | 0.324 | 3.483 | 1.889 | 9.353 | 3.3 % | 19 % |
| reedsolo | 1500 | 2 | 0.619 | 1.027 | 4.471 | 17.688 | 7.6 % | 28 % |
| reedsolo | 1500 | 4 | 1.057 | 67.210 | 10.576 | 34.566 | 17 % | 153 % |
| reedsolo | 6000 | 1 | 6.415 | 22.121 | 35.674 | 194.186 | 63 % | 324 % |
| reedsolo | 6000 | 2 | 1.221 | 3.377 | 22.969 | 122.570 | 36 % | 189 % |
| reedsolo | 6000 | 4 | 4.114 | 45.602 | 96.116 | 357.875 | 150 % | 605 % |
| reedsolo | 25000 | 1 | 8.785 | 85.051 | 92.455 | 190.535 | 152 % | 413 % |
| reedsolo | 25000 | 2 | 35.934 | 77.361 | 375.164 | 425.181 | 616 % | 753 % |
| reedsolo | 25000 | 4 | 57.619 | 152.550 | 325.586 | 373.388 | 575 % | 789 % |
| pyfinite | 1500 | 1 | 3.698 | 36.387 | 3.266 | 55.589 | 10 % | 138 % |
| pyfinite | 1500 | 2 | 3.303 | 51.182 | 2.132 | 6.225 | 8.1 % | 86 % |
| pyfinite | 1500 | 4 | 3.535 | 31.633 | 3.418 | 13.462 | 10 % | 68 % |
| pyfinite | 6000 | 1 | 29.983 | 78.352 | 29.502 | 92.778 | 89 % | 257 % |
| pyfinite | 6000 | 2 | 45.065 | 105.716 | 23.128 | 75.921 | 102 % | 272 % |
| pyfinite | 6000 | 4 | 50.435 | 103.085 | 28.101 | 78.279 | 118 % | 272 % |
| pyfinite | 25000 | 1 | 115.695 | 176.118 | 108.165 | 258.802 | 336 % | 652 % |
| pyfinite | 25000 | 2 | 173.730 | 187.586 | 93.051 | 152.126 | 400 % | 509 % |
| pyfinite | 25000 | 4 | 125.701 | 187.234 | 120.239 | 150.104 | 369 % | 506 % |

galois was tried on four 1500-byte frames at `m = 4`. After a 10 s import and setup, encoding took 0.4-0.9 ms once compiled, but each decode took 12-22 s, so its full table and pattern test were not run. pyeclib has no macOS wheel and was not run: its speed and recovery are not checked.

### Why this library

`reed-solomon-leopard==0.2.1` was chosen because:

- The guarantee comes from the code itself. Any `k` shards are enough for every supported `k` and `m`, so changing them later cannot quietly bring in loss patterns that do not decode.
- It adds nothing to a shard except padding. A frame grows by at most 15 bytes at `k = 8` before parity.
- It has a wheel for exactly this runtime, so the image needs no compiler.
- It is two calls with bytes in and bytes out, and it raises `ValueError` for too few shards or a wrong shard length.

**Speed did not decide it.** The four fast codecs all stayed below 1.4 % of the frame interval at the median and below 10 % at p95, even under heavy load. The chosen package had the slowest median decode in every row except 25000 bytes at `m = 4`, where the numpy version was slower.

Its weak point is upkeep: one contributor, no release in two years, and no wheel for a Python newer than 3.12. It is compiled against pyo3 0.20.3, for which [osv.dev](https://osv.dev/) lists three issues (GHSA-36hh-v3qg-5jq4, GHSA-chgr-c6px-7xpp, GHSA-pph8-gcv7-4qj5). The functions they name (`nth` and `nth_back` on list and tuple iterators, `PyCFunction::new_closure`, `PyString::from_object`) are not called in the binding's [single source file](https://github.com/AndersTrier/reed-solomon-leopard/blob/main/src/lib.rs); whether pyo3 reaches them internally was not checked.

**The fallback** is a short GF(256) codec of our own with a Cauchy matrix. The pure-Python version multiplies a shard with `bytes.translate` and adds shards by XOR of large integers. It passed the same checks and was faster than numpy. Use it if the wheel fails in the image, if the image moves past Python 3.12, or if an advisory does reach the binding. The interface stays the same, but the parity bytes differ, so both ends must switch together.

Rejected, beyond the reasons in the table:

- **raptorq** is the best maintained, was fast, and has the simplest licence. It meets the requirement only at the present `k`: one more data shard and some loss patterns stop decoding. It also reports bad input as a Rust panic. A 2-byte packet and an empty frame both raised `PanicException`, which derives from `BaseException`, so `except Exception` does not catch it.
- **pyeclib** is well maintained and permissively licensed, but its [80-byte header](https://github.com/openstack/liberasurecode/blob/master/include/erasurecode/erasurecode.h) goes on every shard. At 150 kbit/s an average frame is 1250 bytes, and 12 headers add 960. Its `isa_l_rs_vand` backend is also not MDS for every size, though the [ISA-L notes](https://github.com/intel/isa-l/blob/master/include/erasure_code.h) cover `k = 8` with up to 4 parity shards.
- **reedsolo, pyfinite and galois** use a large part of the frame interval, or several intervals, for a single frame.
