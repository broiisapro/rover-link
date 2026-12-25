# Rover Link

**Rover Link** keeps a rover drivable when its radio link is bad. It is a ROS 2
Jazzy communications layer built on Zenoh (`rmw_zenoh`). It splits rover traffic
into classes — e-stop and teleop first, then telemetry, science data and video —
gives each class its own QoS, priority, transport and bandwidth budget, and
adapts the H.264 video bitrate to the measured link instead of letting it stall.
A fault-injection harness built on Linux `tc netem` sweeps packet loss from
0–40 %, latency from 50–500 ms and bandwidth caps, and measures what an operator
actually feels: teleop latency percentiles, telemetry delivery and video stall
rate, for the stock configuration and for Rover Link.

Everything runs on one laptop in two Docker containers, with no rover or radio
hardware: the link is emulated. It was built around a university rover team's
communications needs, and every design choice answers the question that team
asks: which settings keep the operator in control while the link degrades?

**Status:** the first phase, the link over one radio, is built and tested.
Phases 2 to 4 are built too and described under [later phases](#later-phases).
No measurements are published yet, for any phase, so this page makes no claim
about how much Rover Link helps.

*Recording of the demo: pending. Results plot: pending, together with the
[results](#results).*

## Run it in 5 commands

An ARM machine such as a Mac with Apple silicon (the image is built for
`linux/arm64` only), Docker Desktop with at least 8 GB and 6 CPUs for the VM,
`uv` (Homebrew) and about 10 GB of free disk. No API keys, no paid services, no
rover hardware.

```bash
# 1. clone and enter the repository
git clone https://github.com/broiisapro/rover-link.git && cd rover-link

# 2. host dependencies
uv sync --frozen

# 3. the arm64 image (a few minutes the first time)
make image

# 4. play the 60 s demo storyline and save the dashboard recording
uv run rover-link demo --duration 60 --rrd results/demo.rrd

# 5. check that the recording contains every dashboard entity
uv run rover-link rrd-check results/demo.rrd
```

There is nothing to configure: these commands work without a `.env` file, and no
secrets are involved. To change a default, start from `.env.example`.

Command 4 prints each phase as it starts — clean link, 20 % loss at 100 ms, a
500 kbit/s cap with 5 % loss, recovery — and writes a Rerun recording that
command 5 verifies. To watch the same storyline live instead, run `make viewer`
in one terminal and `make demo-live` in another; the viewer streams from the
base container while the recording is written at the same time.

### Measure it

```bash
uv run rover-link probe              # is kernel netem available in this Docker VM?
make sweep-quick                     # 6 conditions x 2 profiles x 30 s, about 12 minutes
uv run rover-link bypass-check --out results/quick/bypass.json   # the failsafe gate reads this
uv run rover-link analyze results/quick
uv run rover-link gate results/quick --gates configs/gates/phase1.yaml
```

`make sweep-full` runs the matrix meant for publication
(`configs/sweeps/full.yaml`: 17 conditions × both profiles × three repetitions of
60 s, 102 cells and more than two hours, resumable where it stopped). Run sweeps
on an otherwise idle machine: a busy one distorts the timing. With
`RL_WAIT_QUIET=5` in front, a sweep waits before each cell until the load average
is below 5; after half an hour it runs the cell anyway.

`make test-host` runs the harness unit tests, including the named classic-bug
tests; `make test-ros` builds and tests the ROS packages in the image;
`make test-integration` runs the Docker-backed checks on the image from
`make image`, including the bypass check that proves no traffic escapes the
impaired network.

## Architecture

```mermaid
flowchart LR
    subgraph rover["rover container (linux/arm64)"]
        RN["ROS 2 nodes<br/>sim · teleop rx · heartbeat<br/>science · video encoder · link monitor"]
        RR["rmw_zenohd router :7447"]
        RN -->|"client mode, tcp/127.0.0.1:7447"| RR
    end
    subgraph base["base container (same image)"]
        BN["ROS 2 nodes<br/>teleop driver · heartbeat tx<br/>video receiver · dashboard · link monitor"]
        BR["rmw_zenohd router :7447"]
        BN -->|"client mode, tcp/127.0.0.1:7447"| BR
    end
    RR <-->|"radio network (internal)<br/>tc netem: delay, loss, rate"| BR
    BR -->|"ground network<br/>viewer stream only"| HOST["host: Rerun viewer<br/>rover-link CLI"]
```

Two containers from one image. `rover` is attached only to the `radio` network
(`internal: true`); `base` joins `radio` and `ground`. Each side runs one Zenoh
router, every ROS node is a Zenoh client of its local router, and multicast and
gossip scouting are disabled. The base router connects to the rover router by
compose DNS name, so the router-to-router link is the only path across the radio
— which is exactly where `tc netem` shapes traffic. The host harness talks to the
containers only through `docker compose` and `docker compose exec`, never over
the network, and the bypass check fails if anything finds another way across.

The two profiles are a controlled comparison. `baseline` is the stock
`rmw_zenoh` configuration: every class reliable with depth 10, no priority
overrides, a fixed 2000 kbit/s video bitrate, and no bandwidth budget. `tuned`
is Rover Link: per-class QoS, priority scheduling on the wire, separate TCP and
UDP links for reliable and best-effort classes, a bandwidth budget with a
priority-ordered allocator, and an adaptive bitrate controller driven by receiver
reports.

| Class | Topics | ROS QoS (tuned) | Zenoh priority | Congestion control | Transport (tuned) |
|---|---|---|---|---|---|
| e-stop | `/rl/estop/cmd`, `/rl/estop/heartbeat` | reliable transient_local; best_effort | `real_time` | block | TCP `rel=1`; UDP `rel=0` |
| teleop | `/rl/teleop/cmd` | best_effort, depth 1 | `interactive_high` | drop | UDP |
| telemetry | `/rl/rover/state` | best_effort, depth 1 | `data_high` | drop | UDP |
| science | `/rl/science/sample` | reliable, depth 10 | `data` | block | TCP |
| video | `/rl/video/frames` | best_effort, depth 2 | `data_low` | drop | UDP |
| link | probes, echoes, quality, receiver reports, budget | best_effort, depth 5 | `interactive_low` | drop | UDP |

The QoS matrix is one file (`configs/profiles/<profile>/qos_profiles.yaml`) and
one accessor; the Zenoh priorities are rendered from the same file into the
session config. A unit test refuses any publisher/subscriber pair that ROS 2
would silently drop. `docs/architecture.md` has the detailed notes and the
per-epic documents in `docs/` record how each part was built. The numbers in them
come from checks during development; they are not published results.

## How it's measured

One cell is one (condition, profile, repetition). A cell starts a fresh stack,
records MCAP bags on both sides, applies the impairment, waits a 5 s warm-up,
measures for 30 or 60 s, then waits a grace period of `2 s + 2 × delay` before
collecting. Only messages sent inside `[start + warm-up, end]` count, and
messages still in flight at teardown are never counted as lost.

- **Teleop latency** is `t_recv_ns − t_sent_ns` on delivered commands. Every
  timestamp is wall-clock `time.time_ns()` in both containers, never ROS time
  and never `use_sim_time`. p50/p95 use `numpy.percentile(..., method="linear")`
  over delivered samples only, and delivery is reported separately, so loss can
  never silently improve latency. Below 5 % delivery the latency cells are NaN.
  A gate fails when the profile it judges has a NaN. When only the profile it is
  compared with has one, because less than 5 % arrived there, that profile counts
  as the worse one, and the gate line says so.
- **Delivery** is the fraction of unique sequence numbers sent in the window
  that arrived at the other side; duplicates and unknown sequences are ignored.
  Telemetry delivery at 20 % per-direction loss has an ideal of about 80 % for a
  single best-effort hop, which is why the gate sits at 75 %.
- **Video stall** counts only *displayable* frames as progress. A frame is
  displayable if it decoded without error and no frame gap has occurred since
  the last keyframe, so concealed or corrupt frames never end a stall. A stall
  is a gap between displayable frames above 200 ms (3 × the 1/15 s frame
  interval), and `video_stall_pct` is the stalled time above one frame interval
  divided by the measured duration.
- **Failsafe** engages when no heartbeat has arrived for 500 ms. The bypass
  check blacks out both directions for 5 s and measures the time to
  `failsafe_engaged`, the time to re-arm after the link returns, and that zero
  commands sent during the blackout reached the rover.
- **Units and clocks.** Every rate in the codebase and in this README is
  kilobits per second. `tc` is always given `kbit`, because `tc`'s `kbps` means
  kilobytes per second. Impairments apply per direction: "100 ms delay, 20 %
  loss" means 100 ms and 20 % independently on each side, so a probe round trip
  is about 200 ms.
- **netem caveats.** netem's randomness cannot be seeded, so the full sweep
  repeats every cell three times and reports medians; the plots draw the min–max
  range over repetitions. A cell is marked `contended` when the host load
  average exceeds 8 while it runs or could not be read, and a published set
  refuses contended rows.
  The Docker VM's kernel must have `sch_netem`, which Docker Desktop's does;
  `rover-link probe` checks it, and there is no fallback without it.

Nine declarative gates turn these definitions into a pass/fail line: clean-link
teleop latency, RTT against the configured delay, teleop p95 under 20 % loss,
telemetry delivery, video stalls under a bandwidth cap, science integrity and
delivery, readback of every applied impairment, a readable bag per cell, and the
failsafe timing. `uv run rover-link gate <dir> --gates configs/gates/phase1.yaml`
prints one line per gate and exits non-zero if any of them fail.

## Results

<!-- results:begin -->
TBD — nothing has been published yet. This block will be generated from
`results/published/` by
`uv run python -m rover_link_harness.publish readme results/published README.md`,
never typed by hand.
<!-- results:end -->

The published set will come from the full sweep on an idle machine. It will hold
the complete table, the measurement context of every row, and three plots: teleop
p95 against loss, video stall against the rate cap, and telemetry delivery
against loss.

## Later phases

Each part below has a sweep or a scenario of its own. The commands need the image
from `make image` and, like every measurement, an otherwise idle machine. Numbers
will appear here and on the demo page only once a results set is published.

### Dual radio and failover

Two emulated radios instead of one: `radio900`, slow and far-reaching, for
control, and `radio24`, fast, for science and video. The profile `tuned-dual`
gives every class its radio through its Zenoh priority. The rover probes both
radios all the time. When the answers over `radio24` stop, the bandwidth governor
replaces the video by small pictures on `radio900`, and full video returns once
`radio24` has worked again without a break. Losing the video radio should
therefore not cost the operator control. The sweep cuts `radio24` in the middle
of every run.

```bash
uv run rover-link sweep configs/sweeps/failover.yaml --out results/failover --reps 3
uv run rover-link analyze results/failover
uv run rover-link gate results/failover --gates configs/gates/phase2_failover.yaml
```

The targets are small pictures within 2 s of the outage and full video within 3 s
of its end. **Not measured yet.**

### Video error correction

A video frame usually needs several packets, and losing one of them costs the
whole frame. With error correction the encoder node splits each frame into data
pieces, adds parity pieces and sends every piece as its own message. The base can
rebuild a frame that lost some pieces, up to the number of parity pieces. How
much parity is added follows the measured loss. It is paid for out of the video's
own bitrate, so the picture gets coarser. That is why error correction is off by
default (`fec_enabled`) and has to earn its place in a comparison.

```bash
uv run rover-link sweep configs/sweeps/fec.yaml --out results/fec --reps 3
uv run rover-link analyze results/fec
uv run rover-link gate results/fec --gates configs/gates/phase2_fec.yaml
```

The gates compare `tuned:fec_on` with `tuned:fec_off`. No gate judges the other
three variants: `tuned:fec_small` also sends a smaller picture, and
`tuned:aware_off` and `tuned:fec_aware` are the same pair with a governor that
tells steady loss from congestion. The target is fewer video stalls with error
correction than without it at 10 % loss. **Not measured yet.**

### Autonomy handoff

When the link stays dead, the simulated rover drives itself back to where it last
worked. While the link is good, the rover drops breadcrumbs: positions with a
strong signal and little loss. When the link is lost, a state machine on the rover
takes over from the operator and sends Nav2 to the newest breadcrumb. There the
rover holds, and it stays under autonomy even when the link is back, until the
operator explicitly resumes. The scenario plays all of it: out of range, blackout,
return, resume.

```bash
make image-nav   # the main image plus Nav2
uv run rover-link scenario configs/scenarios/autonomy_handoff.yaml --out results/handoff
```

The target is to stand within 1.0 m of the breadcrumb in 60 s, counted from the
start of the blackout. **Not measured yet.**

### Realism

The first phase holds the link still while it measures; a real one changes all the
time. In this part it follows public LTE mobility traces, rescaled, and modelled
drives with path loss, shadowing, fading and terrain. A player on each side
changes the netem settings while the stack runs. The report then answers the
question: do fixed-condition netem sweeps predict behaviour on realistic
time-varying links? It predicts every ten seconds from the nearest condition of
the full sweep and gives the mean error (MAPE) per profile, with the plot
`plots/static_vs_trace.png`.

```bash
uv run rover-link traces fetch
uv run rover-link sweep configs/sweeps/realism.yaml --reps 3 --out results/realism
uv run rover-link report results/realism --compare results/full
uv run rover-link gate results/realism --gates configs/gates/phase4.yaml
```

`--compare` needs the analyzed full sweep (`make sweep-full`, then
`uv run rover-link analyze results/full`). **Not measured yet.**

The traces are recordings of public phone networks, not of a rover's radio:

- Darijo Raca, Jason J. Quinlan, Ahmed H. Zahran and Cormac J. Sreenan, "Beyond
  Throughput: a 4G LTE Dataset with Channel and Context Metrics", MMSys 2018,
  [doi:10.5281/zenodo.1219679](https://doi.org/10.5281/zenodo.1219679),
  [CC BY 4.0](https://creativecommons.org/licenses/by/4.0/). Six of its traces are
  in this repository.
- The cellular traces distributed with
  [Mahimahi](https://github.com/ravinet/mahimahi/tree/master/traces), whose README
  credits Keith Winstein, Anirudh Sivaraman and Hari Balakrishnan, "Stochastic
  Forecasts Achieve High Throughput and Low Delay over Cellular Networks", NSDI
  2013. Their licence is not confirmed, so `traces fetch` downloads them and none
  is in this repository.

Details are in [`configs/traces/ATTRIBUTION.md`](configs/traces/ATTRIBUTION.md).

## What's simulated

All of it, deliberately, so the whole experiment is reproducible on one machine:

| Piece | How it is emulated |
|---|---|
| Rover | differential-drive kinematics at 50 Hz driven by a seeded teleop profile; no physics engine and no vehicle |
| Radio link | Linux `tc netem` on the Docker network between the containers: delay, jitter, Bernoulli or Gilbert–Elliott loss and rate caps, independently per direction |
| Two radios | two Docker networks, each with its own `tc netem` settings: 250 kbit/s for control and 10 Mbit/s for science and video |
| Changing link | public LTE mobility traces, rescaled, and textbook channel models, replayed as a schedule of netem settings |
| RSSI | a log-distance path-loss model with seeded log-normal noise, computed from the simulated rover's distance to base, labelled `rssi_source="simulated"`; in the modelled drives it comes from the channel model, with correlated shadowing and fading, labelled `simulated:channel-model` |
| Camera | a GStreamer test pattern encoded to H.264 (or H.265) in-process; no camera hardware |
| Autonomy | Nav2 drives the same simulated rover through an empty world, with no map and no obstacle sensor |
| Traffic | the driving profile, science payloads and noise are seeded and synthetic |

There is no rover, radio or camera hardware, and nothing here is a field or
on-vehicle test. Every number this project produces is an emulated result from
the Docker stack on one laptop.

## Roadmap

The code of phases 2 to 4 is described under [later phases](#later-phases). What
is left is to measure on an idle machine and to publish:

- **Phase 1 — one radio.** The full sweep, for the [results](#results) above.
- **Phase 2 — dual radio and resilience.** The failover and error-correction
  sweeps; error correction stays off by default until then. A Lichtblick dashboard
  and a weekly regression run on GitHub-hosted runners belong to this phase too.
- **Phase 3 — autonomy handoff.** A run of the handoff scenario.
- **Phase 4 — trace-driven realism.** The sweep over traces and drives, and the
  comparison with the full sweep of phase 1.

Every phase keeps the same discipline: declarative gates, a published results
set with no contended rows, and plots that compare against the stock
configuration.

## License

Apache-2.0; see [LICENSE](LICENSE).
