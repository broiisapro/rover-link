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

**Status:** the first phase is built and tested; it is everything described here
up to the [roadmap](#roadmap), which lists phases 2 to 4. Its measurements are
not published yet, so this page makes no claim about how much Rover Link helps.

*Recording of the demo: pending. Results plot: pending, together with the
[results](#results).*

## Run it in 5 commands

Docker Desktop with at least 8 GB and 6 CPUs for the VM, `uv` (Homebrew) and
about 10 GB of free disk. No API keys, no paid services, no hardware.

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
uv run rover-link analyze results/quick
uv run rover-link gate results/quick --gates configs/gates/phase1.yaml
```

`make sweep-full` runs the matrix meant for publication
(`configs/sweeps/full.yaml`: 17 conditions × both profiles × three repetitions of
60 s, 102 cells and more than two hours, resumable where it stopped). Run sweeps
on an otherwise idle machine: a busy one distorts the timing. `make test-host` runs the harness unit tests, including the named
classic-bug tests; `make test-ros` builds and tests the ROS packages in the
image; `make test-integration` runs the Docker-backed checks, including the
bypass check that proves no traffic escapes the impaired network.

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
per-epic documents in `docs/` record what each part measured.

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
  never silently improve latency. Below 5 % delivery the latency cells are NaN
  and the gates fail.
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
  average exceeds 8 while it runs, and a published set refuses contended rows.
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

## What's simulated

All of it, deliberately, so the whole experiment is reproducible on one machine:

| Piece | How it is emulated |
|---|---|
| Rover | differential-drive kinematics at 50 Hz driven by a seeded teleop profile; no physics engine and no vehicle |
| Radio link | Linux `tc netem` on the Docker network between the containers: delay, jitter, Bernoulli or Gilbert–Elliott loss and rate caps, independently per direction |
| RSSI | a log-distance path-loss model with seeded log-normal noise, computed from the simulated rover's distance to base, labelled `rssi_source="simulated"` |
| Camera | a GStreamer test pattern encoded to H.264 (or H.265) in-process; no camera hardware |
| Traffic | the driving profile, science payloads and noise are seeded and synthetic |

There is no rover, radio or camera hardware, and nothing here is a field or
on-vehicle test. Every number this project produces is an emulated result from
the Docker stack on one laptop.

## Roadmap

- **Phase 2 — dual radio and resilience.** Two emulated radios: a 250 kbit/s
  control radio and a 10 Mbit/s video radio, with class-to-radio mapping,
  failover to a thumbnail video mode when the video radio drops, forward error
  correction for video, a Lichtblick dashboard and a weekly regression workflow
  on GitHub-hosted runners.
- **Phase 3 — autonomy handoff.** Nav2 on the simulated rover, a link-state
  machine that hands control to autonomy when the link drops and requires an
  explicit operator resume, and breadcrumb return-to-link behaviour.
- **Phase 4 — trace-driven realism.** Replay of public LTE traces plus channel
  models (path loss, shadowing, fading, Gilbert–Elliott), mobility scenarios,
  and a published comparison of static sweeps against trace-driven runs.

Every phase keeps the same discipline: declarative gates, a published results
set with no contended rows, and plots that compare against the stock
configuration.

## License

Apache-2.0; see [LICENSE](LICENSE).
