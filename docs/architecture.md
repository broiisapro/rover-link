# Rover Link — architecture

## Overview

Rover Link is a ROS 2 Jazzy communications layer for a planetary-style rover on a lossy radio link, plus a host-side fault-injection harness that measures it. Everything runs on one machine: two Docker containers (`rover`, `base`) built from one `linux/arm64` image, joined only by an emulated radio network that Linux `tc netem` impairs. All data is synthetic and every result is emulated: there is no rover, radio or camera hardware.

## Topology

- `rover` is attached only to `radio` (`internal: true`). `base` is attached to `radio` and `ground` (a normal bridge that can reach the host via `host.docker.internal`, used only for the Rerun viewer stream).
- Each container runs one Zenoh router (`rmw_zenohd`). ROS nodes run in Zenoh `client` mode connected only to `tcp/127.0.0.1:7447`. Multicast and gossip scouting are disabled. The base router connects to the rover router by compose DNS name (`rover`), so the router-to-router link is the only path across the radio.
- The host harness controls containers only through `docker compose` and `docker compose exec`. No control traffic crosses the radio.
- Both containers have `NET_ADMIN` so the harness can apply `tc netem` to each container's radio interface (found with `ip -o route get <peer-ip>`, never assumed to be `eth0`).
- Config files are bind-mounted read-only from `configs/`; run outputs are bind-mounted read-write from `runs/`.
- `/opt/rl/ready.sh` reports READY once every topic of its side has delivered a message (video as whole frames or as shards) and, on a profile whose routers also use UDP, the router has logged that link. Without the second check a stack whose traffic all goes over TCP looks ready and gets measured as a normal one.
- Compose is always invoked from the repo root as `docker compose --project-directory . -f docker/compose.yaml <cmd>`, so the root `.env` sets `COMPOSE_PROJECT_NAME` and relative paths resolve against the repo root. Overlays given with `--compose FILE` add one more `-f` each, after the base file and in the order given. Each checkout uses its own project name, so several stacks can run side by side.

## Settings for one run

Every node reads its own `config/params.yaml`. To change settings for one run without editing those files, put a ROS 2 parameters file in the run folder and set `RL_PARAMS_OVERRIDE` to its path inside the containers. Both launch files load it after each node's own file, so what it sets wins and every other setting keeps its value.

```yaml
# runs/key7/params_override.yaml
encoder_node:
  ros__parameters:
    key_int_max: 7
```

```bash
RL_RUN_DIR=/runs/key7 RL_PARAMS_OVERRIDE=/runs/key7/params_override.yaml uv run rover-link up
docker compose --project-directory . -f docker/compose.yaml exec rover ros2 param get /encoder_node key_int_max
```

- Sections are keyed by node name as the launch files give it: `encoder_node`, `governor_node`, `heartbeat_node`, `link_monitor_rover`, `link_monitor_base` and so on. Both containers load the same file, and each node takes only its own section.
- Unset or empty means no change. If the variable is set and the file is missing, has an empty section or names a node that does not exist, the launch fails and the containers stop, so a run cannot be recorded with the defaults by mistake.
- `side` is refused: the launch files fix it for each link monitor.
- ROS ignores a setting its node doesn't declare. Check a new one once with `ros2 param get`, as above.

## Traffic classes

| Class | Topics | Tuned ROS QoS | Zenoh priority | Congestion control | Link (tuned) |
|---|---|---|---|---|---|
| estop | `/rl/estop/cmd` | reliable, keep_last 1, transient_local | real_time | block | TCP (`rel=1`) |
| estop | `/rl/estop/heartbeat` | best_effort, keep_last 1 | real_time | block | UDP (`rel=0`) |
| teleop | `/rl/teleop/cmd` | best_effort, keep_last 1 | interactive_high | drop | UDP |
| telemetry | `/rl/rover/state` | best_effort, keep_last 1 | data_high | drop | UDP |
| science | `/rl/science/sample` | reliable, keep_last 10 | data | block | TCP |
| video_thumb | `/rl/video/thumb_stream` | best_effort, keep_last 1 | data | drop | UDP |
| video | `/rl/video/frames`, `/rl/video/shard` | best_effort, keep_last 2 | data_low | drop | UDP |
| link | probes, echoes, quality, receiver reports, radio health, video mode, local control topics | best_effort, keep_last 5 | interactive_low | drop | UDP |

Baseline: every class except `video_thumb` (the same in every profile) reliable, keep_last 10, no priority overrides, stock rmw_zenoh router/session configs except the connect endpoint (TCP only), fixed 2000 kbit/s video, no budget, no ABR.

One source of truth: `configs/profiles/<profile>/qos_profiles.yaml`. The ROS fields feed `rover_link_common.qos.profile_for(cls, profile)`, the only place a `QoSProfile` is constructed. The Zenoh fields are rendered into `zenoh_session.json5` `qos/publication` entries by `make configs`.

The e-stop state travels twice. `/rl/estop/cmd` is reliable, so on the tuned profile it uses the TCP link, and at high loss that link can stall for many seconds. Heartbeats use UDP and keep arriving meanwhile, so the 500 ms watchdog does not engage either. `Heartbeat` therefore has a field for the same state, `estop_engaged`. The reliable topic stays: it reaches a rover that connects late, and it carries the clear. Until the base sets the field and the rover acts on it, only the reliable topic stops the rover.

### Topics for two radios, thumbnails and error correction

These are defined but nothing publishes them yet.

| Topic | Message | Class | From → to |
|---|---|---|---|
| `/rl/video/shard` | `VideoShard`: one data or parity piece of a frame | video | rover → base |
| `/rl/video/thumb_stream` | `VideoFrame`: the small stream sent while the video radio is down | video_thumb | rover → base |
| `/rl/link/radio_health` | `RadioHealth`: up or down, loss, round trip and rate of one radio | link | rover → rover, base |
| `/rl/video/mode` | `VideoMode`: `full` or `thumbnail`, and why | link | rover → rover, base |
| `/rl/link/probe_radio900`, `/rl/link/probe_radio24` | `LinkProbe` | link | rover ↔ base |

- `/rl/video/thumb_stream` is not `/rl/video/thumb`, which carries decoded pictures from the base receiver to the dashboard.
- The rover sends a radio probe with `origin` `rover`; the base answers on the same topic with `origin` `base`, so the answer crosses the radio under test too. Each side answers only the other side's probes.
- `/rl/video/shard` needs a longer queue than the 2 messages of its class, because all pieces of a frame arrive close together. `rover_video/shard_qos.py` sets it once error correction is in.
- With error correction on, no `VideoFrame` is sent. `VideoShard` therefore carries the encoder's target too (`bitrate_kbps`), and `ReceiverReport` has `packet_loss_pct`: the loss before any repair, NaN when it is unknown or whole frames are sent. `frame_loss_pct` counts what is still missing after the repair.
- `configs/topics.yaml` has two optional fields. `radio` (`radio900` or `radio24`) pins a topic to one radio on a two-radio profile, whatever its class says; single-radio profiles ignore it. `wait_ready: false` marks a topic a healthy stack may stay silent on, so `ready.sh` does not wait for it; every topic in this table has it, and so does `/rl/video/keyframe_request`.
- `schemas.py` lists the logs every cell has in `STREAMS`, and those a cell has only when the feature that writes them ran in `OPTIONAL_STREAMS`: `radio_health.jsonl` and `video_mode.jsonl`. `video_tx` and `video_rx` records may carry `stream` (`full`, the default, or `thumbnail`) and error-correction counts; `condition.json` may carry `variant`, `params_override`, `networks` and `events`.

### Topics for handing over to autonomy

Defined like the topics above, with nothing publishing them yet and `wait_ready: false`.

| Topic | Message | Class | From → to |
|---|---|---|---|
| `/rl/autonomy/resume` | `ResumeTeleop`: the operator takes control back | estop | base → rover |
| `/rl/autonomy/mode` | `LinkMode`: `TELEOP`, `LINK_DEGRADED`, `AUTONOMY_HOLD` or `AUTONOMY_RETURN`, why, and where the rover is heading | telemetry | rover → rover, base |
| `/rl/autonomy/breadcrumbs` | `Breadcrumb`: a place where the link was good | telemetry | rover → base |

- `/rl/autonomy/resume` is reliable like the rest of its class but not latched. A latched resume would reach a node that starts or reconnects later and hand control back without a new decision.
- The telemetry class is best effort and keeps only the newest message, so a single `LinkMode` can be lost. Its publisher has to repeat the current mode.
- Their logs are `mode_events.jsonl` and `breadcrumbs.jsonl`, both in `OPTIONAL_STREAMS`.

## Zenoh version

The image installs exactly rmw_zenoh 0.2.13 (Zenoh 1.10.1), and `configs/profiles/baseline/zenoh_*.json5` are that version's stock files, byte for byte. A test in the image compares them with the files the package installed. The tuned files are the same stock files with the changes marked `Tuned:`.

The measurements from October 2026 used rmw_zenoh 0.2.11 (Zenoh 1.8.0). Do not compare them with numbers from a newer image.

The ROS repository keeps only the newest version of a package. When it moves past 0.2.13 the image build fails instead of quietly installing something else. Then either install the pinned version from a dated copy on `snapshots.ros.org` that has it, or move on purpose: change the version in `docker/apt-packages.txt`, copy the new stock files to the baseline, carry the tuned changes over, and measure both profiles again.

## Zenoh configuration facts (checked against the rmw_zenoh 0.2.13 default configs)

- Per-key overrides live under `qos.publication[]` with `key_exprs: [...]` and `config: {congestion_control, priority, express, reliability, allowed_destination}`. They apply to publications made by the session that loads the config, so they belong in the **session** config used by the nodes.
- rmw_zenoh key expressions have the form `<domain_id>/<topic>/<type>/<type_hash>`, so a class is matched with `*/rl/<topic>/**`.
- Endpoint metadata: `?prio=<a>-<b>;rel=<0|1>` (priority range by number: 1 real_time, 2 interactive_high, 3 interactive_low, 4 data_high, 5 data, 6 data_low, 7 background). Socket options use `#so_sndbuf=<n>;so_rcvbuf=<n>`.
- `transport/unicast/max_links` defaults to 1 and must be raised for a TCP + UDP pair of links.
- `transport/unicast/lowlatency` must stay `false`: it is incompatible with `transport/unicast/qos`.
- Config files are selected with `ZENOH_ROUTER_CONFIG_URI` / `ZENOH_SESSION_CONFIG_URI`; individual keys can be overridden with `ZENOH_CONFIG_OVERRIDE="a/b=v;c/d=v"`.

## Live dashboard in a browser

`docker/compose.foxglove.yaml` adds a Foxglove bridge next to `base`, for the hosted [Lichtblick](https://lichtblick-suite.github.io/lichtblick) web app:

```bash
uv run rover-link up --profile tuned --compose docker/compose.foxglove.yaml
```

In Lichtblick, open a Foxglove WebSocket connection to `ws://localhost:8765` and import `dashboards/lichtblick-layout.json`. Its panels follow the Rerun dashboard, with two differences: message rates are listed per topic instead of plotted per class, and breadcrumbs and the drive goal are not drawn.

- It is an overlay, because two stacks cannot share the port and the bridge would add load to measurements. `RL_FOXGLOVE_PORT` picks another port.
- The port is open on this computer only (`127.0.0.1`).
- The bridge can only read. Its default would also let a page in the browser publish, teleop and the emergency stop included.
- It offers only topics that `base` receives or sends anyway, because any other one would be pulled across the radio.

## Units and clocks

- Every rate in the codebase is in kilobits per second. Variables suffixed `_kbps` mean kilobits per second. `tc` is always given `kbit`; `tc`'s `kbps` means kilobytes per second and is never emitted. The x264enc/x265enc `bitrate` property is kbit/s.
- Every measurement timestamp is wall-clock `time.time_ns()`, never ROS time and never `use_sim_time`. Both containers share the Docker VM kernel clock, so one-way latency `t_recv_ns − t_sent_ns` is valid in this emulation.
- Impairments apply per direction: "delay 100 ms, loss 20%" means 100 ms and 20% independently on each direction, so probe RTT ≈ 200 ms.

## Measurement windows

Only messages with `t_sent_ns ∈ [t_start + warmup, t_end]` count. Messages sent near the end still count as delivered if they arrive before collection (grace `2 s + 2×delay`). Delivery is unique-seq based. Latency percentiles use delivered samples only (`numpy.percentile(..., method="linear")`); delivery below 0.05 makes latency cells NaN, and gates treat NaN as FAIL. A video frame is displayable only if it decoded and no frame gap has occurred since the last keyframe; a stall is a gap between displayable frames above 200 ms (3 × 1/15 s).

## Impairment backends

`impair/base.py` defines the `ImpairBackend` protocol (`probe`, `apply`, `clear`). `netem` applies `tc qdisc replace ... root netem` inside each container and reads back `tc -j qdisc show`; a readback mismatch is an error. There is no other backend: if the kernel has no `sch_netem`, `rover-link probe` prints `netem: unavailable` and exits 2, and no impaired condition can be measured. netem's randomness cannot be seeded, so published sweeps use three repetitions.

Kickoff probe result (2026-10-17, Apple M5, Docker Desktop, kernel 6.12.76-linuxkit): netem is available with `NET_ADMIN`. A 100 ms egress delay raised ping RTT from about 0.5 ms to about 104 ms, and Gilbert–Elliott loss and normal-distribution jitter were accepted. `tc -j qdisc show` reports delay and jitter in seconds, rate in bytes per second and loss as a fraction, so readback comparisons convert units.

## Repository layout

See `README.md` for usage. Top level: `docker/` (image, compose, entrypoint), `configs/` (topics, profiles, sweeps, gates), `ros_ws/src/` (ROS packages), `harness/` (host Python package `rover_link_harness` and its tests), `tests/integration/` (Docker-backed tests), `results/published/` (committed results).

