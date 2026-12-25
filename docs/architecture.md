# Rover Link — architecture

## Overview

Rover Link is a ROS 2 Jazzy communications layer for a planetary-style rover on a lossy radio link, plus a host-side fault-injection harness that measures it. Everything runs on one machine: two Docker containers (`rover`, `base`) built from one `linux/arm64` image, joined only by an emulated radio network that Linux `tc netem` impairs. All data is synthetic and every result is emulated: there is no rover, radio or camera hardware.

## Topology

This is the setup with one radio. [Two radios](#two-radios) says what differs there.

- `rover` is attached only to `radio` (`internal: true`). `base` is attached to `radio` and `ground` (a normal bridge that can reach the host via `host.docker.internal`, used only for the Rerun viewer stream).
- Each container runs one Zenoh router (`rmw_zenohd`). ROS nodes run in Zenoh `client` mode connected only to `tcp/127.0.0.1:7447`. Multicast and gossip scouting are disabled. The base router connects to the rover router by compose DNS name (`rover`), so the router-to-router link is the only path across the radio.
- On both tuned profiles the start script starts a router again when it has lost track of the other side, which it recognises by a flood of routing errors in the router's log. The new router has a new ID. `zenoh_events.jsonl` has a `router_restarted` line for it. `baseline` stands for the stock settings and gets no such help.
- A router that ends without being asked is not started again. `zenoh_events.jsonl` then has a `router_exited` line with the exit code, and that side has no link for the rest of the run.
- After an outage, what travels over UDP flows again at once. TCP waits for its next retry, and it doubles the pause between retries while the link is down. So reliable topics can stay silent for about as long again as the outage lasted. This concerns science samples, a resume, and lifting an e-stop.
- **Known limit: a link that returns about a minute after it was lost.** Each router ends a session 60 s after it last heard the other side. When the link returned just as the first one did so, the rover's router stopped forwarding in 4 of 41 outages on GitHub's machines, and nothing arrived on either side. One recovered by itself after about a minute, two had not after more than three minutes. The cause is not known. In another test there, on the two-radio profile, one of four outages of 95 s ended with only part of the traffic back. The failsafe holds the rover in the meantime.
- The host harness controls containers only through `docker compose` and `docker compose exec`. No control traffic crosses the radio.
- Both containers have `NET_ADMIN` so the harness can apply `tc netem` to each container's radio interface (found with `ip -o route get <peer-ip>`, never assumed to be `eth0`).
- Config files are bind-mounted read-only from `configs/`; run outputs are bind-mounted read-write from `runs/`.
- `/opt/rl/ready.sh` reports READY once every topic of its side has delivered a message (video as whole frames or as shards) and, on a profile whose routers also use UDP, the router has logged that link. Without the second check a stack whose traffic all goes over TCP looks ready and gets measured as a normal one.
- Compose is always invoked from the repo root as `docker compose --project-directory . -f docker/compose.yaml <cmd>`, so the root `.env` sets `COMPOSE_PROJECT_NAME` and relative paths resolve against the repo root. Overlays given with `--compose FILE` add one more `-f` each, after the base file and in the order given. Each checkout uses its own project name, so several stacks can run side by side.

## Setups

Every setup is `docker/compose.yaml` plus at most a few overlays from the same folder. `rover-link up` takes them with `--compose FILE`.

### One radio

```mermaid
flowchart LR
  subgraph rover
    RN[nodes] --- RR[Zenoh router]
  end
  subgraph base
    BR[Zenoh router] --- BN[nodes]
  end
  RR ===|"radio: TCP and UDP (baseline: TCP only)"| BR
  BN -->|"ground: recording to the viewer"| H[host]
```

`rover-link up --profile tuned` or `--profile baseline`. The two routers are the only programs that talk across the radio.

### Two radios

```mermaid
flowchart LR
  subgraph rover
    RN[nodes] --- RR[Zenoh router]
  end
  subgraph base
    BR[Zenoh router] --- BN[nodes]
  end
  RR ===|"radio900: priorities 1 to 5"| BR
  RR ===|"radio24: priorities 6 and 7"| BR
```

`rover-link up --profile tuned-dual`, which adds `docker/compose.dual.yaml` by itself. radio900 stands for a slow long-range control radio, radio24 for a fast video radio.

- Zenoh picks the link by reliability and then by priority, so the priority of a class decides its radio. Each radio has a TCP and a UDP link; all four belong to one session.
- The network `radio` is replaced by `radio900` and `radio24`. Each side has one name per radio (`rover-radio900`, `base-radio24` and so on), and the interface that holds that address is the radio. The base router connects to those names, not to `rover`.
- **Known limit: the base looks for the radios only in the first 5 s after its router starts.** A radio that does not answer by then comes last in the list, and `docker compose logs` says so. If neither answers, the order stays as it is, with radio900 first, and the links keep names instead of addresses. Zenoh does not reopen such a link once it is lost. Compose starts both sides together, so this needs a rover that starts late.
- When radio24 dies, control goes on over radio900 without a gap. The governor switches video to small pictures, which travel over radio900.
- When radio900 dies, control moves to radio24 only after 50 to 65 s (seen in stack tests on GitHub's machines, not a benchmark). The rover stands still until then.

### Rover with Nav2

```mermaid
flowchart LR
  subgraph rover["rover (image rover-link:nav)"]
    MM[mode manager] -->|goal| NAV[Nav2]
    NAV -->|/cmd_vel_nav| SIM[simulator]
    MM -->|/rl/autonomy/mode| SIM
    RR[Zenoh router]
  end
  subgraph base["base (main image)"]
    BR[Zenoh router] --- BN[nodes]
  end
  RR ===|radio| BR
```

`make image-nav`, then `rover-link up --compose docker/compose.nav.yaml`. The overlay changes the rover's image and starts `rover_autonomy/launch/autonomy.launch.py` next to the rover's own nodes (`RL_EXTRA_LAUNCH`). If that launch file is missing, the rover can be driven by hand as without the overlay. If it ends while the rover is running, that holds only when the last mode was `TELEOP`. In any other mode the rover stands still and takes no driving commands, and a resume has no effect, because the node that would act on it is gone. Restart the stack then. `docs/epic-11-autonomy-handoff.md` says who drives when.

### Link conditions from a schedule

```mermaid
flowchart LR
  S[schedule.jsonl] --> IR[impair-rover]
  S --> IB[impair-base]
  subgraph rn["network of rover"]
    IR -->|tc| RQ[netem queue]
    RR[Zenoh router] --> RQ
  end
  subgraph bn["network of base"]
    IB -->|tc| BQ[netem queue]
    BR[Zenoh router] --> BQ
  end
  RQ ===|radio| BQ
```

`docker/compose.trace.yaml` starts one player beside each side, in that side's network. It needs `RL_SCHEDULE_DIR`, the folder with `schedule.jsonl`, outside `runs/` and `configs/`; without it Compose refuses every command, also `down`. Both players wait for the same start time. They change the link at the times in the schedule: ten times a second for the drive scenarios and the Mahimahi 4G traces, once a second for the Raca 4G traces. The nodes cannot read the schedule: it is mounted only into the players, and `configs/scenarios` is covered by an empty folder.

### Dashboard in a browser

`docker/compose.foxglove.yaml`, see [below](#live-dashboard-in-a-browser).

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
| estop | `/rl/estop/cmd` | reliable, keep_last 1, transient_local (`/rl/autonomy/resume`: volatile) | real_time | block | TCP (`rel=1`) |
| estop | `/rl/estop/heartbeat` | best_effort, keep_last 1 | real_time | block | UDP (`rel=0`) |
| teleop | `/rl/teleop/cmd` | best_effort, keep_last 1 | interactive_high | drop | UDP |
| telemetry | `/rl/rover/state`, `/rl/autonomy/mode`, `/rl/autonomy/breadcrumbs` | best_effort, keep_last 1 | data_high | drop | UDP |
| science | `/rl/science/sample` | reliable, keep_last 10 | data | block | TCP |
| video_thumb | `/rl/video/thumb_stream` | best_effort, keep_last 1 | data | drop | UDP |
| video | `/rl/video/frames`, `/rl/video/shard` | best_effort, keep_last 2 | data_low | drop | UDP |
| link | probes, echoes, quality, receiver reports, radio health, video mode, local control topics | best_effort, keep_last 5 | interactive_low | drop | UDP |

Baseline: every class except `video_thumb` (the same in every profile) reliable, keep_last 10, no priority overrides, stock rmw_zenoh router/session configs except the connect endpoint (TCP only), fixed 2000 kbit/s video, no budget, no ABR.

One source of truth: `configs/profiles/<profile>/qos_profiles.yaml`. The ROS fields feed `rover_link_common.qos.profile_for(cls, profile)`, the only place a `QoSProfile` is constructed. The Zenoh fields are rendered into `zenoh_session.json5` `qos/publication` entries by `make configs`.

The e-stop state travels twice. `/rl/estop/cmd` is reliable, so on the tuned profile it uses the TCP link, and at high loss that link can stall for many seconds. Heartbeats use UDP and keep arriving meanwhile, so the 500 ms watchdog does not engage either. `Heartbeat` therefore has a field for the same state, `estop_engaged`. The reliable topic stays: it reaches a rover that connects late, and it carries the clear.

### All topics

`configs/topics.yaml` is the source of this table. "Radio" is the one used on the two-radio profile; "–" marks a topic that stays on its own side.

| Topic | Message | Class | From → to | Radio | What |
|---|---|---|---|---|---|
| `/rl/estop/heartbeat` | `Heartbeat` | estop | base → rover | radio900 | the base is there, 10 Hz |
| `/rl/estop/cmd` | `EStop` | estop | base → rover | radio900 | the operator's e-stop, latched |
| `/rl/teleop/cmd` | `TeleopCommand` | teleop | base → rover | radio900 | driving command, 20 Hz |
| `/rl/rover/state` | `RoverState` | telemetry | rover → base, rover | radio900 | position, speed, battery, e-stop state |
| `/rl/science/sample` | `ScienceSample` | science | rover → base | radio24 | data that must arrive complete |
| `/rl/video/frames` | `VideoFrame` | video | rover → base | radio24 | one encoded frame |
| `/rl/video/receiver_report` | `ReceiverReport` | link | base → rover | radio900 | what arrives of the video |
| `/rl/video/stats` | `VideoStats` | link | base → base | – | displayable rate and stalls, for the dashboard |
| `/rl/video/bitrate_cmd` | `BitrateCommand` | link | rover → rover | – | target for the encoder |
| `/rl/video/thumb` | `Image` | link | base → base | – | decoded pictures, for the dashboard |
| `/rl/video/keyframe_request` | `KeyframeRequest` | link | base → rover | radio900 | the decoder needs a new start |
| `/rl/link/probe/rover` | `LinkProbe` | link | rover → base | radio900 | the rover asks |
| `/rl/link/probe/base` | `LinkProbe` | link | base → rover | radio900 | the base asks |
| `/rl/link/echo/rover` | `LinkProbe` | link | base → rover | radio900 | answer to the rover |
| `/rl/link/echo/base` | `LinkProbe` | link | rover → base | radio900 | answer to the base |
| `/rl/link/quality/rover` | `LinkQuality` | link | rover → rover, base | radio900 | loss, round trip and rate, seen by the rover |
| `/rl/link/quality/base` | `LinkQuality` | link | base → base | – | the same, seen by the base |
| `/rl/budget/allocation` | `BudgetAllocation` | link | rover → rover | – | what each class may send |
| `/rl/video/shard` | `VideoShard` | video | rover → base | radio24 | one data or parity piece of a frame, with error correction on |
| `/rl/video/thumb_stream` | `VideoFrame` | video_thumb | rover → base | radio900 | small pictures while the video radio is down |
| `/rl/link/radio_health` | `RadioHealth` | link | rover → rover, base | radio900 | state of one radio |
| `/rl/video/mode` | `VideoMode` | link | rover → rover, base | radio900 | `full` or `thumbnail`, and why |
| `/rl/link/probe_radio900` | `LinkProbe` | link | rover → base, rover | radio900 | question and answer on radio900 |
| `/rl/link/probe_radio24` | `LinkProbe` | link | rover → base, rover | radio24 | question and answer on radio24 |
| `/rl/autonomy/resume` | `ResumeTeleop` | estop | base → rover | radio900 | the operator takes control back |
| `/rl/autonomy/mode` | `LinkMode` | telemetry | rover → rover, base | radio900 | who drives, why, and where to |
| `/rl/autonomy/breadcrumbs` | `Breadcrumb` | telemetry | rover → base | radio900 | a place where the link was good |

- A stack counts as ready without the topics marked `wait_ready: false`, because a healthy stack may stay silent on them: the keyframe request and everything that belongs to error correction, two radios or autonomy.
- `radio:` in that file pins a topic to one radio, whatever its class says. Only the two radio probes use it.
- The base answers a radio probe on the topic it came on, with `origin` `base`. So the answer crosses the radio under test too, and each side ignores its own messages.
- With error correction on, no `VideoFrame` is sent. `VideoShard` therefore carries the encoder's target, and `ReceiverReport` has `packet_loss_pct`, the loss before any repair (NaN when it is unknown or whole frames are sent). `frame_loss_pct` counts what is still missing after the repair.
- `/rl/video/shard` needs a longer queue than its class has, because all pieces of a frame arrive close together. `rover_video/shard_qos.py` sets it.
- `/rl/autonomy/resume` is reliable but not latched. A latched one would reach a node that starts or reconnects later and hand control back without a new decision.
- `/rl/autonomy/mode` is best effort and keeps only the newest message, so its publisher repeats the current mode.

### All messages

In `ros_ws/src/rover_link_msgs/msg/`; the files describe every field.

| Message | Carries |
|---|---|
| `Heartbeat` | sequence number, send time, the base's e-stop state |
| `EStop` | engaged or not, reason, send time |
| `TeleopCommand` | sequence number, send time, speed forward and turning |
| `RoverState` | sequence number, send time, position, speeds, battery, e-stop state (armed, link loss, operator) |
| `ScienceSample` | sequence number, send time, CRC-32, payload |
| `VideoFrame` | frame number, capture and send time, keyframe or not, codec, target bitrate, data |
| `VideoShard` | frame number, which piece of how many, frame size, codec, target bitrate, data |
| `VideoMode` | `full` or `thumbnail`, reason |
| `VideoStats` | displayable frames a second, stalled or not, share of the last 10 s stalled |
| `ReceiverReport` | received rates, frame loss, packet loss before repair, longest gap |
| `KeyframeRequest` | last good frame, reason |
| `BitrateCommand` | target bitrate, reason |
| `BudgetAllocation` | estimated capacity, rate for each class |
| `LinkProbe` | who asked, sequence number, send time |
| `LinkQuality` | round trip, probe loss, received rate, signal strength and where it comes from |
| `RadioHealth` | one radio: up or down, loss, round trip, received rate, last answer |
| `LinkMode` | mode, reason, where the rover is heading |
| `ResumeTeleop` | time, name of the operator |
| `Breadcrumb` | time, position, signal strength, probe loss |

`schemas.py` in the harness describes the log of each stream: `STREAMS` for those every run has, `OPTIONAL_STREAMS` for those that exist only when the feature that writes them ran.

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

In Lichtblick, open a Foxglove WebSocket connection to `ws://localhost:8765` and import `dashboards/lichtblick-layout.json`. Its panels follow the Rerun dashboard, with these differences:

- Message rates are listed per topic instead of plotted per class.
- Breadcrumbs and the drive goal are not drawn.
- The received rate is everything the base receives, not only video.
- With error correction on, the encoder's target stays empty, because the panel reads it from `/rl/video/frames`.

About the bridge:

- It is an overlay, because two stacks cannot share the port and the bridge would add load to measurements. `RL_FOXGLOVE_PORT` picks another port.
- The port is open on this computer only (`127.0.0.1`).
- The bridge can only read. Its default would also let a page in the browser publish, teleop and the emergency stop included.
- It offers only topics that `base` receives or sends anyway, because any other one would be pulled across the radio.

## Units and clocks

- Every rate in the codebase is in kilobits per second. Variables suffixed `_kbps` mean kilobits per second. `tc` is always given `kbit`; `tc`'s `kbps` means kilobytes per second and is never emitted. The x264enc/x265enc `bitrate` property is kbit/s.
- Every measurement timestamp is wall-clock `time.time_ns()`, never ROS time and never `use_sim_time`. Both containers share the Docker VM kernel clock, so one-way latency `t_recv_ns − t_sent_ns` is valid in this emulation.
- Impairments apply per direction: "delay 100 ms, loss 20%" means 100 ms and 20% independently on each direction, so probe RTT ≈ 200 ms.

## Measurement windows

Only messages with `t_sent_ns ∈ [t_start + warmup, t_end]` count. Messages sent near the end still count as delivered if they arrive before collection (grace `2 s + 2×delay`). Delivery is unique-seq based. Latency percentiles use delivered samples only (`numpy.percentile(..., method="linear")`); delivery below 0.05 makes latency cells NaN, and gates treat NaN as FAIL. There is one exception: where a gate asks for a latency below the baseline's, a baseline that delivered less than 0.05 counts as worse than any number. The gate's line then shows that delivery. A video frame is displayable only if it decoded and no frame gap has occurred since the last keyframe; a stall is a gap between displayable frames above 200 ms (3 × 1/15 s).

## Impairment backends

`impair/base.py` defines the `ImpairBackend` protocol (`probe`, `apply`, `clear`). `netem` applies `tc qdisc replace ... root netem` inside each container and reads back `tc -j qdisc show`; a readback mismatch is an error. There is no other backend: if the kernel has no `sch_netem`, `rover-link probe` prints `netem: unavailable` and exits 2, and no impaired condition can be measured. netem's randomness cannot be seeded, so published sweeps use three repetitions.

Kickoff probe, done by hand, no file in the repository (2026-10-17, Apple M5, Docker Desktop, kernel 6.12.76-linuxkit): netem is available with `NET_ADMIN`. A 100 ms egress delay raised ping RTT from about 0.5 ms to about 104 ms, and Gilbert–Elliott loss and normal-distribution jitter were accepted. `tc -j qdisc show` reports delay and jitter in seconds, rate in bytes per second and loss as a fraction, so readback comparisons convert units.

## Checks on GitHub

- **Every pull request** (`ci.yml`): lint and host tests, the ROS tests in the image, and the integration tests with real containers, shared by three machines. The first machine also measures three conditions and applies the limits in `configs/gates/ci_smoke.yaml`. One job, `required`, passes only when all others did; a merge waits for it. A change to documents only skips the image and the containers.
- **Every week** (`regression.yml`): the quick sweep on both profiles, three times, with the limits in `configs/gates/regression_hosted.yaml`; and the tests that need the image with Nav2. It can also be started by hand for any branch.

These machines are shared with others. They show that the profiles still differ in the right direction, and their numbers are not results. `docs/epic-10-lichtblick-regression-ci.md` has the details.

## Repository layout

See `README.md` for usage. Top level: `docker/` (image, compose, entrypoint), `configs/` (topics, profiles, sweeps, gates), `ros_ws/src/` (ROS packages), `harness/` (host Python package `rover_link_harness` and its tests), `tests/integration/` (Docker-backed tests), `results/published/` (published results; it does not exist yet).

