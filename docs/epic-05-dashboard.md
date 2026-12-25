# Epic 05 — Dashboard

## Goal

Give the emulated link a live and recorded window: a base-side node that subscribes to the radio traffic and logs a fixed set of 12 entities to Rerun, a committed 2×3 layout, the `RL_RERUN_MODE` sink switch, and a recording check (`rover-link rrd-check`) that proves a `.rrd` contains every required entity.

## How it works

- **Subscription.** `rover_dashboard/dashboard_node.py` on base subscribes to every topic whose `sub` list contains base in `configs/topics.yaml` (nine today) using `profile_for(cls, profile, topic=name)` for QoS. Callbacks only push the message onto a bounded queue; a single worker thread does all Rerun I/O, so a slow sink never blocks the radio path. Overflow drops are counted and reported at shutdown.
- **The 12 entities.** `/rover/trajectory` (one `Points2D` point per `RoverState`) and `/rover/pose` (a heading `Arrows2D`); `/link/rtt_ms`, `/link/loss_pct`, `/link/rx_kbps`, `/link/rssi_dbm` as `<side>` child scalars from both `LinkQuality` topics; `/classes/rx_hz/<class>` (message counts over a trailing second, emitted at 1 Hz); `/video/bitrate/target_kbps` from `VideoFrame.bitrate_kbps` and `/video/bitrate/actual_kbps` from received frame bytes per second; `/video/decoded` (`sensor_msgs/Image` thumbnails decimated to 5 Hz); `/video/stall` (a `TextLog` that toggles `ok`/`stall` on change); and `/rover/estop_state` (a `TextLog` on change, ARMED/LINK_LOSS/OPERATOR). Everything lands on a wall-clock `wall` timeline.
- **Modes.** `RL_RERUN_MODE` selects `GrpcSink(RL_RERUN_URL)` (default `rerun+http://host.docker.internal:9876/proxy`), `FileSink(RL_RERUN_FILE)`, both, or `off`; with `save`/`both` and no `RL_RERUN_FILE`, the recording goes to `$RL_RUN_DIR/<side>/dashboard.rrd`, beside the other files of the run. Sweeps run with `off` unless their file says otherwise.
- **Layout.** `rover_dashboard/blueprint.py` defines the committed 2×3 grid: trajectory+pose, link scalars, class rates, video bitrate, decoded video, and stall+e-stop. It is passed as `default_blueprint`, so it applies to live viewers on connect and is stored inside every saved recording.
- **Open the live viewer.** Terminal 1: `make viewer` (the pinned `uv run rerun`, gRPC on port 9876). Terminal 2: `RL_RERUN_MODE=connect docker compose --project-directory . -f docker/compose.yaml up` for a plain run, or `make demo-live` for the scripted storyline. `RL_RERUN_MODE=both` streams and saves at once; only one live viewer can own port 9876 at a time.
- **Open a recording.** `uv run rerun results/demo.rrd` opens a saved file in the pinned viewer, or drag it into a running viewer. The viewer and the SDK must both be 0.39.0 (`test_rerun_versions_match` pins host and container together). For a viewer in a browser, the hosted viewer URL must name the same version: `https://app.rerun.io/version/0.39.0/?url=<rrd-url>` (used by the ship-time demo page, Epic 07).
- **Checks.** `uv run rerun rrd verify <file>` proves the file loads with the pinned version; `uv run rover-link rrd-check <file>` opens it with `rerun.chunk.RrdReader` and asserts that each of `rrd.REQUIRED_ENTITIES` has data at the path or in a child entity, printing `RRD CHECK PASSED: 12/12 entities`. `tests/integration/test_dashboard.py` runs a real 20 s stack with `RL_RERUN_MODE=save`, then applies both checks to the recording.

## Key decisions and reasoning

- `/video/stall` and `/rover/estop_state` are `TextLog`s on change; the stall percentage stays in `VideoStats` and the JSONL streams rather than the dashboard.
- The class-rate tick emits all six classes every second (estop and teleop are 0 Hz on base, which is exactly what base receives), so the series set never depends on which classes happened to arrive.
- Entity presence is read through `rerun.chunk.RrdReader`; rerun 0.39 no longer ships the `rerun.dataframe` module its older docs mention.
- Wall-clock timestamps are passed to Rerun as `np.datetime64(t_ns, "ns")`: integer nanoseconds above 1e11 are rejected, and float seconds would lose nanosecond precision.
- An empty or malformed thumbnail still writes a chunk to `/video/decoded` (a 0×0 image) so stub-only stacks satisfy the same contract without fabricating pixels.

## Interfaces for future epics

- `rrd.REQUIRED_ENTITIES`, the 12 paths, and the `RRD CHECK PASSED: 12/12 entities` line are what the Epic 07 demo and the Phase 1 DoD read; the node keeps writing every path.
- `RL_RERUN_MODE`, `RL_RERUN_URL` and `RL_RERUN_FILE` are the only dashboard inputs; `dashboard.rrd` lands in the base side's folder of the run directory, because each container writes only its own side's folder.
- The blueprint is committed data (`rover_dashboard/blueprint.py`); the hosted demo page (Epic 07) must build its URL from the same SDK version.

## Deviations from the plan

- `rrd-check` lists entity paths and prints `RRD CHECK FAILED: missing N/12 entities: ...` on failure (exit 1); a missing file fails with the CLI's one-line `ERROR:` and exit 1.
- `RL_RERUN_FILE` defaults to `$RL_RUN_DIR/<side>/dashboard.rrd` instead of requiring an explicit path, so the default `RL_RERUN_MODE=save` stack still produces a recording.
- The dashboard subscribes only to topics base receives, as the topic table defines them; it adds no subscriptions of its own.

## Known limitations and deferred items

- Live panels were confirmed by connection, not pixels: the automated session checked that the viewer listens on 9876 and the container holds an established gRPC connection. The visual check stays a manual step.
- Thumbnail decimation uses receipt time, not capture time, and thumbnails are only as fresh as the video receiver's 5 Hz handoff.
- Sweep cells contain no `dashboard.rrd`, because the sweeps set `rerun_mode: "off"`; only `configs/sweeps/demo.yaml` records. The integration runs measured under 3 MB for a 20–35 s recording, depending on how much video data was live. Analysis ignores it, and no retention policy is applied yet.
- The `demo` storyline, the hosted web viewer page and the README GIF are Epic 07; this epic only guarantees the recording they consume.

## Correction note (24 December 2026)

Where this note differs from the text above, the note is right.

- **The thumbnails show scrolling colour bars.** Since 21 October the video source is GStreamer's `smpte` test picture moving 16 pixels per frame. The earlier ball pattern was so easy to compress that the video stayed near 150 kbit/s whatever the target was. In `/video/decoded` moving bars are normal, and a picture that stands still means the video has stalled.
- **More topics, seven classes.** The node subscribes to every topic that lists the base in `configs/topics.yaml`; that is more than the nine named above. `/classes/rx_hz/` has a seventh class, `video_thumb`. It stays at 0 until something sends the small video stream.
- **New entities, only when there is something to show.** They are not among the 12 required ones, so a run with one radio and no autonomy still passes `rrd-check` with 12/12.

  | Entity | Shows | Logged |
  |---|---|---|
  | `/link/radio/<radio>/up`, `loss_pct`, `rtt_ms` | the state of each radio | with every `RadioHealth` |
  | `/video/mode` | full video or thumbnails, and why | on change |
  | `/rover/mode` | who drives the rover, and why | on change |
  | `/rover/breadcrumbs` | the places with a good link | with every new one |
  | `/rover/nav_goal` | where the rover is driving itself | while it returns |

- **Video bitrate with error correction on.** Frames then travel as `VideoShard` and no `VideoFrame` is sent. Both bitrate curves are read from the shards, one point per frame; the received one counts parity too. The target needs a sender that fills `bitrate_kbps`: while it is 0 there is no target curve, and `rrd-check` reports 11 of 12.
- **When full video stops**, the received bitrate gets one point of 0 within about two seconds. Until 24 December its last value stayed on screen.
- **Layout.** Still six views. Breadcrumbs and the goal are drawn on the trajectory; the last view is now "States and modes" and also lists the two modes.
