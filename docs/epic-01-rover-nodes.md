# Epic 01 — Rover nodes

## Goal

The rover side of Phase 1: a scripted teleop driver and heartbeat/e-stop on
base, and a kinematic simulator, link-loss failsafe, science generator and
base-side loggers on the stack, so telemetry, teleop and science flow over the
emulated radio as real behaviour instead of foundation stubs. The JSONL
streams these nodes produce are the input to the harness analysis.

## How it works

| Node (side) | Behaviour | Streams |
|---|---|---|
| `rover_teleop/driver_node` (base) | `TeleopCommand` at 20 Hz on `/rl/teleop/cmd` from `configs/teleop_profile.yaml`, expanded with seeded jitter; one timer publishes and logs | `teleop_tx.jsonl` |
| `rover_teleop/heartbeat_node` (base) | `Heartbeat` at 10 Hz on `/rl/estop/heartbeat`; one `EStop` on `/rl/estop/cmd` (reliable, transient-local, depth 1) whenever `estop_engaged` changes, plus the initial state at startup | — |
| `rover_teleop/teleop_receiver_node` (rover) | records every command with the wall-clock receive stamp and `stale = age > 300 ms` | `teleop_rx.jsonl` |
| `rover_teleop/base_logger_node` (base) | records rover state and science samples, verifying the sample CRC-32 | `telemetry_rx.jsonl`, `science_rx.jsonl` |
| `rover_sim/sim_node` (rover) | integrates differential-drive kinematics at 50 Hz from the latest accepted command; publishes `RoverState` at the `tier_hz` tier; runs the failsafe watchdog | `telemetry_tx.jsonl`, `heartbeat_rx.jsonl`, `estop_events.jsonl` |
| `rover_sim/science_node` (rover) | `ScienceSample` at 1 Hz: 32768-byte payload from `RL_SEED` and the sequence, CRC-32 over it; gated by `ClassRateLimiter` when the profile's budget is enabled | `science_tx.jsonl` |

The profile (`configs/teleop_profile.yaml`) is a loop of straight, turn and
stop segments. `expand(spec, seed)` adds one seeded draw per segment length;
velocities are used as authored, so a stop segment is exactly zero.

The watchdog is a pure state machine: `ARMED`, `LINK_LOSS` when no heartbeat
arrives for more than 500 ms (measured from the first heartbeat, or from
startup if none ever arrives), and `OPERATOR` for an explicit e-stop, which
wins over everything and is only left by `EStop(engaged=false)`. Re-arming
needs 1.0 s of continuous healthy heartbeats; a gap wider than the timeout
restarts that window. While not `ARMED`, commanded velocity is zero.

### Named drives, and how a drive becomes a path

The same file holds named drives under `drives`, for runs where the rover's
position decides what the link does. `driver_node`'s `teleop_profile` parameter
picks one at startup; empty, the default, runs the unnamed loop above, which is
what the sweeps use unless a scenario names another. A named drive runs once and then
commands zero.

| Drive | Nominal path | Length |
|---|---|---|
| `out_and_back_600m` | 300 m out along +x at 2 m/s, a 180° turn on the spot, 300 m back | 316 s |
| `ridge_occlusion` | 160 m out along +x at 2 m/s; the ridge blocks x = 60 to 100 m, crossed in 20 s | 86 s |
| `crater_descent` | 40 m at 2 m/s, 46 m at 1 m/s through the crater, 40 m at 2 m/s; the floor is x = 60 to 66 m, crossed in 6 s | 92 s |
| `out_of_range` | 300 m out along +x at 2 m/s, a 180° turn on the spot, 300 m back, for the handoff scenario, which cuts the link on the way out | 310 s |

The blocked stretch and the crater floor are described only here. The profile is
mounted into the containers, and nothing there, comments included, may tell the
nodes what the link is about to do.

The path can be computed without ROS, in four steps:

1. Take the drive's `segments` and its own `jitter_duration_s`.
2. Create one `random.Random(RL_SEED)` and draw `uniform(-jitter, jitter)` once
   per segment, in order. Add the draw to the segment's `duration_s`, except
   where `angular_z` is not zero: a turn keeps its length, but its draw is still
   used up. (The default drive jitters its turns too.) `profile.py::expand` does
   exactly this.
3. Start at `x = y = yaw = 0`, the base's own position, facing +x. In every
   segment a straight of `d` seconds moves the rover `linear_x * d` metres along
   its heading, and a turn on the spot adds `angular_z * d` to the heading. For
   a segment that does both, use the closed form in `kinematics.py::step`.
4. Time zero is the first row of `teleop_tx.jsonl`, or the moment `hold_drive`
   went from true to false. The driver logs that moment as
   `hold_drive=False t_ns=…`; `teleop_tx.jsonl` also has the stops sent before it.

`hold_drive` keeps the rover still until a run is ready to measure; releasing it
starts the drive from its beginning. Without it the drive is already under way
when a stack reports ready.

The rover follows this plan open loop, so the two differ. Commands go out every
50 ms, so each segment boundary moves by up to that much: 0.1 m at 2 m/s, or
0.9° in the turn, which is about 5 m sideways after 300 m. More importantly, the
drive's clock doesn't stop for the failsafe: a rover that stood still during an
outage stays behind the plan by the distance it missed.

## Key decisions and reasoning

- **Exact kinematics.** `step(pose, v, w, dt)` integrates the unicycle model in
  closed form, so the trajectory does not depend on the step size
  (`test_step_size_does_not_change_the_result`); timers use wall-clock `dt`, so
  a delayed tick cannot make simulated time drift. Battery drains linearly at
  0.05 %/s, documented in `kinematics.py`.
- **One timer per concern, log in the publish callback.** The driver writes
  `teleop_tx.jsonl` from the same callback that publishes, so the stream and
  the wire cannot diverge; the simulator has separate integration (50 Hz) and
  publish (tier) timers, and recreates the publish timer on a tier change.
- **Stale commands: record on the base side, discard in the simulator.** The
  receiver logs the `stale` flag for every command (evidence for analysis) and
  the simulator refuses to act on a command older than 300 ms, logging each
  discard. A command exactly at 300 ms is still accepted; the tests pin that
  boundary independently of the module constant.
- **An overtaken command is refused.** On a link that swaps packets, a command
  can arrive after a newer one while it is still under 300 ms old, and the rover
  would go back to it until the next command. The simulator therefore refuses
  every command sent before the last one. It compares send times, not sequence
  numbers, because a restarted driver counts from zero again
  (`test_command_order.py`).
- **Commands expire.** An accepted command drives the rover for 500 ms after it
  was sent (`cmd_timeout_ms`, 0 for no limit); then the rover stands still until
  the next one. Heartbeats can arrive while commands don't, and until this rule
  the rover then kept following its last command. It is not a failsafe: nothing
  is logged as one and nothing has to be re-armed.
- **The failsafe engages on startup silence.** Silence is measured from
  `start_ns` until the first heartbeat, so a rover whose heartbeat path is dead
  from the start reports `LINK_LOSS` and never acts on teleop commands. A stack
  start logs one brief `failsafe_engaged` and re-arms about a second after
  heartbeats begin; the 5 s measurement warm-up excludes it, so `failsafe_trips`
  counts real losses. (Tightened in the follow-up to the original watchdog.)
- **Operator e-stop is sticky.** `EStop(engaged=true)` sets `OPERATOR` from any
  state and heartbeats never clear it; leaving it returns to `ARMED` and the
  next tick re-evaluates the link, so a clear during a blackout is immediately
  followed by `failsafe_engaged`.
- **The operator's stop travels twice.** The e-stop command is reliable, so on
  a lossy link it can wait behind retransmissions for many seconds, while
  heartbeats keep arriving and keep the failsafe quiet. Every heartbeat
  therefore carries the operator's state too, and the rover stops on whichever
  arrives first. A heartbeat never lifts a stop; that takes the command. Because
  the two paths overtake each other, `EstopGate` orders messages by the base's
  send stamp: a heartbeat sent before the last clear can't engage the stop
  again, and a "not engaged" repeat sent before the stop can't undo it.
- **The rover stands when it isn't sure.** Five rules in `rover_sim`:
  - It starts with the failsafe engaged and may drive after one second of
    heartbeats. That also holds when only `sim_node` was restarted, so every
    start logs one `failsafe_engaged`.
  - A restarted `heartbeat_node` says "not engaged" because nobody told it
    otherwise. That doesn't lift a stop. To lift it, set `estop_engaged` to true
    and then to false.
  - A velocity that isn't a number or is above 3 m/s or 3 rad/s is refused and
    stops the rover, whether the operator or Nav2 sent it. So is an operator
    command stamped more than 100 ms in the future, except that it leaves the
    command before it in place.
  - One simulation step covers at most 0.5 s, and the timers don't depend on the
    wall clock, so a pause isn't driven in one jump.
  - The timers of `heartbeat_node`, `driver_node` and `science_node` don't depend
    on it either. Before, a clock set back by a minute meant a minute without
    heartbeats and commands. Heartbeats can also still engage the stop after
    that: a last clear that is stamped in the future no longer hides them.
  - An operator stop during a return with Nav2 ends the return. Lifting the stop
    doesn't start it again; that takes a new mode.
- **Three limits remain.**
  - If only the base's clock is set back, its commands count as too old and the
    rover stands still, and heartbeats count as older than the last clear, so
    only the reliable command engages the stop. A stop from before any clock was
    set back can't be lifted until the base's clock has caught up.
  - A restarted `sim_node` begins at (0, 0) again, wherever the rover was.
  - It also obeys the operator until it hears a mode, which a mode manager
    repeats once a second without a guarantee that it arrives. If none arrives
    within the first second of heartbeats, the operator can drive although the
    rover should be holding.
- **Initial latched e-stop.** `heartbeat_node` publishes one `EStop` with
  `reason: initial_state` at startup. Readiness requires one message per
  subscribed topic on a fresh stack, and the command is transient-local, so a
  rover that joins later immediately learns the operator state.
- **Guarded shutdown.** Every node wraps `rclpy.try_shutdown()` and re-raises
  only if the context is still valid afterwards. `try_shutdown()` alone still
  races the rclpy signal handler's own `rcl_shutdown` under load
  (`RCLError: rcl_shutdown already called`), which made every node exit 1 on
  stack teardown; the guard and the same fix in `rover_link_common/stub.py`
  remove it (nodes now report `process has finished cleanly`).
- **Science gate charges payload bytes.** `ClassRateLimiter` is constructed
  with `burst_bytes = 32768`, so one payload fits and the budget file's
  32 KiB = 262.1 kbit arithmetic holds. A denied attempt retries every 100 ms
  behind a 1 s nominal floor, so gated pacing follows the limiter and not the
  retry cadence: at 64 kbit/s samples arrive every 4.1 s.

## Interfaces for future epics

- `/sim_node` parameter `tier_hz` (float, 10/5/2 only, others rejected with a
  reason) and `/science_node` parameter `science_rate_kbps` (float, 0 =
  unlimited) are the governor's levers; the governor already writes both at
  runtime, through a parameter client.
- `estop_events.jsonl` events (`failsafe_engaged`, `failsafe_rearmed`,
  `operator_estop`, `operator_clear`) are the failsafe evidence for the sweep
  metrics and the bypass check.
- `telemetry_tx/rx`, `teleop_tx/rx`, `heartbeat_rx`, `science_tx/rx` follow the
  frozen pydantic schemas; `sim_node` reports the applied (possibly zeroed)
  `v`/`w` and the watchdog state in `RoverState`.
- `/rl/rover/state` feeds the link monitor's simulated RSSI model and the
  dashboard; `sim_node`'s pose is the only rover motion source in Phase 1.
- The teleop profile is a pure function of `RL_SEED`, so a run's commands can
  be reproduced offline from the seed.

## Deviations from the plan

- The plan named this node `rover_teleop/receiver_node.py`; the entry point set
  up in the foundation, which the rover launch file starts, is
  `teleop_receiver_node`. Same node, same behaviour.
- `science_rate_kbps` is declared as a `DOUBLE`, so the literal
  `ros2 param set /science_node science_rate_kbps 64` is rejected
  (`Wrong parameter type, expected 'Type.DOUBLE' got 'Type.INTEGER'`); the
  checkpoint was run as `64.0`.
- The initial `EStop` and the startup-silence engagement above are additions
  to the issue text, both recorded with their reasoning.
- The integration test command needs `RL_IMAGE` while `uv run` does not load
  `.env`; `make test-integration` and CI set it, so
  `RL_IMAGE=rover-link:<tag> uv run pytest tests/integration/test_rover_nodes.py -m docker -q`
  is the local form.

## Known limitations and deferred items

- Heartbeat delivery is best-effort depth 1 by design. Under a heavily loaded
  host a delivery gap above 500 ms trips the failsafe (one 730 ms gap observed
  while other builds and CI shared the machine); it re-arms automatically, and
  published sweeps run solo.
- `estop_events.jsonl` is never empty after a start: the rover starts with the
  failsafe engaged, so a clean start logs `failsafe_engaged` and, about a second
  after the heartbeats begin, `failsafe_rearmed`. Neither is a lost link.
- The governor once paced `science_rate_kbps` to 41-56 kbit/s on a clean link.
  That was a fault of its first capacity estimate and is fixed; Epic 03's
  correction note has the cause.
- The battery model is a documented linear drain with no recharge, persistence
  or low-battery behaviour; nothing consumes it yet.
- Video, link-monitor and dashboard nodes are other epics; `sim_node` does not
  depend on them.

## Correction note (24 December 2026)

Where this note differs from the text above, the note is right.

- **The e-stop state is repeated every second.** The table says `heartbeat_node` sends one `EStop` at startup and one per change. Since 20 October it also repeats the current state once a second (`REPUBLISH_HZ`). The baseline profile is volatile, so without the repeat a rover that joins late would never learn that a stop is engaged. `EstopGate` drops the repeats, so they produce no event.
- **One shutdown guard for every node.** The "Guarded shutdown" entry describes the first version, copied into each node. Since 20 October all nodes call `rover_link_common.lifecycle.try_shutdown`, which treats a context that is already down as success and lets no `RuntimeError` from the shutdown call escape.
- **New settings**, each with a comment in its package's `config/params.yaml` and read at startup:

  | Node | Setting | Default | What it does |
  |---|---|---|---|
  | `heartbeat_node` | `heartbeat_hz` | 10.0 | heartbeats per second, 6 to 50 |
  | `heartbeat_node` | `heartbeat_burst` | false | sends every heartbeat twice, 5 ms apart; the rover counts it once |
  | `sim_node` | `cmd_timeout_ms` | 500 | how long a command drives the rover after it was sent; 0 means no limit |

  The two heartbeat options are for lossy links. Neither has been measured on a quiet machine yet, so both are off. The 500 ms failsafe is not a setting.
- **The operator is not the only driver any more.** "While not `ARMED`, commanded velocity is zero" holds for the operator's commands. When the mode manager runs and the link stays lost, Nav2 drives the rover back although the state is `LINK_LOSS`; the operator's e-stop still stops it, but only if it can reach the rover, and in a total blackout it can't. On a rover where no mode manager was ever started nothing changes. [Epic 11](epic-11-autonomy-handoff.md) has the rules.
- **One more command for the base.** `rover_teleop/resume_node` gives control back to the operator after the rover drove itself back or held its position because the link was lost. It is run by hand and is not part of the launch file.
- **A clock that is set back no longer hides a lost link.** The failsafe then counts the silence from that moment, so it trips 500 ms later at the latest, and a command whose age comes out negative no longer drives the rover. Before, both counted as fresh until the clock had caught up.
- **Every heartbeat carries the operator's e-stop state** (`estop_engaged`), as described above under "The operator's stop travels twice".
