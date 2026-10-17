# Epic 03 — Link monitor and governor

## Goal

Make link quality measurable and the traffic mix manageable: a monitor that probes the radio path and publishes RTT, loss, throughput and simulated RSSI; a bandwidth budget that splits measured capacity across the traffic classes; and a governor that turns that into a live video bitrate, telemetry tier and science rate. Everything is emulated: RSSI is a simulated path-loss model, and the impairment is `tc netem` between two containers.

## How it works

- **Sliding window** (`link_monitor/window.py`). A 5 s window over wall-clock nanoseconds holds RTT samples, probe sequences and received byte counts. `rtt_p50_ms`/`rtt_p95_ms` use `numpy.percentile(..., method="linear")`; `probe_loss_pct` counts probes with no echo once `echo_timeout_s` (2 s) has passed, ignores duplicate sequence numbers and treats gaps as lost; `rx_kbps` is bytes in the window over `window_s`.
- **Simulated RSSI** (`link_monitor/rssi_model.py`). Log-distance path loss `P0 - 10*n*log10(d/d0) + N(0,sigma)` with defaults P0 = -40 dBm, d0 = 1 m, n = 2.7, sigma = 2 dB; noise is drawn from a numpy generator seeded from `RL_SEED`; distance is clamped to at least d0; the source is always labelled `simulated`.
- **Monitor node** (`link_monitor/monitor_node.py`, one instance per side via the `side` parameter). Probes at 10 Hz on `/rl/link/probe/<side>`; echoes the peer's probes unchanged on `/rl/link/echo/<peer>` (the topic named after the probe's origin); measures RTT = `t_echo_recv_ns - t_sent_ns` for its own echoes; subscribes, with `profile_for(cls, profile, topic)`, to every topic whose publisher is the peer and whose subscriber list includes this side, counts serialized bytes with `ByteCounter` and feeds per-class deltas into the window; publishes `LinkQuality` at 2 Hz on `/rl/link/quality/<side>` and appends `link_quality.jsonl`. The probe/echo/quality path runs in its own callback group so video deserialization cannot delay it.
- **Budget allocator** (`rover_link_common/budget.py`). `allocate(capacity, cfg)` fills reserves in the fixed priority order estop, teleop, link, telemetry, science, caps each class at `max_kbps`, and gives video the remainder once every reserve is met, clamped to `[video_min_kbps, min(video_max_kbps, video.max_kbps)]`. A remainder below `video_min_kbps` is left unallocated rather than thinning video below its minimum, so `sum(allocation) <= capacity` always holds. Below the sum of reserves the lower classes starve from the bottom up; estop and teleop are never zeroed even when capacity cannot cover their reserves. `ClassRateLimiter` is a byte token bucket: refill `rate_kbps * 1000 / 8` bytes/s from an injected clock, capacity `burst_bytes`, `rate_kbps == 0` unlimited, `set_rate` keeps the current tokens.
- **Tuned `.yaml` numbers**. Reserves are sized from measured serialized sizes (heartbeat 20 B at 10 Hz, teleop 28 B at 20 Hz, rover state 60 B at 10 Hz, science sample 32796 B at 1 Hz = 262.4 kbit/s, probes/echoes/quality/reports) with 2-7 % headroom: estop 10, teleop 20, link 25, telemetry 15, science 275 kbit/s (345 total), video min 150 / max 2500. Telemetry tiers are `(15, 10 Hz)`, `(5, 5 Hz)`, `(0, 2 Hz)`. Baseline keeps the same numbers but `enabled: false`.
- **Capacity estimate** (`link_governor/capacity.py`). A receiver report's delivered throughput is demand-limited, so capacity is the windowed (5 s) maximum of loss-corrected delivered throughput: `max(report.video_rx_kbps, report.total_rx_kbps)` raised by the monitor's `rx_kbps` through max() and divided by `1 - min(loss, 25 %)/100`. A report with no received throughput carries no evidence and the previous estimate is held, so the estimator starts at the encoder's nominal 2000 kbit/s and never collapses because the sender had nothing to send.
- **ABR controller** (`link_governor/abr.py`). Pure `step(report, link, budget_video_kbps, now_s)`: cut to 0.85x when `frame_loss_pct > 5` or `rtt_p50_ms > 1.5 x` its rolling 10 s minimum; otherwise add 50 kbit/s per second while `video_rx_kbps >= 0.9 x current`; clamp to `[150, min(2500, budget)]`; at most one change per second; 3 s hold after a decrease; NaN loss/RTT samples never trigger a cut.
- **Governor node** (`link_governor/governor_node.py`, rover only). At 1 Hz it folds the latest `/rl/video/receiver_report` and `/rl/link/quality/rover` into the capacity estimate, allocates the budget and publishes `BudgetAllocation` (six classes, `TopicClass` order) on `/rl/budget/allocation`; sends the current bitrate target as `BitrateCommand` on `/rl/video/bitrate_cmd`; and sets `/sim_node: tier_hz` and `/science_node: science_rate_kbps` through `AsyncParameterClient`. The allocation and the bitrate target are republished every second even when unchanged, because a one-shot best-effort command can be lost on a lossy link and the frozen readiness contract waits for at least one message on each governor topic. A missing node, an undeclared parameter or a transport error leaves the parameter request pending and a 5 s timer retries it, logging the first failure once. On the baseline profile the governor runs no ABR and no parameter writes: it publishes a static all-zero `BudgetAllocation` and a `BitrateCommand` pinned at 2000 kbit/s with reason `baseline` every second, so baseline cells satisfy the same readiness contract.

## Key decisions and reasoning

- The monitor's byte counter uses the frozen topic table (`topics_received_from_peer`), so no topic list is duplicated in the package and a contract change is picked up automatically.
- Loss accounting waits 2 s for an echo, longer than the deepest emulated RTT (2 x 500 ms), so probes still in flight are never counted as lost.
- Capacity evidence requires throughput in the receiver report; non-video traffic in the monitor's `rx_kbps` raises a sample but cannot create one, because it proves the link works, not that video bandwidth is absent.
- The capacity estimate is a windowed maximum rather than a mean: delivered rate is demand-limited and the maximum is a demonstrated lower bound. The 5 s window lets it follow a rate cap down while the ABR reacts instantly to loss and RTT.
- The ABR floor of 150 kbit/s always applies, even when the video budget is below it: commanding 0 would ask the encoder for an invalid stream, and 150 is the configured minimum watchable rate.
- The tuned science rate is `max(allocation, 1 kbit/s)`: the parameter's 0 means unlimited, so a starved science allocation must pause the stream with a small positive rate instead.
- The governor never reads impairment parameters or run files; its only inputs are the two topics.
- Baseline still publishes the two governor topics (static zeros, pin 2000): the topic table and `ready.sh` are frozen and require a message on every subscribed topic before any measurement, including baseline cells of a sweep. The static values carry no measurement information and enable no budget or controller behaviour.

## Interfaces for future epics

- Topics and messages are frozen: `LinkQuality`, `BudgetAllocation` and `BitrateCommand`, with `link_quality.jsonl` matching `schemas.LinkQualityEvent`.
- `BudgetConfig`/`ClassBudget` and `load_budget(profile)` in `rover_link_common.budget` are the only view of `configs/profiles/<profile>/budget.yaml`; Epic 06 may retune the tuned numbers but not the schema.
- Remote parameters: `/sim_node: tier_hz` (10/5/2 Hz) and `/science_node: science_rate_kbps` (0 = unlimited), set by the governor and consumed by the rover-sim nodes.
- The monitor honours the QoS contract through `profile_for(cls, profile, topic)` only, so the tuned Zenoh priorities of Epic 06 apply without package changes.
- `link_monitor` and `link_governor` expose pure modules (`window`, `rssi_model`, `core`, `abr`, `capacity`, `governor`) around thin rclpy wrappers, so later epics (Epic 06 priorities, Phase 3 mode manager) can build on them without a stack.

## Deviations from the plan

- The tuned telemetry tiers were rescaled from the placeholder 400/150 kbit/s to 15/5 kbit/s. The placeholder thresholds could never be reached by an allocation equal to the telemetry reserve, so the 10 Hz tier was unreachable; tiers now track the real allocation.
- Science reserve is 275 kbit/s (payload 262.4 plus framing) rather than the placeholder 100, which could not carry one 32 KiB sample per second.
- `CapacityEstimator` and its evidence rule are an engineering addition (the FR names no method); the method is documented in the module docstring.
- The ABR emits a 150 kbit/s floor when the video budget is below the configured minimum, instead of a literal clamp into an empty interval.
- Baseline publishes a static zero allocation and the 2000 kbit/s pin at 1 Hz. The issue wording allowed "absent or static"; absent would deadlock the frozen readiness check that sweep cells depend on.
- The monitor's RTT minimum uses the p50 history only; `rssi_dbm` remains simulated in every path and is labelled `simulated` in topic and JSONL.

## Known limitations and deferred items

- RSSI is a simulated path-loss value; there is no radio hardware and no RSSI is ever measured.
- The governor's parameter retry for `/science_node` stays pending while `rover_sim/science_node.py` is still a stub; the mechanism was verified live with a declaring node and needs only the real science node to land.
- The budget reserves for estop/teleop/link are fixed conservative allowances, not capacity-scaled; a very small link starves telemetry and science before those control classes, which is the documented priority order.
- The fine-tuning of the reserved numbers and the tier thresholds against the full sweep results belongs to the wave-3 publication run; nothing here depends on published numbers.
- `tc netem` randomness cannot be seeded, so repeatability of any latency or loss number comes from repetitions, not from the monitor.
