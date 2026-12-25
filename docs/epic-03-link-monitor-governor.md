# Epic 03 — Link monitor and governor

## Goal

Make link quality measurable and the traffic mix manageable: a monitor that probes the radio path and publishes RTT, loss, throughput and simulated RSSI; a bandwidth budget that splits measured capacity across the traffic classes; and a governor that turns that into a live video bitrate, telemetry tier and science rate. Everything is emulated: RSSI is a simulated path-loss model, and the impairment is `tc netem` between two containers.

## How it works

- **Sliding window** (`link_monitor/window.py`). A 5 s window over wall-clock nanoseconds holds RTT samples, probe sequences and received byte counts. `rtt_p50_ms`/`rtt_p95_ms` use `numpy.percentile(..., method="linear")`; `probe_loss_pct` counts probes with no echo once `echo_timeout_s` (2 s) has passed, ignores duplicate sequence numbers, treats gaps as lost, and is NaN before the first probe is that old; when the clock is set back, the window starts empty again; `rx_kbps` is bytes in the window over `window_s`.
- **Simulated RSSI** (`link_monitor/rssi_model.py`). Log-distance path loss `P0 - 10*n*log10(d/d0) + N(0,sigma)` with defaults P0 = -40 dBm, d0 = 1 m, n = 2.7, sigma = 2 dB; noise is drawn from a numpy generator seeded from `RL_SEED`; distance is clamped to at least d0; the source is labelled `simulated`. A second source, `rssi_source: channel-model` (`channel_rssi.py`, off by default, settings in `link_monitor/config/params.yaml`), uses the channel model of the mobility scenarios: path loss, shadowing along the distance driven, and fast fading. It is labelled `simulated:channel-model`. Its random numbers are not the scenario's, so a fade in the RSSI does not mean that the link is losing packets at that moment.
- **Monitor node** (`link_monitor/monitor_node.py`, one instance per side via the `side` parameter). Probes at 10 Hz on `/rl/link/probe/<side>`; echoes the peer's probes unchanged on `/rl/link/echo/<peer>` (the topic named after the probe's origin); measures RTT = `t_echo_recv_ns - t_sent_ns` for its own echoes; subscribes, with `profile_for(cls, profile, topic)`, to every topic whose publisher is the peer and whose subscriber list includes this side, counts serialized bytes with `ByteCounter` and feeds per-class deltas into the window; publishes `LinkQuality` at 2 Hz on `/rl/link/quality/<side>` and appends `link_quality.jsonl`. The probe/echo/quality path runs in its own callback group so video deserialization cannot delay it.
- **Budget allocator** (`rover_link_common/budget.py`). `allocate(capacity, cfg)` fills reserves in the fixed priority order estop, teleop, link, telemetry, science, caps each class at `max_kbps`, and gives video the remainder once every reserve is met, clamped to `[video_min_kbps, min(video_max_kbps, video.max_kbps)]`. A remainder below `video_min_kbps` is left unallocated rather than thinning video below its minimum, so `sum(allocation) <= capacity` always holds in the allocator. With `science_floor` on, the governor then sets science to its floor, so the sum can exceed a low estimate. Below the sum of reserves the lower classes starve from the bottom up; estop and teleop come first and keep their full reserves down to 30 kbit/s on the tuned profile. Below that estop is served first, and at 10 kbit/s, the lowest estimate, teleop's share is 0. That is only the published number: nothing limits the commands by it. `ClassRateLimiter` is a byte token bucket: refill `rate_kbps * 1000 / 8` bytes/s from an injected clock, capacity `burst_bytes`, `rate_kbps == 0` unlimited, `set_rate` keeps the current tokens.
- **Tuned `.yaml` numbers**. Reserves are sized from measured serialized sizes (heartbeat 20 B at 10 Hz, teleop 28 B at 20 Hz, rover state 60 B at 10 Hz, science sample 32796 B at 1 Hz = 262.4 kbit/s, probes/echoes/quality/reports) plus headroom, about 5 % for science and 50 to 80 % for the small control classes: estop 10, teleop 20, link 25, telemetry 15, science 275 kbit/s (345 total), video min 150 / max 2500. Telemetry tiers are `(15, 10 Hz)`, `(5, 5 Hz)`, `(0, 2 Hz)`. Baseline keeps the same numbers but `enabled: false`.
- **Capacity estimate** (`link_governor/capacity.py`). A receiver report's delivered throughput is demand-limited, so capacity is the windowed (5 s) maximum of loss-corrected delivered throughput: `max(report.video_rx_kbps, report.total_rx_kbps)` raised by the monitor's `rx_kbps` through max() and divided by `1 - min(loss, 25 %)/100`. A report with no received throughput carries no evidence and the previous estimate is held, so the estimator starts at the encoder's nominal 2000 kbit/s and never collapses because the sender had nothing to send.
- **ABR controller** (`link_governor/abr.py`). Pure `step(report, link, budget_video_kbps, now_s)`: cut to 0.85x when `frame_loss_pct > 5` or `rtt_p50_ms > 1.5 x` its rolling 10 s minimum; otherwise add 50 kbit/s per second while `video_rx_kbps >= 0.9 x current`; clamp to `[150, min(2500, budget)]`; at most one change per second; 3 s hold after a decrease; NaN loss/RTT samples never trigger a cut.
- **Governor node** (`link_governor/governor_node.py`, rover only). At 1 Hz it folds the latest `/rl/video/receiver_report` and `/rl/link/quality/rover` into the capacity estimate, allocates the budget and publishes `BudgetAllocation` (all seven classes, `TopicClass` order) on `/rl/budget/allocation`; sends the current bitrate target as `BitrateCommand` on `/rl/video/bitrate_cmd`; and sets `/sim_node: tier_hz` and `/science_node: science_rate_kbps` through `AsyncParameterClient`. The allocation and the bitrate target are republished every second even when unchanged, because a one-shot best-effort command can be lost on a lossy link and the frozen readiness contract waits for at least one message on each governor topic. A missing node, an undeclared parameter or a transport error leaves the parameter request pending and a 5 s timer retries it, logging the first failure once. On the baseline profile the governor runs no ABR and no parameter writes: it publishes a static all-zero `BudgetAllocation` and a `BitrateCommand` pinned at 2000 kbit/s with reason `baseline` every second, so baseline cells satisfy the same readiness contract.

## Key decisions and reasoning

- The monitor's byte counter uses the frozen topic table (`topics_received_from_peer`), so no topic list is duplicated in the package and a contract change is picked up automatically.
- Loss accounting waits 2 s for an echo, longer than the deepest emulated RTT (2 x 500 ms), so probes still in flight are never counted as lost.
- Capacity evidence requires throughput in the receiver report; non-video traffic in the monitor's `rx_kbps` raises a sample but cannot create one, because it proves the link works, not that video bandwidth is absent.
- The capacity estimate is a windowed maximum rather than a mean: delivered rate is demand-limited and the maximum is a demonstrated lower bound. The 5 s window lets it follow a rate cap down while the ABR reacts instantly to loss and RTT.
- The ABR floor of 150 kbit/s always applies, even when the video budget is below it: commanding 0 would ask the encoder for an invalid stream, and 150 is the configured minimum watchable rate.
- The tuned science rate is `max(allocation, 1 kbit/s)`: the parameter's 0 means unlimited, so a starved science allocation must pause the stream with a small positive rate instead.
- The governor never reads impairment parameters or run files; its inputs are topics only: the receiver report and the rover's link quality, on `tuned-dual` also the health of each radio, and with `science_floor` the science samples and the base's link quality.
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
- `CapacityEstimator` and its evidence rule are an engineering addition (the plan names no method); the method is documented in the module docstring.
- The ABR emits a 150 kbit/s floor when the video budget is below the configured minimum, instead of a literal clamp into an empty interval.
- Baseline publishes a static zero allocation and the 2000 kbit/s pin at 1 Hz. The issue wording allowed "absent or static"; absent would deadlock the frozen readiness check that sweep cells depend on.
- The monitor's RTT minimum uses the p50 history only; `rssi_dbm` remains simulated in every path and is labelled `simulated` or `simulated:channel-model` in topic and JSONL.

## Known limitations and deferred items

- RSSI is a simulated path-loss value; there is no radio hardware and no RSSI is ever measured.
- The budget reserves for estop/teleop/link are fixed conservative allowances, not capacity-scaled; a very small link starves telemetry and science before those control classes, which is the documented priority order.
- The fine-tuning of the reserved numbers and the tier thresholds against the full sweep results belongs to the run that produces the published results; nothing here depends on published numbers.
- `tc netem` randomness cannot be seeded, so repeatability of any latency or loss number comes from repetitions, not from the monitor.

## Correction note (19-21 October 2026)

The numbers in this note and the next one come from runs on development machines,
and the recordings are not in this repository. They explain why something was
changed and are not published results.

The capacity method described above was demand-limited and throttled the tuned profile on a clean link: a stack check there measured video pinned at the 150 kbit/s floor with science paced to 41–56 kbit/s, because a windowed maximum of delivered throughput can never exceed what the budget let the classes offer.

- **Capacity estimation (PR #102).** `link_governor/capacity.py` now behaves like a congestion window. It starts at `initial_kbps`, probes upward by `increase_kbps_per_s` while report loss is at or below `loss_threshold_pct` and RTT p50 stays within `rtt_inflation_ratio` of its `rtt_window_s` minimum, backs off multiplicatively by `decrease_factor` on either congestion signal, is floored by the delivered throughput of the last `delivered_window_s`, and clamps to the `capacity:` bounds in the tuned `budget.yaml`. The method and its bounds are documented in the module docstring. `GovernorCore` and `governor_node` load the profile's capacity section; profiles without it keep the defaults.
- **Measured stack effect.** On the tuned clean link the reported capacity reached the configured 2500 kbit/s maximum at the first 10 s sample and science produced 10 samples in 10 s. With `tc netem rate 800kbit` on both radio interfaces, capacity fell from 2500 to 525 kbit/s within 6 s. The measurement predates the tuned TCP+UDP links; after those landed, a rate cap either leaves telemetry above its reserve or blacks out the receiver reports entirely, so the estimate holds rather than following the cap down.
- **Closed-loop ABR (PR #110, blocked).** A deterministic link/content model around the production `GovernorCore` shows the target falling below an 800 kbit/s cap and climbing back above 1500 kbit/s within 40 s after the cap is removed, with the baseline pin losing more under the same cap. At that time the stack test was skipped, because the `ball` source delivered only about 134 kbit/s and the receiver never filled 90 % of the target. It runs now (`tests/integration/test_abr_closed_loop.py`).
- **Telemetry tier and science pacing (PR #111, partial).** A stack test now checks science pacing against the governor-negotiated `science_rate_kbps` parameter and its token-bucket arithmetic. The tier step-down criterion in issue #100 is not reachable at a 500 kbit/s cap with the fixed-priority allocator: telemetry's 15 kbit/s reserve is met at any capacity above 70 kbit/s. Measured at 500 kbit/s, telemetry kept its full allocation and the tier stayed at 10 Hz; below the 70 kbit/s threshold the governor does step the tier down, which the unit test `test_starved_link_pauses_science_and_drops_to_low_tier` covers.
- **Shutdown.** `governor_node` and `monitor_node` use `rover_link_common.lifecycle.try_shutdown` from PR #116, so a stack stop no longer ends either node with an `RCLError`.

## Correction note (21-24 October 2026)

The capacity and ABR paragraphs above describe the first version. This note
records what changed afterwards and what was measured; the earlier text still
describes that version.

- **Stale evidence decays (PR #129).** A receiver report that
  stops arriving is itself a congestion signal: once the newest report is
  older than `staleness_s` (2 s), every governor tick multiplies the estimate
  by `decrease_factor` for the elapsed interval and discards the delivered
  throughput window, so a pre-blackout floor cannot pin the estimate. A fresh
  report that carries no throughput but shows loss or RTT inflation backs off
  on that signal instead of holding.
- **ABR step (PR #110).** The additive step is 200 kbit/s per second
  (was 50). The receiver report averages over its own 2 s window, so the
  realised climb on the stack is about 40-80 kbit/s per second; that is what
  brings the target from the 150 kbit/s floor back above 1500 kbit/s inside
  the 40 s recovery the closed-loop test requires. The 3 s hold after a
  decrease and the one-change-per-second limit are unchanged.
- **Conservative start and slow start (PR #152).** The tuned
  `capacity.initial_kbps` is 500 kbit/s, the ABR starts from the same
  configured value, and the encoder's pre-command default is 500. The
  governor publishes the conservative bootstrap decision from its constructor
  and at 5 Hz until the first receiver report and link sample arrive, so the
  tuned stream never runs at the old 2000 kbit/s default while the link is
  still unknown. A TCP-style slow start then doubles the estimate per second
  and adds 400 kbit/s per second to the target until the first congestion
  signal; the budget clamps every command. The ABR's RTT trigger also needs
  a 50 ms absolute rise, so scheduler jitter on the 1-2 ms loopback is not read
  as a queue. Measured on `c00_clean_d50`: the first 10 s of `video_tx.jsonl`
  fell from 2.60 MB (2078 kbit/s mean) to 0.92 MB (734 kbit/s mean), and the
  target still reached the 2155 kbit/s ceiling at 44.7 s on the recorded run
  (load 6.35); the deterministic clean-link unit test reaches the ceiling
  inside 60 s. Baseline still pins 2000.
- **Steady-loss discrimination (draft PR #155, not merged).**
  The packet-equivalent loss conversion, a 15 s loss baseline with a
  two-sample confirmation, a 60 s RTT window and a delay-step re-base were
  implemented and measured on a quiet machine. The target no longer sits at
  the 150 kbit/s floor (video 274-1073 kbit/s at c02/c03/c04), but the larger
  frames under 10-20 % packet loss raised video stall to 60-90 % and the
  reliable science class lost samples (c04 delivery 0.07-0.21 against
  0.77-1.00), so the change stays a draft until either lost frames can be
  repaired or the governor leaves room for the reserved classes. The system on
  `main` keeps the plain 5 % loss rule until then; the measurements and the
  before/after table are in the PR.

## Status (24 December 2026)

How the governor behaves now on the profiles `tuned` and `tuned-dual`, what is
optional, and what is still open. Where this differs from the text above, this is right.

**Behaviour**

- It probes upward while nothing points to congestion: doubling at first, then
  100 kbit/s per second for the capacity estimate and 200 for the bitrate.
- The bitrate changes at most once a second, on the governor's own tick. Until this
  was corrected, a tick that came a fraction of a millisecond early was skipped:
  in a simulation with such delays, 150 to 1500 kbit/s took 9.4 s on average
  instead of 6, and a cut could come a second late. That is part of the slow climb
  that the notes above explain with the receiver's window alone. How fast it climbs
  on the stack now has not been measured.
- The governor's own times and all timers of both nodes come from a clock that is
  never set back. Only the time stamps in messages and logs are wall-clock time.
- It starts at 500 kbit/s, and it backs off once receiver reports have been
  missing for 2 s.
- More than 5 % frame loss counts as congestion. So does a round trip more than
  half above its 10 s minimum, if it rose by at least 20 ms for the capacity
  estimate or 50 ms for the bitrate. Without the 20 ms, small delays on a busy
  machine were enough to cut the estimate on a fast link.
- With error correction on ([Epic 09](epic-09-video-fec.md)), repaired frames hide
  lost packets. The receiver report then also carries `packet_loss_pct`, counted
  before any repair, and the larger of the two losses counts.
- On `tuned-dual` each radio has its own budget, the estimate is about the video
  radio only, and the governor chooses between full video and small pictures
  ([Epic 08](epic-08-dual-radio-failover.md)).

**Optional, both off by default** (`link_governor/config/params.yaml`)

- `loss_aware`: loss that a link always has is not congestion. Video may then use
  the capacity minus the other classes' reserves and minus
  `reliable_headroom_frac` (0.15), which reliable traffic needs to send lost
  packets again. It replaces draft PR #155, which had no such limit.
- `science_floor`: video never gets the science reserve while science has samples
  to send. Science slows down when samples queue up, which the governor sees from
  two things: less arrives than is sent, or two samples in a row take more than a
  second to reach the governor itself, because they wait behind a full router. On
  `tuned-dual` a full router drops samples instead, and only the first sign works.

With both off, steady random loss is still read as congestion, and science is
still the first class to be cut.

**Checked**

- The budget, the bitrate controller and the link monitor each have their own tests,
  and all of them pass.
- The controller's code reads no impairment settings, and no environment variable
  carries them into the containers.

**Open**

- Whether `loss_aware`, `science_floor` or both become the tuned default. That
  needs repeated runs on a quiet machine at 10 % and 20 % loss and at 5 % loss
  with 800 kbit/s.
- Earlier sweeps also recorded dashboard pictures over the measured link, which
  raised the round-trip time the governor reacts to (fixed in PR #215). With a
  rate limit they also dropped small packets that the limit should have let
  through (fixed in PR #237). Their numbers for the governor have to be measured
  again.
- The containers mount the whole `runs` folder. A sweep keeps `condition.json`
  outside it, and its run folders carry the name of the sweep and a number, not the
  condition. If its `--out` lies inside `runs/`, the conditions of finished cells can
  be read on the rover. Nothing on the rover does.
