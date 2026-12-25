# Epic 06 — Tuned profile and integration

## Goal

Make the tuned profile a real network configuration rather than a copy of the stock rmw_zenoh files: render the per-class quality-of-service settings into Zenoh publication overrides, put reliable and best-effort traffic on separate router links, verify that only the router crosses the radio network, and add the bypass/failsafe check that proves application traffic cannot quietly take another path. The epic also compares the tuned and baseline profiles on the two gate-defining conditions (20 % loss at 2000 kbit/s and 5 % loss at 800 kbit/s).

## How it works

**One source of truth.** `configs/profiles/tuned/qos_profiles.yaml` is read by `rover_link_common.qos.profile_for` for the ROS QoS and by `harness/rover_link_harness/render_zenoh.py` for Zenoh. `make configs` renders `qos.publication` entries keyed on `*/rl/<topic>/**`, one entry per class and one per per-topic override, with the class priority, congestion control and `express: true` for estop and teleop. The block lives between `// BEGIN rendered by make configs` and `// END rendered by make configs`; every byte outside it is untouched, so transport tuning survives a re-render and the baseline file stays byte-identical to the stock rmw_zenoh session config (0.2.11 at the time, 0.2.13 today). A drift test re-renders the committed file, and a stock SHA-256 pins the baseline.

**Two links, one transport.** The base router opens a reliable TCP link (`?rel=1`) and a best-effort UDP link (`?rel=0`) to the rover; the rover listens on both locators with the same metadata. Zenoh picks a link from each message's reliability, so teleop and video cannot queue behind a reliable stream and TCP head-of-line blocking cannot stall control traffic. `transport/unicast/max_links` is 4, endpoint socket send buffers are 32 KiB, `lowlatency` stays false, and the link lease is 10 s with four keep-alives per lease. The open/accept timeouts are 5 s: with the stock 60 s value the second link could stay pending for a minute when the rover bound its UDP locator slightly after the base connected.

**No-bypass checks.** `tests/integration/test_topology.py` runs baseline and tuned stacks and checks that base sees the rover topics, that rover is attached only to the project's internal `radio` network, and that every non-loopback socket belongs to `rmw_zenohd` with a peer inside the radio subnet. The tuned profile must expose the UDP link; baseline must stay TCP-only. `rover-link bypass-check` (Epic 06 issue #96) starts the tuned stack, confirms teleop and a healthy heartbeat, applies 100 % loss on both radio egress paths for 5 s, clears it, and passes only when no teleop command sent in the blackout (after the 50 ms application allowance) reaches the rover, the failsafe engages within 600 ms and teleop resumes with the failsafe re-armed within 3 s. It writes `bypass.json`, which gate G9 reads. A 15 s manual blackout confirmed the entrypoint's existing router-log patterns produce `session_lost` and `session_restored` on both sides; no entrypoint change was needed.

**Priority experiment.** The per-key overrides are loaded by every node session (a debug-log test asserts all six priorities, both congestion controls and the express flags; the stock-session stack loads an empty publication list). The end-to-end tuned-vs-stock teleop comparison was run with a 2000 kbit/s best-effort video flow in the teleop direction: at 800 kbit/s one run measured tuned p95 124 ms vs 140 ms; at 300 kbit/s runs measured 290 vs 331, 375 vs 366 and 355 vs 359 ms; a same-stack A/B toggling only the publishers measured 332–336 vs 295–349 ms. The direction is not stable across runs because the netem FIFO and socket buffer dominate the queue, so by the time Zenoh could reorder messages they are already waiting in the kernel. The transport split, not the priority alone, is what changes teleop latency by an order of magnitude; the priorities stay configured for the final architecture.

## Results on the gate conditions

**None of the numbers in this document are published results.** They come from development runs on one computer in October 2026, most of them with other work running. The result files are not in the repository, so nobody can check the numbers against them. This also holds for the priority experiment above and for both notes below.

Matrix: `configs/sweeps/quick.yaml`, conditions `c03_l20_d100_r2000` and `c04_l5_d100_r800`, 3 repetitions each, 30 s measurement, netem backend, git `9b62a85`. Every cell is marked `contended` (host load average 10–14 during the runs), so table values are indicative.

| condition | profile | teleop p50 (ms) | teleop p95 (ms) | teleop delivery | telemetry delivery | science delivery | video stall % | video kbit/s | RTT p50 (ms) |
|---|---|---|---|---|---|---|---|---|---|
| c03_l20_d100_r2000 | baseline | 10849 (1/3) | 27571 (1/3) | 0.037 | 0.173 | 0.138 | 81.96 | 2000 | 17686 |
| c03_l20_d100_r2000 | tuned | 103 | 137 | 0.548 | 0.713 | 0.615 | 77.11 | 312 | 206 |
| c04_l5_d100_r800 | baseline | 3234 | 14498 | 0.307 | 0.813 | 1.000 | 73.17 | 2000 | 10946 |
| c04_l5_d100_r800 | tuned | 103 | 156 | 0.848 | 0.910 | 1.000 | 51.57 | 312 | 215 |

Per-repetition teleop p95 (ms): c03 baseline `27571 / NaN / NaN` (delivery 0.082 / 0.000 / 0.037, so latency is NaN below the 0.05 rule), c03 tuned `146 / 137 / 129`; c04 baseline `6421 / 19411 / 14498`, c04 tuned `156 / 129 / 165`.

**G3 (tuned teleop p95 ≤ 400 and below baseline at c03): FAIL.** The tuned absolute check passes: median 137 ms (146 / 137 / 129) is well under 400 ms, and its RTT is 206 ms against a 200 ms two-way emulated delay. The second check is NaN: two of the three baseline repetitions delivered fewer than 5 % of teleop commands (0.000 and 0.037), so the NaN rule (delivery below 5 %) makes their teleop p95 undefined, and the gate treats NaN as FAIL. The one baseline repetition with measurable delivery had p95 27571 ms with delivery 0.082. The tuned profile therefore beats the measurable baseline by a factor of about 200, but the declarative gate remains red because the baseline comparison cannot be evaluated for all three reps. The gate was not relaxed and no runs were cherry-picked. (The rule changed later: a baseline that delivers less than 5 % now counts as worse than any number, so such a comparison passes. See Epic 04.)

Verified with a gate file containing only G3 and G5: `FAIL G3 ... teleop_p95_ms median 136.894 <= 400; ... teleop_p95_ms: NaN` and `FAIL G5 ... video_stall_pct median 51.5747 <= 10`, `GATES: 0/2 PASSED`.

**G5 (tuned video stall ≤ 10 % and below baseline at c04): FAIL.** Tuned median 51.57 % (41.40 / 56.99 / 51.57) and baseline 73.17 % (77.71 / 70.54 / 73.17): tuned halves the stalls but does not reach the 10 % absolute target. The relative half of G5 passes. The numbers are on the committed `pattern=ball` source (Epic 06 issue #89, the richer source, was still open when these runs were made); they are contended and indicative.

**Other observations (not part of this issue's verdicts).** The c03 tuned telemetry delivery median is 0.713 (0.517 / 0.787 / 0.713), below G4's 0.75 in these contended runs. Tuned c03 has 0–4 Zenoh reconnects and 0–1 failsafe trips per cell at 20 % loss, consistent with the 10 s lease and the best-effort heartbeat; baseline has none because it runs everything over one reliable TCP stream (which is why its teleop RTT is seconds). Science CRC failures are zero in every tuned cell.

## Key decisions and reasoning

- The renderer edits the committed tuned file in place rather than regenerating it from the baseline, so later transport keys survive `make configs`; the marked block keeps the diff reviewable and idempotent.
- Link selection uses Zenoh's reliability metadata (`rel=1`/`rel=0`), not disjoint priority ranges: every priority used by a class is then reachable on the correct transport, and reliability is the property that decides the TCP/UDP split.
- The 32 KiB send buffer bounds the kernel queue to about two video frames at 800 kbit/s. Without it the socket buffer can hold seconds of video, which is exactly the head-of-line problem the priority experiment measured.
- The blackout start is stamped when the base egress is impaired, not after both `tc` readbacks; otherwise a slow readback makes the watchdog event appear to predate the blackout even though it is the correct reaction.
- `bypass-check` refuses to apply on a stale heartbeat or an already-engaged failsafe. Under CPU starvation this turns a meaningless measurement into a clear `ERROR:` instead of a false failure or pass.

## Interfaces for future epics

- The `qos.publication` block is generated from `qos_profiles.yaml` and `topics.yaml`; adding a class or topic needs no renderer change, and the baseline file remains the stock reference.
- `endpoints.yaml` is the place for future link metadata; `transport/unicast/max_links`, the lease/keep-alive and the 5 s timeouts are tuned in both JSON5 files.
- `bypass.json` is the input to gate G9, and its fields are fixed because the gate reads them by name (`blackout_delivered`, `failsafe_ms`, `rearm_ms`, `t_blackout_start_ns`, `t_blackout_end_ns`, `passed`); `configs/sweeps/bypass.yaml` is its single source of duration and loss.
- `test_topology.py`'s profile fixture starts either profile with a unique project and run directory and always tears down, so later topology checks can be added without touching the frozen conftest.

## Deviations from the plan

- #94 (TCP + UDP links) was implemented before #93 (priority proof). The priority experiment on the TCP-only profile is inconclusive because TCP head-of-line blocking dominates; the transport split had to exist before the proof could be meaningful.
- The priority experiment was measured at 800 and 300 kbit/s; the issue's 800 kbit/s example was too weakly contended on this host for a stable ordering, so the test asserts the loaded configuration and the 800 kbit/s operational gate, and the measured comparison is recorded above. No fallback step (b) or (c) was needed: the primary multi-link architecture is the implemented design.
- The gate-condition table is from the committed `pattern=ball` video source because #89 had not merged at measurement time; the numbers are marked indicative and contended, and the audit's uncontended rerun should replace them for any published claim.

## Known limitations and deferred items

- G5's absolute ≤ 10 % stall target is not met at 5 % loss on the current video source and loss behaviour; the tuned profile halves the baseline stall rate. This is a real result, not a gate relaxation; the richer source (#89) and the ABR follow-up (#98/#99) are the next levers.
- (Out of date since the rule changed, see the note at G3.) G3's baseline comparison is NaN in two of three reps because baseline TCP collapses below the 5 % delivery floor at 20 % loss. The gate's NaN rule keeps it red even though the tuned side is two orders of magnitude better where both are measurable; an uncontended rerun cannot change the baseline's undefined latency unless it happens to deliver above 5 % in all reps.
- G4's telemetry delivery is below 0.75 in the contended c03 runs (0.713 median); an uncontended rerun is required before treating it as a profile regression.
- The priority effect is loaded and configured but not separately measurable in end-to-end latency on this emulation; the finding and all run numbers are documented above rather than hidden in a flaky assertion.
- The relay impairment backend remains unimplemented because netem is available on the development machine; every result here is `backend: netem` and emulated.
- The cells behind these tables are not published; the Epic 07 full sweep produces `results/published/` with the same matrix contract.

## Correction note: tuned video re-measured after the source and keyframe work

The gate-condition table above was measured on the `pattern=ball` source and is indicative. An earlier rerun on a quiet machine, whose files are not in the repository either, gave tuned `video_stall_pct` 44.1 % at `c04_l5_d100_r800` (baseline 76.6 %) and 77 % at `c01_l5_d100`, with the tuned video target pinned to the 150 kbit/s floor because the ball content never reached 0.9 x target.

After that, the source was replaced with scrolling SMPTE bars, receiver-driven keyframe requests were added, and the tuned profile got a 10-frame keyframe interval. Re-measured tuned medians over three reps (`configs/sweeps/quick.yaml`, 5 s warm-up, 30 s window, host load average 6-17, every cell marked contended):

| condition | stall % (median; per-rep) | displayable fps | mean bitrate kbit/s | teleop p95 ms |
|---|---|---|---|---|
| c04_l5_d100_r800 | 19.9 (21.0 / 19.9 / 11.7) | 3.6 | 542 | 127 |
| c01_l5_d100 | 56.9 (75.5 / 42.0 / 56.9) | 3.1 | 438 | 105 |
| c03_l20_d100_r2000 | 65.8 (65.8 / 1.6 / 66.8) | 1.8 | 438 | 126 |

The same cells for the pre-#120 configuration measured 25.3 % at c04 and 76.2 % at c01, so the keyframe-interval change is directionally better in both conditions but the per-rep ranges overlap; a Zenoh `express` variant measured 24.1 % / 72.9 % and was reverted as inside the noise.

Still above G5's 10 %: the ABR's 2000 kbit/s start (500 kbit/s today) and 3 s hold after each decrease mean the 30 s window is dominated by the transient (frames at 2000 kbit/s are 12-15 network packets, so 5 % packet loss becomes about 50 % frame loss until the target falls). At the settled 150-200 kbit/s floor, 5 % loss measured 9.4-16.3 % stall and 12.1-12.8 displayable fps. G5's absolute target remains red. No bitrate rule can repair a lost packet, so it takes either forward error correction, planned for Phase 2, or a different target. That is a decision about scope, not a defect to tune away.

The variants behind the final configuration and the per-rep numbers are in PR #138.

## Later note (24 December 2026): the session now outlives a slow reliable push

"How it works" above gives the values as they were first tuned. Two of them changed on 23 October, in both tuned Zenoh files:

- **The transport waits 60 s for a blocked reliable message** (`wait_before_close: 60000000`, in microseconds) before it closes the session. The stock router waits 5 s. With real video at 20 % loss and a 2000 kbit/s cap, a science sample could sit in the link queue for longer than that; the router then closed the session, and every class lost data until it had reconnected.
- **The link lease is 60 s with four keep-alives per lease**, one every 15 s. It was 10 s. With the shorter lease the peer could declare the link dead before the longer wait above had run out.

`tests/integration/test_session_stability.py` guards this: 60 s of that load without a lost session, at least 75 % of telemetry delivered, and every failsafe re-armed within 3 s. The failsafe itself does not depend on the lease: the rover stops after 500 ms without a heartbeat.

Two limits follow from this:

- "TCP head-of-line blocking cannot stall control traffic" above holds for teleop and the heartbeat, which use UDP. **It does not hold for an operator's e-stop.** `/rl/estop/cmd` is reliable, so it uses TCP and can wait behind a stalled stream while heartbeats still arrive and keep the failsafe from engaging. In recordings from October at 20 % loss, the e-stop state that the base repeats every second was missing for up to 19.8 s that way.
- No lost session in a 30 s measurement no longer shows that the link was healthy, because neither timer can run out in that time.
