# Epic 13: Trace-driven sweeps

**Status, 24 December 2026: built and tested, not measured yet.** No sweep over traces has been run on a quiet machine, and `results/published-realism/` doesn't exist. This document says how the numbers will be made and has none of them.

## Goal

Answer one question: **does a sweep under fixed conditions predict what happens on a link that keeps changing?** And check that the tuned profile and the failsafe hold on such a link too.

The changing links are phone-network traces, rescaled, and modelled drives. They are not recordings of a rover's radio; see [Epic 12](epic-12-traces-and-channel-models.md).

## How it works

```bash
uv run rover-link traces fetch --offline
uv run rover-link sweep configs/sweeps/realism_quick.yaml --out results/realism_quick
uv run rover-link analyze results/realism_quick
uv run rover-link gate results/realism_quick --gates configs/gates/phase4.yaml
uv run rover-link report results/realism_quick --compare results/published
```

The last command needs an analysed static sweep to compare with. It comes after `analyze`, because both write `report.md`.

### The player

`docker/compose.trace.yaml` adds two small containers, one beside each side. Each shares the network of its side and runs `rl-trace-player`, which applies one step of the schedule after the other with `tc`. It logs what was asked, what `tc` reported afterwards and how late the step was. A late step is applied at once.

`netem` does delay and loss. The rate is an `htb` class below it, with a queue that counts waiting bytes, as many as in a fixed condition.

**Why not `tbf`, as in the fixed conditions.** Every change of a `tbf` fills its bucket again, so a rate that changes often lets too much through. Share of the rate that passed, with a sender that asks for 1.5 times as much:

| Rate, packets | `tbf`, left alone | `tbf`, changed 10 times a second | `htb`, changed 10 times a second |
|---|---|---|---|
| 200 kbit/s, 150 bytes | 100 % | 157 % | 100 % |
| 200 kbit/s, 1200 bytes | 100 % | 135 % | 100 % |
| 1000 kbit/s, 150 bytes | 99 % | 109 % | 99 % |
| 4000 kbit/s, 150 bytes | 97 % | 99 % | 97 % |

This was measured on a dummy interface on a busy machine. It is the reason for a choice, not a result about the link. Changed ten times a second, `htb` lets through what `tbf` does when left alone, and both have the same number of bytes in the queue. So a trace run and a fixed condition can be compared.

**Do ten changes a second harm the packets in the queue?** No. `tests/integration/test_trace_player_tc.py` numbers every packet and accounts for each: a change of rate or loss makes none vanish and moves none. Only a shorter delay lets packets overtake each other, and no schedule here changes the delay.

### Keeping the schedule from the nodes

The rover and base must not be able to read what is about to happen to their link:

- A schedule is mounted into the two players only. It lies in `schedules/` while a stack runs, and moves to the results when the stack is down.
- `configs/` is mounted into both nodes' containers and says when a scenario's outage comes. An empty folder covers `configs/scenarios` there.
- A results folder inside `runs/` or `configs/` is refused.
- `test_player_no_ground_truth_leak` reads the rendered compose file and fails if a mount or a variable leads to either.
- The rover knows the seed of the run. The shadowing and fading of a scenario need a second seed, which is in the scenario's file, so the nodes can't work them out.

### A cell

A matrix with `kind: realism` runs each trace and scenario with the same code as a fixed condition, so warm-up, recording and stored files are the same. Step 0 is in place during the warm-up. In a scenario the drive starts when measuring starts, and with both profiles the link monitors take the signal strength they report from the channel model ([Epic 12](epic-12-traces-and-channel-models.md), limits). A step that wasn't applied, measuring that began more than 50 ms off step 0, or a drive that started more than 250 ms off fails the cell. A late player doesn't fail it, but its log says so, and a gate judges that. A cell counts as finished only when its schedule is stored with it.

The profiles take turns within each repetition, as in the static sweep. Otherwise a machine that slowly gets busier would look like a difference between them.

A trace that begins inside an outage is refused, because the link would be dead during the whole warm-up. Two of the twelve do, so they start 1 s and 3 s later.

`realism_plan.json` in the results folder lists every run the sweeps into it were asked for.

| Sweep | What | Runs |
|---|---|---|
| `realism_quick.yaml` | two synthetic and two Raca traces, two scenarios; works offline | 12 |
| `realism.yaml` | twelve recorded traces, three scenarios, three repetitions | 90 |
| `realism_ranges.yaml` | four of those traces at half and at twice the range, three repetitions | 48 |

### Analysis

`gate` and `report --compare` write two files next to `summary.csv`:

- `summary_realism.csv`: a row per cell with the columns of `summary.csv`, plus the trace, how it moved, the scaling, the player's verdict and lateness, the outages and what the failsafe did in them. Loss, delay and rate are averages over the run. In `summary.csv` they are only those of the first step, so don't use that file for these cells.
- `windows_realism.csv`: a row for every ten seconds, with the average link and what was measured.

What nobody logged stays empty and isn't counted as good or bad: without `video_rx.jsonl` there is no stall, and without `estop_events.jsonl` no verdict on the failsafe. The report names such runs, and the gates that need the number fail.

### The predictor

For every ten seconds of a run, `realism/predictor.py` looks up the nearest condition of the static sweep. What was measured there is the prediction for teleop p95 and video stall. "Near" is counted in steps of the static sweep: ten points of loss, one doubling of the rate, one doubling of the delay.

`report.md` gives the mean error for each profile, for all windows and for those without an outage, a table per trace and scenario, and a plot of predicted against measured. The same tables follow for the other scaling ranges, over the traces played at all of them.

### Gates

`configs/gates/phase4.yaml` was written before anything was measured:

| Gate | Passes when |
|---|---|
| R1 | tuned teleop p95 is below baseline on at least 80 % of traces and scenarios |
| R2 | the failsafe engages in every outage of a second or more, and both profiles had one |
| R3 | the failsafe never engages without a reason: an outage in the second before, or at least 50 % loss while the missing heartbeats were sent |
| R4 | every planned run is there, kept to its schedule, has confirmed settings and complete recordings, and ran on a quiet machine |

The error of the prediction is reported and not judged. A large one would be an answer too.

## Key decisions and reasoning

- **The static sweep and the trace runs must share one meaning of the queue and one way of recording.** Static numbers from before the queue change of 24 December 2026 ([Epic 04](epic-04-harness-analysis.md)) don't compare with trace runs, and neither do those from when the recording itself sent pictures over the link. The published pair has to be measured after both fixes.
- **An outage is predicted from something milder.** The static sweep stops at 40 % loss. That is part of the answer, so it isn't corrected; windows with an outage are also reported separately.
- **Nothing to judge is a failure.** R2 fails when a profile had no long outage, a planned trace without results for both profiles counts against R1, and R4 names every run that is missing. Without the plan the gates don't run at all.
- **R3 may fail by chance.** The rover stops when five heartbeats in a row are lost, and below 50 % loss that needs no outage. Calculated from the schedules for seed 42, with independent losses, one heartbeat every 100 ms. When in a step the heartbeats go out isn't fixed, so the table gives the lowest and the highest of four timings (0, 25, 50 and 75 ms after a step begins):

  | Chance of an unexplained stop | Each heartbeat sent once | Sent twice |
  |---|---|---|
  | one run of `out_and_back_600m` | 12 to 34 % | 0.1 to 1.3 % |
  | one run of `ridge_occlusion` | 18 to 25 % | 0.3 to 0.5 % |
  | one run of `crater_descent` | 20 to 21 % | 0.4 % |
  | one run of `raca-bus-1` | 4 % | 0.1 % |
  | any run of `realism.yaml` | 97 % to over 99 % | 5 to 13 % |

  The other traces stay at 0.1 % or less for each run. The gate stays as it is, because an unneeded stop is a real fault.

## Known limitations

- How late the player applies its steps hasn't been measured on a quiet machine. A run in which more than 2 % of the steps are over 50 ms late is invalid.
- `netem`'s randomness can't be seeded. The schedule repeats exactly, the lost packets don't.
- Every change of delay or loss ends the burst that bursty loss is in. Steps that change either must be much longer than the bursts. No schedule here has bursty steps.
- The predictor ignores burst length, because the summary of a sweep doesn't have it.
- The rate of a download says what it got, not what the link could carry.
- The check that the nodes can't see the schedule compares paths only. Cells run in folders with neutral names such as `cell001`, so a trace's name doesn't reach the nodes. A scenario's name does, because its drive is called the same and the driver needs that name to pick the drive. Nothing else reads it, and the scenario's file is hidden from the nodes.
