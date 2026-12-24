# Epic 08 — Two radios and failover

**Status: 24 December 2026.** Built and shown to work on running stacks. How fast and how reliable it is has not been measured yet; see [Still to be measured](#still-to-be-measured).

## Goal

Keep the rover in control, and keep some picture, when its fast radio is lost. The rover has two radios:

| Radio | Stands for | Rate in the failover sweep |
|---|---|---|
| `radio900` | a slow long-range radio for control | 250 kbit/s, 30 ms |
| `radio24` | a fast short-range radio for video and science | 10 Mbit/s, 5 ms |

Both are emulated: two Docker networks between the rover and base containers, with `tc netem` on each interface. There is no radio hardware.

Everything here applies to the profile `tuned-dual`. The profiles with one radio behave as before.

## Which traffic uses which radio

| Radio | Traffic | Budget |
|---|---|---|
| `radio900` | e-stop and heartbeat, driving, telemetry, link reports, small pictures | 250 kbit/s, of which 145 are set aside |
| `radio24` | full video, science | measured while it runs |

- **The priority decides the radio.** Zenoh sends a message over the link that carries its priority. `configs/profiles/tuned-dual/endpoints.yaml` gives priorities 1 to 5 to `radio900` and 6 and 7 to `radio24`, and `qos_profiles.yaml` gives each class its priority.
- **Each radio has its own budget** (`budget.yaml`). A full or dead `radio24` cannot take anything from the control classes, because they are not on it.
- **Science may be dropped on this profile.** The router waits for a message that must not be dropped, and everything else waits with it: with `radio24` dead, the e-stop on `radio900` stopped as well.

## How failover works

1. **Probes.** Ten times a second the rover sends a probe over each radio, and the base answers over the same one (`link_monitor/radio_health.py`).
2. **Verdict.** A radio is down when no answer came for `radio_outage_ms` (600), and up after three answers in a row. `RadioHealth` says so five times a second.
3. **An answer counts only if that radio carried it** (`radio_interface.py`). About 60 s into an outage Zenoh gives up the dead link and sends everything over the other radio, probes included. So the monitor also checks that the radio's own network interface sent and received enough bytes. If it cannot tell, the radio counts as down.
4. **Down: small pictures.** The governor publishes `VideoMode(thumbnail)` on `/rl/video/mode` (`link_governor/failover.py`). The encoder pauses full video and sends 160x120 pictures, 2 a second and at most 60 kbit/s, over `radio900`. Science pauses too: its rate drops to 1 kbit/s, so samples neither pile up nor move to the control radio.
5. **Up: full video.** After `recover_hold_ms` (1000) of unbroken health the governor publishes `VideoMode(full)`, and the encoder starts with a keyframe.

Some details matter in practice:

- **A radio that keeps failing does not make the video switch back and forth.** If it fails within 10 s of a return, the next return takes twice as long, up to eight times.
- **Waiting for the base at the start is not an outage.** Until `radio24` has answered once, it counts as lost only if `radio900` has been up for a while.
- **A restart does not change the picture.** `RadioHealth` says when a radio last answered. A governor that restarts during an outage reads there that the radio is lost. It waits for that report, at most 3 s, before its first `VideoMode`. A link monitor that restarts reports both radios down, but without an answer yet, which is no outage.
- **No health reports, no full video.** If the link monitor stops, nobody would notice an outage. After 3 s the governor switches to small pictures: too little video costs quality, full video on the control radio can cost control of the rover.
- **The bitrate survives the outage.** The capacity estimate and the target keep their values until 2.5 s after the return, because the receiver reports still contain the pause.
- **A silent `radio900` does not cut the video.** The receiver reports travel over it, so without them the governor keeps its rates while `radio24` is up.
- **The governor never sees the emulator's settings.** `test_governor_has_no_ground_truth` checks that for every module.

## Settings

| Setting | Default | File |
|---|---|---|
| `radio_outage_ms` | 600 | `ros_ws/src/link_monitor/config/params.yaml` |
| `recover_hold_ms` | 1000 | `ros_ws/src/link_governor/config/params.yaml` |
| budgets per radio | see above | `configs/profiles/tuned-dual/budget.yaml` |

A shorter `radio_outage_ms` reacts sooner, but a few lost probes in a row then look like an outage.

## Try it

Start and stop a stack with two radios:

```bash
make image
uv run rover-link up --profile tuned-dual
uv run rover-link status
uv run rover-link down
```

Check health and failover on a stack, about 3 minutes:

```bash
uv run pytest tests/integration/test_radio_health.py tests/integration/test_failover.py -m docker -q
```

Run the failover sweep and its gates, about 6 minutes of measuring:

```bash
uv run rover-link sweep configs/sweeps/failover.yaml --out results/failover --reps 3
uv run rover-link analyze results/failover
uv run rover-link gate results/failover --gates configs/gates/phase2_failover.yaml
```

Each run logs what happened on the rover's side: `radio_health.jsonl` holds the verdicts, `video_mode.jsonl` each change of mode with its reason.

## Metrics and gates

The sweep cuts `radio24` for 5 s, once on clean radios and once with normal loss, and writes `summary_phase2.csv`. The columns are explained in `harness/rover_link_harness/failover.py`.

| Gate | Column | Limit |
|---|---|---|
| F1 | `failover_ms`: outage to the first small picture | at most 2000, in every repetition |
| F2 | `recovery_ms`: end of the outage to the first full picture | at most 3000, in every repetition |
| F3 | `teleop_p95_ratio`: driving delay during the outage against before | at most 1.2, median |
| F3 | `teleop_delivery_outage`: driving commands that arrived during the outage | at least 0.95, median |
| F3 | `failsafe_trips`: times the rover stopped by itself | 0, in every repetition |
| F4 | `video_radio24_pct`: video that used `radio24` while both worked | at least 95, median |
| F5, F6, F7 | conditions read back, recordings complete, machine quiet | all |

`test_failover.py` checks the same switch with looser limits (2.5 s and 3.5 s), with `radio900` held to its 250 kbit/s. It shows that failover works; the sweep measures how well.

## Key decisions and reasoning

- **Health needs an answer.** What the rover still receives proves nothing, because a link can work in one direction only.
- **Fast down, slow up.** The monitor has already waited 600 ms before it says down. Coming back too early costs more than coming back a second later.
- **Small pictures come from a second encoder that always runs.** Starting one during an outage would take time when there is none.
- **Stop at the source.** Zenoh has no rule that keeps video off the control radio once the other link is gone, so the rover must not send it.

## Known limits

- **A dead `radio900` stops the rover for about a minute.** Its own failsafe stops it after 500 ms without a heartbeat. Zenoh moves control to `radio24` only once it has given up the dead link, which took 50 to 65 s in tests.
- **Science is not caught up.** Samples due during an outage are delayed or lost.
- **Only the rover judges the radios.** With the way back dead, no health message reaches the base, so a reader there has to check the age of the last one.
- **Two networks on one machine share its load.** A busy machine delays both radios at once, which real radios would not do.

## Still to be measured

All of this waits for a quiet machine; runs on shared or busy ones only show that it works.

- The four numbers behind gates F1 to F4.
- Driving delay in the moment of the switch.
- Outages that follow each other closely, on a stack. So far only tests with a simulated clock cover them.
