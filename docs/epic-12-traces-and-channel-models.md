# Epic 12: Traces and channel models

**Status, 24 December 2026: built and tested, nothing measured with it yet.** This document says where the changing links come from. [Epic 13](epic-13-trace-driven-sweeps.md) says how a run follows them and how the results are judged.

## Goal

The sweeps of phase 1 hold the link still: one loss, one delay and one rate for a whole run. A real link changes all the time. This epic provides links that change, from two kinds of source:

- **recorded traces** of public phone networks, rescaled to the range the emulated link is tested at
- **drives through a modelled radio channel**, with terrain in the way

**Neither is a recording of a rover's radio.** A trace gives realistic ups and downs, not realistic values. The channel models are textbook formulas with round numbers.

## Traces

| Source | Used | Licence | In the repository |
|---|---|---|---|
| Mahimahi cellular traces | six LTE traces from four recordings, all made while driving | not confirmed | no, downloaded when needed |
| Raca et al., "Beyond Throughput" (4G) | six: standing still, on foot, two by car, bus, train | CC BY 4.0 | yes, 0.6 MB |
| Synthetic | two, one of them with outages | Apache-2.0, like the project | made from a fixed seed |

`configs/traces/manifest.yaml` pins each file by SHA-256, with its address, licence and attribution. `configs/traces/ATTRIBUTION.md` has the full references.

```bash
uv run rover-link traces fetch             # downloads and checks every file
uv run rover-link traces fetch --offline   # only the committed and synthetic ones
```

**Reading Mahimahi traces.** Each line is a moment at which one packet of 1500 bytes could leave. Counting them in bins of 100 ms gives the capacity.

**Reading Raca traces.** They have about one row a second, but many rows are two seconds apart. Time therefore comes from the timestamps; counting rows would play the traces about 10 % too fast. A gap repeats the last value for up to 30 s, and a longer one is refused.

## From a trace to a schedule

`traces/schedule.py` turns a trace into steps of delay, loss and rate: one per 100 ms for Mahimahi, one per second for Raca.

- **Rate.** The 5th to 95th percentile of the trace's capacity maps in a straight line onto 200 to 4000 kbit/s. Values outside are clipped.
- **Outages.** A bin without any capacity becomes 100 % loss, whatever the scaling says. Nothing else gets exactly 100 %, so an outage can be recognised from the schedule alone.
- **Loss.** Where a trace has a signal-to-noise ratio, loss comes from a packet-error curve. Otherwise it is 5 %.
- **Delay** is always 100 ms each way. Like the 5 % loss, it is that of the rate conditions in the static sweep, so that the two can be compared.
- **Time zero** is when measuring starts, after the warm-up. A trace shorter than the run starts again.

## Channel models

`channel/models.py` holds the usual chain for a rover that drives away from its base: path loss over distance, shadowing that is correlated over the distance driven, Rician or Rayleigh fading, and a packet-error curve for each modulation. It also has the Gilbert–Elliott model of bursty loss that `netem` runs, and `fit_ge`, which estimates its parameters from a recorded loss sequence.

The file needs only numpy, because the rover uses a copy of it for its simulated signal strength. A test requires the copy to be the same byte for byte.

## Mobility scenarios

A scenario in `configs/scenarios/mobility/` names a scripted drive, a channel and the terrain:

| Scenario | Length | What happens to the link |
|---|---|---|
| `out_and_back_600m` | 316 s | fades slowly to the edge of coverage, 300 m out, and recovers |
| `ridge_occlusion` | 86 s | loses another 20 dB for 40 m: very poor, but never gone |
| `crater_descent` | 91 s | fades, is gone for exactly 6 s, and recovers |

The lengths are those for seed 42.

The planned position gives the signal, and the signal gives rate and loss for every 100 ms. The plan is computed with the rover's own drive and motion code, so the two can't drift apart. It was compared with a 600 m drive recorded from the running stack without impairment: at most 0.11 m off along the route and 0.22 m sideways. The recording is `harness/tests/fixtures/realism/out_and_back_600m_seed42.csv`, and `test_path_matches_the_recorded_drive` repeats the comparison with wider limits.

## Key decisions and reasoning

- **Traces are rescaled and not replayed as they are.** Phone networks often carry more than the link this project is built for: nine of the twelve traces are above 4000 kbit/s for more than half of the time, and there the emulated link would hardly be limited.
- **An outage is never scaled away.** A link that is gone is not a slow link.
- **Unclear licence, no copy.** Nothing says under which terms Mahimahi's recordings may be passed on. A test compares every file in git with their hashes.
- **Excerpts are left out.** Mahimahi's `*-LTE-short` files are pieces of the `*-LTE-driving` ones; using both would count one recording twice. The T-Mobile and the Verizon traces are used in both directions, though (see the limitations).
- **Everything is seeded.** The same seed gives the same drive, and with the seed in the scenario's file the same shadowing and fading.

## Known limitations

- After rescaling, the numbers say nothing about the network a trace came from.
- The six Mahimahi traces come from four recordings. By their names and lengths, `down` and `up` of T-Mobile are the two directions of one drive (both 7.9 minutes), and so are those of Verizon (22.7 and 22.8 minutes). The files don't say so themselves. Each still counts as a trace of its own in the results, so those two drives weigh double: four of the fifteen traces and scenarios.
- A second at zero in a Raca trace may be a lost link or a pause in the recorded download. The files don't tell the two apart, so all of them count as outages.
- No train recording in that dataset stays on LTE. The one used has the largest share, 85 %.
- The packet-error curves are notional. Their order and spacing follow the textbook, their values describe no radio.
- The model of bursty loss isn't in use yet: every schedule gives a plain loss for each step, and nothing calls `fit_ge` outside its tests.
- `fit_ge` can be 12 to 14 % off when it has seen only a few hundred bad periods. A recording whose only outage is at its beginning or end gives a useless long-run loss, and a warning.
- A schedule follows the planned drive on its own clock. If the failsafe stops the rover, the link goes on as planned while the rover is late.
- In a scenario, both link monitors compute the signal strength they report with the scenario's channel model, from the rover's own position. The random numbers are their own and they know nothing of the terrain, because otherwise the rover could tell where its link gets worse. So the signal falls with distance as the link does, but a fade, a ridge or an outage of the link doesn't show in it.
