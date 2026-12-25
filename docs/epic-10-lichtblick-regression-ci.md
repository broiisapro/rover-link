# Epic 10 — Live dashboard and regression runs

## Goal

Two things that need no local setup beyond Docker. A live view of the rover in a browser tab, without installing a viewer. And a weekly check on GitHub's own machines that the tuned profile still beats the stock settings.

## How it works

- **Dashboard.** `docker/compose.foxglove.yaml` adds one container with `foxglove_bridge` next to `base`. It shares the base's network, so it is one more local client of the base's router. The hosted [Lichtblick](https://lichtblick-suite.github.io/lichtblick) web app connects to `ws://localhost:8765`. `dashboards/lichtblick-layout.json` has six panels: trajectory, link quality, message rates, video bitrate, camera picture, and states.
- **Checks for every pull request.** `ci.yml` runs on GitHub's ARM machines: lint and host tests, the ROS tests, all stack tests, then a smoke gate. The gate measures three conditions of the quick sweep and compares them with fixed limits in `configs/gates/ci_smoke.yaml`.
- **Weekly comparison.** `regression.yml` runs every Monday, and by hand. It takes about 30 minutes, too long for every pull request. It measures the whole quick sweep on both profiles, three times each, and applies `configs/gates/regression_hosted.yaml`. The job's page shows the result of every gate. `summary.csv`, `bypass.json` and `gate.txt` can be downloaded. When a run of the stack tests fails, the router logs and all JSONL logs are kept for 14 days as `failed-run-1` to `failed-run-3`, one for each machine.

### Use it

Start a stack with the dashboard:

```bash
uv run rover-link up --profile tuned --compose docker/compose.foxglove.yaml
```

In Lichtblick, open a "Foxglove WebSocket" connection to `ws://localhost:8765` and import the layout file. Stop everything with:

```bash
uv run rover-link down
```

Look at the measurements of a weekly run, here number 51567497107:

```bash
gh run download 51567497107 --name regression-summary --dir results/weekly
uv run rover-link gate results/weekly/results/regression --gates configs/gates/regression_hosted.yaml
```

## Key decisions and reasoning

- **The browser can only look.** By default a page connected to the bridge can also publish, which would include driving commands and the emergency stop. Only the connection graph is switched on.
- **The bridge offers nine topics, not all.** They are the ones the base receives or sends anyway. Any other one would be pulled across the radio just to be looked at, and would change what is being measured. A test found that the bridge also offers the computer's CPU and memory figures by default. That is off too.
- **It is an overlay.** Two stacks cannot share a port, and the bridge would add load to measurements.
- **The weekly gates ask for a direction, not for milliseconds.** GitHub's machines are shared, and absolute numbers move with them. The limits for published numbers stay in `phase1.yaml` and are checked on the development machine.
- **Delay alone is not enough.** Only commands that arrive have a delay, so the gate also asks that at least 60 % of them arrive.
- **Video on the slow link is measured three times and the median counts,** in the smoke gate too. See below for the reason.

## What GitHub's machines can do

These numbers describe the machines and are no results of this project. Results are measured on a computer that does nothing else.

- `tc netem` works on `ubuntu-24.04-arm` without loading a module. All stack tests run there.
- The Docker version there is older than 28.1, so network interfaces cannot be given fixed names. The harness finds a radio by its address.
- The smoke job with all stack tests and three conditions took 16 min 13 s. The weekly run took 30 min 36 s.
- Video on the slow link (800 kbit/s) varies a lot between runs with the same code. Over 33 runs the share of time without a fresh picture was 25 to 48 %, and two further runs had 57 and 59 %. The limit is 50 %, so a single measurement would fail now and then for no reason. The delay of driving commands is steady: at 20 % loss on the tuned profile it was 102 ms in both of two weekly runs.

## Interfaces for future epics

- `docker/compose.foxglove.yaml` and `RL_FOXGLOVE_PORT` for another port. A new topic for the dashboard goes into the whitelist there, and only if the base has it already.
- `configs/gates/regression_hosted.yaml`: gates W1 to W5, in the format of `phase1.yaml`.
- The artifact `regression-summary` of a weekly run.

## Deviations from the plan

- The dashboard has the panels of the recorded view with these differences. Message rates are listed for each topic instead of plotted for each class. The pose arrow is not drawn. The received rate is everything the base receives, not only video. With error correction on, the encoder's target stays empty, because the panel reads it from `/rl/video/frames`.
- The weekly comparison does not run for pull requests. It takes about 30 minutes and is not needed for a merge, so it kept machines from the checks that are. Start it by hand for a change that could move the results: `gh workflow run regression.yml --ref <branch>`.

## Known limitations and deferred items

- Whether the layout looks right has not been checked by a person yet. The tests check that the data arrives and that every panel uses a topic and a field that exist.
- Lichtblick is a web page of its project. If it changes or goes away, the bridge still works with any Foxglove-compatible viewer.
- The weekly run can be started by hand only once its file is on `main`.
- An empty recording is accepted for the baseline at 40 % loss, because sometimes nothing at all arrives there. A recording that is broken for another reason would go unnoticed in that one place.
