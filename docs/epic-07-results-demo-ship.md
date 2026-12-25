# Epic 07 — Results, demo and release

**Status, 24 December 2026: the tools are ready, the numbers are still to come.** `results/published/` doesn't exist yet, the results block in the README says so, and there is no release. This document says how both will be made.

## Goal

Publish one set of results that anyone can trace and repeat, show it in the README and on a demo page, and tag the version that made it.

## What ships

- **The published set**, `results/published/`: `summary.csv` with every cell, `report.md`, `meta.json`, three plots and the bypass check.
- **The README results block**: the resume line and a table, generated from that set.
- **The demo page** on GitHub Pages: the same table and plots, and the recorded demo in the hosted Rerun viewer.
- **`scripts/dod/phase1.sh`**: runs the definition of done of phase 1 on a fresh clone and prints PASS or FAIL for each step.
- **`scripts/quiet-session.sh`**: runs a list of measurements unattended, on a fresh clone and a quiet machine.
- **A tag**, `v1.0.0`, on the commit that contains all of this.

## How it works

**1. Measure.** `configs/sweeps/full.yaml` has 17 conditions. With both profiles and 3 repetitions that makes 102 cells of 60 s.

```bash
uv run rover-link bypass-check --out results/full/bypass.json
RL_WAIT_QUIET=5 uv run rover-link sweep configs/sweeps/full.yaml --out results/full --reps 3
uv run rover-link analyze results/full
```

An interrupted sweep continues with `--resume` under the rules in the sweep note of [Epic 04](epic-04-harness-analysis.md).

**2. Publish.**

```bash
uv run python -m rover_link_harness.publish publish results/full results/published
uv run python -m rover_link_harness.publish readme results/published README.md
```

`publish` refuses a set with a contended cell, a cell whose impairment was not read back as asked, a cell without a complete recording, a missing cell, a cell whose link settings or times are not those of the sweep file, cells from more than one commit, image, backend or seed or from an unknown one, fewer than 3 repetitions, or run counts that disagree with its own `meta.json`. It also refuses a bypass check that did not pass, ran on a busy machine, or belongs to another commit or image; a column that says nothing counts as a no. A set that was analyzed before 24 December 2026 has to be analyzed again, because its `meta.json` lacks what these checks read. `readme` rewrites only the text between the two result markers; with `--check` it writes nothing and fails when the block is out of date.

**3. Show.** The Pages workflow is started by hand. It builds the page from the committed set. Its input `rrd_url` is the address of the demo recording, which the workflow copies next to the page as `demo.rrd`. Without that input the page is deployed, but the viewer on it stays empty.

**4. Check and tag.** `scripts/dod/phase1.sh` runs on a fresh clone of `main`. The tag follows only when every step says PASS.

## Key decisions and reasoning

- **No number is typed.** The README block, the page and the resume line all come from the published files, so they can't disagree.
- **One sweep, not the best of several.** The set is one complete sweep. Cells are repeated only for reasons known before looking at the result: an interruption, a failure, or a busy machine.
- **A failed gate is published.** The limits in `configs/gates/phase1.yaml` were set before the measurement and don't move to fit it.
- **A busy machine doesn't count.** On a loaded machine the containers wait for the processor, and that looks like a bad link.

## Release checklist

- [x] The repository is public (24 December 2026).
- [ ] `results/published/` comes from `full.yaml` with `--reps 3`, and `contended` is false in every row.
- [ ] The README shows the demo GIF, a plot and the generated results block, and `publish readme --check` passes.
- [ ] `uv run rover-link report results/published --resume-line` prints the line that the README has.
- [ ] CI is green on GitHub's own runners for the commit to be tagged.
- [ ] The demo page is deployed with a recording, and `curl -sI https://broiisapro.github.io/rover-link/demo.rrd` answers 200.
- [ ] The recording plays in the viewer on that page, checked in a browser.
- [ ] `scripts/dod/phase1.sh` says PASS for every step.
- [ ] The tag `v1.0.0` is on that commit.

## Interfaces for future epics

- Later phases add their own gate files and sweeps and publish through the same two commands; `--matrix` names the sweep that a set must cover.
- The page and the README read only `results/published/`. Whatever replaces that folder replaces the numbers in both.

## Known limitations and deferred items

- Everything is emulated on one computer. No result here is a field test.
- `publish` was tried on made-up sample data only. The first real set is still to come.
- The definition of done includes gates that the October audits did not pass; whether they pass now is not known until the sweep has run.
- The README has no GIF and no plot yet.
