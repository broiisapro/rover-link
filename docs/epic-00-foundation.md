# Epic 00 — Foundation

## Goal

Create every shared file and freeze every contract before parallel work starts, so that each later piece of work only touches its own directories: the host toolchain and CLI skeleton, a container image with every Phase 1 package, all ROS packages with stub nodes, the final messages, topic table, event schemas and impairment protocol, a CI workflow, and a real check of whether `tc netem` works on the development machine.

## How it works

- **Host side.** `pyproject.toml` and `uv.lock` pin every Phase 1 host dependency (Python 3.12, `rerun-sdk==0.39.0`). The `rover-link` CLI exposes all 14 subcommands; each one dispatches to `rover_link_harness.<module>.main(**options)`, and a module that is missing or raises `NotImplementedError` makes the command print `ERROR: NOT IMPLEMENTED: <subcommand>` and exit 2. `schemas.py` defines every JSONL stream, `condition.json` and the 26-column summary row; `impair/base.py` defines the backend protocol; `metrics.py` holds the metric signatures with the measurement rules in their docstrings.
- **Fixtures.** `harness/tests/fixtures/cell_known/` is a hand-built 30 s measurement cell whose answers are known by construction (`expected.json` explains each value). `harness/tests/fixtures/tc/` holds `tc -j qdisc show` output recorded on the development machine.
- **Container side.** One `linux/arm64` image, pinned by digest to `ros:jazzy-ros-base-noble`, installs every Phase 1 apt package in one layer, records installed versions in `/opt/rl/dpkg.txt` and `/opt/rl/pip.txt`, and builds the ROS workspace at image build time. `ros2` works directly in `docker compose exec` through a small wrapper.
- **ROS packages.** `rover_link_msgs` holds the twelve messages. `rover_link_common` provides `TopicClass`, the topic table loader, `qos.profile_for` (the only place a QoS profile is built), the wall-clock event writer, a byte counter and the budget signatures. Every node of both launch files exists and, until its real body lands, publishes placeholder messages at 1 Hz on the topics it owns, which already exercises discovery and the radio path.
- **Topology.** `docker compose --project-directory . -f docker/compose.yaml` starts `rover` (only on the internal `radio` network) and `base` (`radio` + `ground`). Each container runs its own Zenoh router; nodes are clients of the local router; scouting is off; the base router connects to the rover router, so the router link is the only path across the radio. The entrypoint builds the router's endpoints from `configs/profiles/<profile>/endpoints.yaml`, and `/opt/rl/ready.sh` waits until every subscribed topic has delivered a message.
- **CI.** `host-tests`, `ros-build-test` and `integration-smoke` run on GitHub's own ARM64 machines for every pull request and every push to `main`. (This epic first used a self-hosted runner; that ended when the repository became public.)

## Key decisions and reasoning

- rmw_zenoh is taken from the main ROS apt repository (0.2.11, bundled Zenoh 1.8.0) rather than the staging repository's 0.2.12: released binaries, and every configuration key the tuned profile needs is already present.
- The base image is pinned by its arm64 manifest digest so it can never resolve to another architecture.
- Each container writes its event streams under `$RL_RUN_DIR/<side>/`, so no file is written by two containers through the bind mount.
- Configuration files are both baked into the image (defaults for tests) and bind-mounted read-only (profile edits need no rebuild).
- Measurement uses wall-clock `time.time_ns()` only; one-way latency is valid because both containers share one kernel clock.

## Interfaces for future epics

- Messages (`rover_link_msgs`), `configs/topics.yaml` (17 topics with publisher node and subscribing sides), `schemas.py`, `impair/base.py`, the metric signatures, the launch files and node list, and the CLI dispatch are frozen; changes go through a single scheduled interface change.
- Nodes obtain QoS only from `profile_for(cls, profile, topic=None)` and stream paths only from `events.stream_path(name)`.
- Per-node parameters live in each package's `config/params.yaml`.

## Deviations from the plan

- Compose is always run with `--project-directory .` from the repository root so the root `.env` and relative paths apply.
- The netem probe prints `netem: available` or `netem: unavailable` on its first line and the detail on the second. The userspace relay that was planned for kernels without netem was never built.
- `qos_profiles.yaml` supports per-topic overrides (needed for the e-stop heartbeat).
- The CI integration job runs in parallel across runners with per-run project names instead of one global queue.

## Known limitations and deferred items

- The Zenoh session-event log patterns used by the entrypoint are provisional and are re-checked in Epic 06.
- The tuned profile's Zenoh files are still stock copies; Epic 06 tunes them.
- Probe result on the development machine (Apple M5, Docker Desktop, kernel 6.12.76-linuxkit): **netem available**. A 100 ms egress delay raised ping RTT from about 0.5 ms to about 104 ms; Gilbert–Elliott loss and normal-distribution jitter were accepted.

## Note, 24 December 2026

The image now pins rmw_zenoh 0.2.13 (Zenoh 1.10.1). Until then the version was not pinned, so new images had already moved on from the 0.2.11 named above while the baseline profile still held the stock files of 0.2.11. The October measurements were made with 0.2.11.

## Later note (24 December 2026): what has grown since

The text above describes the first version. Today:

- The CLI has 16 commands, not 14.
- `rover_link_msgs` has 19 messages, not twelve, and `configs/topics.yaml` has 27 topics, not 17. `docs/architecture.md` lists them all.
- The log patterns in the start script are checked against rmw_zenoh 0.2.13 and are no longer provisional.
- The Zenoh files of the tuned profile are tuned. Only `baseline` holds stock copies.

## Later note (24 December 2026): where CI runs

The self-hosted macOS runners are gone. `host-tests`, `ros-build-test` and `integration-smoke` now run on GitHub's `ubuntu-24.04-arm` machines for every pull request that is ready for review, for every push to `main`, and by hand. Three machines share the integration tests, dealt out by `.github/integration-tests.sh`. The tests that need the image with Nav2 run once a week in `regression.yml`. They run side by side. A small job, `changes`, looks first at what a pull request touches; if it is only documents, the other jobs skip the image and the stack. The last job, `required`, passes only when all four did. `runs/` is kept in the repository because Docker on Linux creates a missing mount source as root, and the harness could then not write into it.
