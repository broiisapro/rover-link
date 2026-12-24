SHELL := /bin/bash

-include .env
export

RL_IMAGE ?= rover-link:dev
RL_NAV_IMAGE ?= rover-link:nav
RL_BUILDER ?=
RL_DOCKER_RUN_OPTS ?=
COMPOSE := docker compose --project-directory . -f docker/compose.yaml

.PHONY: image image-nav configs test-host test-ros test-integration test-nav viewer demo-live sweep-quick sweep-full lint fmt

image:
	@if [ -n "$(RL_BUILDER)" ]; then \
		docker buildx build --builder $(RL_BUILDER) --load --platform linux/arm64 -f docker/Dockerfile -t $(RL_IMAGE) .; \
	else \
		docker build --platform linux/arm64 -f docker/Dockerfile -t $(RL_IMAGE) .; \
	fi

# The main image plus Nav2. It has to find $(RL_IMAGE) among the local images,
# which a builder that runs in its own container (RL_BUILDER) cannot do.
image-nav: image
	docker build --platform linux/arm64 --build-arg BASE_IMAGE=$(RL_IMAGE) -f docker/Dockerfile.nav -t $(RL_NAV_IMAGE) .

configs:
	uv run python -m rover_link_harness.render_zenoh

test-host:
	uv run pytest harness/tests -q

test-ros: image
	docker run --rm --platform linux/arm64 $(RL_DOCKER_RUN_OPTS) $(RL_IMAGE) /opt/rl/test-ros.sh

test-integration:
	uv run pytest tests/integration -m docker -q

test-nav:
	uv run pytest tests/integration -m nav -q

viewer:
	uv run rerun

demo-live:
	RL_RERUN_MODE=both uv run rover-link demo --duration 90 --rrd results/demo-live.rrd

sweep-quick:
	uv run rover-link sweep configs/sweeps/quick.yaml --out results/quick

sweep-full:
	uv run rover-link sweep configs/sweeps/full.yaml --out results/full --reps 3 --resume

lint:
	uv run ruff check . && uv run ruff format --check .

fmt:
	uv run ruff format . && uv run ruff check --fix .
