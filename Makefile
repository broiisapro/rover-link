SHELL := /bin/bash

-include .env
export

RL_IMAGE ?= rover-link:dev
RL_BUILDER ?=
RL_DOCKER_RUN_OPTS ?=
COMPOSE := docker compose --project-directory . -f docker/compose.yaml

.PHONY: image configs test-host test-ros test-integration viewer demo-live sweep-quick sweep-full lint fmt

image:
	@if [ -n "$(RL_BUILDER)" ]; then \
		docker buildx build --builder $(RL_BUILDER) --load --platform linux/arm64 -f docker/Dockerfile -t $(RL_IMAGE) .; \
	else \
		docker build --platform linux/arm64 -f docker/Dockerfile -t $(RL_IMAGE) .; \
	fi

configs:
	uv run python -m rover_link_harness.render_zenoh

test-host:
	uv run pytest harness/tests -q

test-ros: image
	docker run --rm --platform linux/arm64 $(RL_DOCKER_RUN_OPTS) $(RL_IMAGE) /opt/rl/test-ros.sh

test-integration:
	uv run pytest tests/integration -m docker -q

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
