#!/bin/bash
# Checks the definition of done of Phase 3: runs its commands in order on a fresh
# clone and compares what they print and write with what is expected.
#
#   scripts/dod/phase3.sh [--dry-run] [--work <folder>]
#
# Works like phase1.sh, where the options, the result file and the exit codes are
# described. The clone needs no .env file. Nav2 comes in an image of its own,
# named like the main one with "-nav" at the end.
#
# shellcheck disable=SC2329 # step() calls check_<name>
set -uo pipefail

# shellcheck source=scripts/dod/lib.sh
. "$(dirname "${BASH_SOURCE[0]}")/lib.sh" || exit 2

NAV=docker/compose.nav.yaml
BUG_TEST=test_no_teleop_after_autonomy_without_ack

check_scenario() {
  local line result="$CLONE/results/handoff/scenario.json"
  line="$(last_line)"
  # The time must be a number: the text around it is the same in a broken run.
  printf '%s\n' "$line" | grep -Eq \
    '^SCENARIO PASSED: reached breadcrumb within 1\.0 m in [0-9]+\.[0-9] s \(T <= 60\); link restored$' ||
    why "last line is \"$line\", expected \"SCENARIO PASSED: reached breadcrumb within 1.0 m in <T> s (T <= 60); link restored\""
  expect_file results/handoff/scenario.json
  if [ -n "$WHY" ]; then return; fi
  NOTE="$line"
  grep -q '"passed": true' "$result" || why "scenario.json does not say that it passed"
  grep -q '"contended": false' "$result" ||
    why "the machine was busy, so this run does not count"
}

steps() {
  local nav_image="$IMAGE-nav"
  export RL_NAV_IMAGE="$nav_image"
  step clone "" "exit 0" git clone "$REPO" rover-link
  build_and_test_steps
  # It ran in test_ros; this makes sure that it is still there. A test with the
  # same name in tests/integration does not run there.
  step bug_test "test_ros" "exit 0, finds the ROS test named in the definition of done" \
    git grep -hE "def $BUG_TEST\(" -- 'ros_ws/*.py'
  step image_nav image "exit 0" \
    make image-nav "RL_IMAGE=$IMAGE" "RL_NAV_IMAGE=$nav_image" "COMPOSE_PROJECT_NAME=$PROJECT"

  # Brought down with this file from here on: it starts the nodes of Nav2.
  if [ -f "$CLONE/$NAV" ]; then OVERLAYS="$NAV"; fi
  quiet_step scenario "sync image_nav" "exit 0, last line \"SCENARIO PASSED: reached breadcrumb within 1.0 m in <T> s (T <= 60); link restored\"" \
    uv run rover-link scenario configs/scenarios/autonomy_handoff.yaml --out results/handoff
}

dod_main phase3 "$@"
