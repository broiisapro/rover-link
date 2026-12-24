#!/bin/bash
# Checks the definition of done of Phase 1: runs its commands in order on a fresh
# clone and compares what they print and write with what is expected.
#
#   scripts/dod/phase1.sh [--dry-run] [--work <folder>]
#
# Writes PASS or FAIL per step to the terminal and to result.txt in the work
# folder (default: a new one in ~/rover-link-dod), which also gets the clone and
# the output of every step. After a failure the steps that can still tell
# something run; the others are reported as failed because they did not run.
# --dry-run prints the plan and changes nothing.
#
# Starts only when the 1-minute load is below 5. The steps that measure wait up
# to 30 minutes for that again, because the image build before them is heavy.
#
# Exit code: 0 when every step passed, 1 when one failed, 2 when the check refused
# to start, 129, 130 or 143 when it was stopped. scripts/lib.sh lists the settings
# that can be changed from the environment, such as the repository to clone.
#
# shellcheck disable=SC2329 # step() calls check_<name>, and a signal on_stop
set -uo pipefail

# shellcheck source=scripts/dod/lib.sh
. "$(dirname "${BASH_SOURCE[0]}")/lib.sh" || exit 2

QUICK_SWEEP_MAX_S=720
RELAY=""

check_architecture() {
  [ "$(cat "$OUT_FILE")" = arm64 ] || why "printed \"$(cat "$OUT_FILE")\", expected exactly \"arm64\""
}

check_test_host() {
  case "$(last_line)" in
    *failed* | *error*) why "summary line: $(last_line)" ;;
    *passed*) NOTE="$(last_line)" ;;
    *) why "no summary line with \"passed\", the last line is \"$(last_line)\"" ;;
  esac
}

check_test_ros() {
  last_line | grep -Eq '^Summary: [1-9][0-9]* tests, 0 errors, 0 failures, [0-9]+ skipped$' ||
    why "last line is \"$(last_line)\", expected \"Summary: N tests, 0 errors, 0 failures, M skipped\""
}

check_test_integration() { NOTE="$(last_line)"; } # skipped tests should be seen

check_probe() {
  case "$(first_line)" in
    "netem: available") ;;
    "netem: unavailable -> backend=relay")
      RELAY=yes
      NOTE="no netem here: the later steps use the relay backend"
      ;;
    *) why "first line is \"$(first_line)\", expected \"netem: available\"" ;;
  esac
}

check_bypass() {
  case "$(cat "$OUT_FILE")" in
    "BYPASS CHECK PASSED: 0 teleop msgs delivered in blackout; failsafe engaged in "*) ;;
    *) why "starts with \"$(first_line)\", expected \"BYPASS CHECK PASSED: 0 teleop msgs ...\"" ;;
  esac
}

check_sweep() {
  expect_last_line "SWEEP COMPLETE: 12/12 cells"
  [ "$CHILD_SECONDS" -le "$QUICK_SWEEP_MAX_S" ] ||
    why "took $CHILD_SECONDS s, at most $QUICK_SWEEP_MAX_S s are allowed"
}

check_analyze() {
  local lines plot contended
  expect_file results/quick/summary.csv
  if [ -n "$WHY" ]; then return; fi
  lines="$(awk 'END { print NR }' "$CLONE/results/quick/summary.csv")"
  [ "$lines" -eq 13 ] || why "summary.csv has $lines lines, expected 1 header and 12 rows"
  for plot in teleop_p95_vs_loss video_stall_vs_rate telemetry_delivery_vs_loss; do
    expect_file "results/quick/plots/$plot.png"
  done
  if [ -n "$RELAY" ] && ! grep -q '^Fidelity note' "$CLONE/results/quick/report.md"; then
    why "report.md has no fidelity note although the relay backend was used"
  fi
  contended="$(contended_cells "$CLONE/results/quick/summary.csv")"
  if [ "$contended" != 0 ]; then
    NOTE="contended cells: $contended. Their numbers do not count, and neither do gates on them"
  fi
}

check_gate() { expect_last_line "GATES: 9/9 PASSED"; }
check_demo() { expect_file results/demo.rrd; }
check_rrd_check() { expect_last_line "RRD CHECK PASSED: 12/12 entities"; }

check_resume_line() {
  local lines
  lines="$(awk 'END { print NR }' "$OUT_FILE")"
  [ "$lines" -eq 1 ] || why "printed $lines lines, expected 1"
  first_line | grep -Eq '^Rover Link — .*[0-9]+ ms.*[0-9]+%' ||
    why "\"$(first_line)\" does not begin with \"Rover Link — \" or lacks the two numbers"
  grep -qxF -- "$(first_line)" "$CLONE/README.md" || why "README.md does not have this line"
}

steps() {
  # make prefers the values in .env to the environment, and the example file
  # names the everyday stack and image. Only the command line beats it.
  local ours="COMPOSE_PROJECT_NAME=$PROJECT" image="RL_IMAGE=$IMAGE"

  step clone "" "exit 0" git clone "$REPO" rover-link
  step env clone "exit 0" cp .env.example .env
  step sync clone "exit 0" uv sync --frozen
  step image clone "exit 0" make image "$image" "$ours"
  step architecture image "prints exactly: arm64" \
    docker image inspect "$IMAGE" --format '{{.Architecture}}'
  step test_host sync "exit 0, summary line with \"passed\" and no \"failed\" or \"error\"" \
    make test-host "$image" "$ours"
  step test_ros image "exit 0, last line \"Summary: N tests, 0 errors, 0 failures, M skipped\"" \
    make test-ros "$image" "$ours" "RL_DOCKER_RUN_OPTS=--name $PROJECT-ros-tests"
  quiet_step test_integration "sync image" "exit 0" make test-integration "$image" "$ours"
  step probe "sync image" "exit 0, first line \"netem: available\" (or the relay backend instead)" \
    uv run rover-link probe
  quiet_step bypass "sync image" "exit 0, starts with \"BYPASS CHECK PASSED: 0 teleop msgs delivered ...\"" \
    uv run rover-link bypass-check --out results/quick/bypass.json
  quiet_step sweep "sync image" "exit 0, last line \"SWEEP COMPLETE: 12/12 cells\", at most 12 min" \
    uv run rover-link sweep configs/sweeps/quick.yaml --out results/quick
  step analyze "sync results/quick" "exit 0, summary.csv with 1 header and 12 rows, three plots" \
    uv run rover-link analyze results/quick
  step gate "sync results/quick/summary.csv" "exit 0, last line exactly \"GATES: 9/9 PASSED\"" \
    uv run rover-link gate results/quick --gates configs/gates/phase1.yaml
  quiet_step demo "sync image" "exit 0, writes results/demo.rrd" \
    uv run rover-link demo --duration 60 --rrd results/demo.rrd
  step rrd_verify "sync results/demo.rrd" "exit 0" uv run rerun rrd verify results/demo.rrd
  step rrd_check "sync results/demo.rrd" "exit 0, \"RRD CHECK PASSED: 12/12 entities\"" \
    uv run rover-link rrd-check results/demo.rrd
  step resume_line sync "exit 0, one line \"Rover Link — ... X ms ... Y %\" that README.md has too" \
    uv run rover-link report results/published --resume-line
}

# The ROS tests run in a plain container, which no compose command knows.
on_stop() {
  docker rm -f "$PROJECT-ros-tests" >/dev/null 2>&1
  report "STOPPED at step $STEP. This run says nothing about the steps after it."
}

dod_main phase1 "$@"
