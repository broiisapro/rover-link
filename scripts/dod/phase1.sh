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

check_test_integration() { NOTE="$(last_line)"; } # skipped tests should be seen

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
  local ours="COMPOSE_PROJECT_NAME=$PROJECT" image="RL_IMAGE=$IMAGE"

  step clone "" "exit 0" git clone "$REPO" rover-link
  step env clone "exit 0" cp .env.example .env
  build_and_test_steps
  quiet_step test_integration "sync image" "exit 0" make test-integration "$image" "$ours"
  quick_sweep_steps
  quiet_step demo "sync image" "exit 0, writes results/demo.rrd" \
    uv run rover-link demo --duration 60 --rrd results/demo.rrd
  step rrd_verify "sync results/demo.rrd" "exit 0" uv run rerun rrd verify results/demo.rrd
  step rrd_check "sync results/demo.rrd" "exit 0, \"RRD CHECK PASSED: 12/12 entities\"" \
    uv run rover-link rrd-check results/demo.rrd
  step resume_line sync "exit 0, one line \"Rover Link — ... X ms ... Y %\" that README.md has too" \
    uv run rover-link report results/published --resume-line
}

dod_main phase1 "$@"
