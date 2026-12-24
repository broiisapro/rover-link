#!/bin/bash
# Checks the definition of done of Phase 2: runs its commands in order on a fresh
# clone and compares what they print and write with what is expected. The gates of
# Phase 1 are part of it: two radios must not have cost anything on one.
#
#   scripts/dod/phase2.sh [--dry-run] [--work <folder>]
#
# Works like phase1.sh, where the options, the result file and the exit codes are
# described. It also needs `gh`, signed in, to ask GitHub about the weekly run.
# The clone needs no .env file.
#
# shellcheck disable=SC2329 # step() calls check_<name>
set -uo pipefail

# shellcheck source=scripts/dod/lib.sh
. "$(dirname "${BASH_SOURCE[0]}")/lib.sh" || exit 2

DUAL=docker/compose.dual.yaml

# Both ran in test_host and test_ros; this makes sure that they are still there.
check_bug_tests() {
  local name
  for name in test_fec_recovers_any_m_losses test_failover_no_duplicate_delivery; do
    grep -q "def $name(" "$OUT_FILE" || why "there is no $name"
  done
}

expect_rows() { # expect_rows <table in the clone> <how many>
  local lines
  expect_file "$1"
  if [ -n "$WHY" ]; then return; fi
  lines="$(awk 'END { print NR }' "$CLONE/$1")"
  [ "$lines" -eq $(($2 + 1)) ] || why "$1 has $lines lines, expected 1 header and $2 rows"
}

check_failover_sweep() { expect_last_line "SWEEP COMPLETE: 6/6 cells"; }
check_failover_analyze() {
  expect_rows results/failover/summary.csv 6
  expect_rows results/failover/summary_phase2.csv 6
}
check_failover_gate() { expect_gates 7 results/failover; }

check_fec_sweep() { expect_last_line "SWEEP COMPLETE: 27/27 cells"; }
check_fec_analyze() { expect_rows results/fec/summary.csv 27; }
check_fec_gate() { expect_gates 4 results/fec; }

check_foxglove() { # a skipped test checked nothing
  case "$(last_line)" in
    *failed* | *error* | *skipped*) why "summary line: $(last_line)" ;;
    *passed*) NOTE="$(last_line)" ;;
    *) why "no summary line with \"passed\", the last line is \"$(last_line)\"" ;;
  esac
}

WEEKLY_MAX_DAYS=8

check_weekly() {
  local result days created sha
  read -r result days created sha <"$OUT_FILE" || true
  if [ -z "$result" ]; then
    why "the schedule has not finished a run on main yet"
  elif [ "$result" != success ]; then
    why "the last weekly run on main ended with \"$result\""
  elif [ "$days" -gt "$WEEKLY_MAX_DAYS" ]; then
    why "the last weekly run on main is $days days old"
  elif ! git -C "$CLONE" merge-base --is-ancestor "$sha" HEAD 2>/dev/null; then
    why "the last weekly run measured $sha, which this clone does not contain"
  else
    NOTE="last weekly run: $created of ${sha:0:7}"
  fi
}

steps() {
  step clone "" "exit 0" git clone "$REPO" rover-link
  build_and_test_steps
  step bug_tests "test_host test_ros" "exit 0, finds both tests named in the definition of done" \
    git grep -hE "def (test_fec_recovers_any_m_losses|test_failover_no_duplicate_delivery)\(" -- '*.py'
  quick_sweep_steps

  # Brought down with this file from here on: it has a network of its own.
  if [ -f "$CLONE/$DUAL" ]; then OVERLAYS="$DUAL"; fi
  quiet_step failover_sweep "sync image" "exit 0, last line \"SWEEP COMPLETE: 6/6 cells\"" \
    uv run rover-link sweep configs/sweeps/failover.yaml --out results/failover --reps 3 --compose "$DUAL"
  step failover_analyze "sync results/failover" "exit 0, summary.csv and summary_phase2.csv with 6 rows each" \
    uv run rover-link analyze results/failover
  step failover_gate "sync results/failover/summary.csv" "exit 0, last line exactly \"GATES: 7/7 PASSED\"" \
    uv run rover-link gate results/failover --gates configs/gates/phase2_failover.yaml

  quiet_step fec_sweep "sync image" "exit 0, last line \"SWEEP COMPLETE: 27/27 cells\"" \
    uv run rover-link sweep configs/sweeps/fec.yaml --out results/fec --reps 3
  step fec_analyze "sync results/fec" "exit 0, summary.csv with 27 rows" \
    uv run rover-link analyze results/fec
  step fec_gate "sync results/fec/summary.csv" "exit 0, last line exactly \"GATES: 4/4 PASSED\"" \
    uv run rover-link gate results/fec --gates configs/gates/phase2_fec.yaml

  step foxglove "sync image" "exit 0, summary line with \"passed\", nothing skipped" \
    uv run pytest tests/integration -m foxglove -q
  # Runs started by hand, or by a pull request, don't show that the schedule works.
  step weekly clone "exit 0, the last scheduled run on main succeeded, at most $WEEKLY_MAX_DAYS days ago" \
    gh run list --workflow regression.yml --branch main --event schedule --status completed --limit 1 \
    --json conclusion,createdAt,headSha \
    --jq '.[] | "\(.conclusion) \((now - (.createdAt | fromdateiso8601)) / 86400 | floor) \(.createdAt) \(.headSha)"'
}

dod_main phase2 "$@"
