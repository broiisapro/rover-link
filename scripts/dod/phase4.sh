#!/bin/bash
# Checks the definition of done of Phase 4: runs its commands in order on a fresh
# clone and compares what they print and write with what is expected. The gates of
# Phase 1 are part of it; phase2.sh and phase3.sh check the gates of their phases.
#
#   scripts/dod/phase4.sh [--dry-run] [--work <folder>]
#
# Works like phase1.sh, where the options, the result file and the exit codes are
# described. The clone needs no .env file. The recorded traces come from the web;
# when a source is down, the committed samples are enough for every later step.
#
# shellcheck disable=SC2329 # step() calls check_<name>
set -uo pipefail

# shellcheck source=scripts/dod/lib.sh
. "$(dirname "${BASH_SOURCE[0]}")/lib.sh" || exit 2

TRACE=docker/compose.trace.yaml
QUICK=results/realism_quick
PUBLISHED=results/published-realism
BUG_TESTS="test_mahimahi_bins_bytes_conserved test_schedule_time_alignment
  test_rescale_preserves_order_and_outages test_fit_ge_recovers_params
  test_player_no_ground_truth_leak"

DOWNLOAD_FAILED='^ERROR: [^:]*: download failed: '

last_lines_before_offline() { # of both outputs: a crash is printed on the other one
  cat "$OUT_FILE" "$ERR_FILE" | grep -v -e '^TRACES OK (offline)' -e '^ *$' | tail -n 3 |
    awk '{ printf "%s%s", (NR > 1 ? " / " : ""), $0 }'
}

check_traces() {
  local other
  case "$(last_line)" in
    "TRACES OK (offline): sample + synthetic")
      # Only a source that is down is excused: the first command went through all
      # traces, and every one it did not get is a failed download.
      other="$(grep '^ERROR: ' "$OUT_FILE" | grep -v "$DOWNLOAD_FAILED" | head -n 1)"
      if [ -n "$other" ]; then
        why "$other"
      elif grep -q "$DOWNLOAD_FAILED" "$OUT_FILE" && grep -q '^TRACES FAILED: ' "$OUT_FILE"; then
        NOTE="a source of the recorded traces is down, the committed samples were used"
      else
        why "the download broke, its last lines: $(last_lines_before_offline)"
      fi
      ;;
    *)
      last_line | grep -Eq '^TRACES OK: ([1-9][0-9]*)/\1 verified$' ||
        why "last line is \"$(last_line)\", expected \"TRACES OK: <n>/<n> verified\""
      ;;
  esac
}

check_trace_tests() { check_test_host; }

check_bug_tests() {
  local name
  for name in $BUG_TESTS; do
    grep -q "def $name(" "$OUT_FILE" || why "there is no $name"
  done
}

check_leak_test() { # a skipped test checked nothing
  case "$(last_line)" in
    *failed* | *error* | *skipped*) why "summary line: $(last_line)" ;;
    *passed*) ;;
    *) why "no summary line with \"passed\", the last line is \"$(last_line)\"" ;;
  esac
}

check_realism_sweep() { expect_last_line "SWEEP COMPLETE: 12/12 cells"; }

check_realism_analyze() {
  local lines
  expect_file "$QUICK/summary_realism.csv"
  if [ -n "$WHY" ]; then return; fi
  lines="$(awk 'END { print NR }' "$CLONE/$QUICK/summary_realism.csv")"
  [ "$lines" -eq 13 ] || why "summary_realism.csv has $lines lines, expected 1 header and 12 rows"
}

# One of them fails when a run was on a busy machine.
check_realism_gate() { expect_last_line "GATES: 4/4 PASSED"; }

# Prints the mean error of the latency over all windows, from the first table that has
# one: "22 (60)", or "– (0)" when no window has an error.
latency_error() { # latency_error <profile> <report>
  awk -F '|' -v profile="$1" '
    { gsub(/ /, "") }
    $4 == "number" && $5 ~ /^teleopp95MAPE/ { table = 1 }
    table && $2 == profile && $3 == "all" { print $5; exit }' "$2"
}

check_comparison() {
  local profile report="$CLONE/$QUICK/report.md"
  expect_file "$QUICK/plots/static_vs_trace.png"
  expect_file "$QUICK/report.md"
  if [ -n "$WHY" ]; then return; fi
  grep -qx '## Static sweep vs trace-driven' "$report" ||
    why "report.md has no heading \"## Static sweep vs trace-driven\""
  grep -q 'MAPE' "$report" || why "report.md has no MAPE"
  for profile in baseline tuned; do
    case "$(latency_error "$profile" "$report")" in
      [0-9]*) ;;
      *) why "report.md has no error for $profile" ;;
    esac
  done
  if grep -q 'Do not quote these numbers' "$report"; then
    why "report.md says that its numbers must not be quoted"
  fi
}

check_page() {
  expect_file _site/index.html
  expect_file _site/plots/static_vs_trace.png
  if [ -n "$WHY" ]; then return; fi
  grep -q '<h2>Realism</h2>' "$CLONE/_site/index.html" || why "the page has no section \"Realism\""
  grep -q "($PUBLISHED/plots/static_vs_trace.png)" "$CLONE/README.md" ||
    why "the README does not show the plot in $PUBLISHED"
}

steps() {
  local names
  # shellcheck disable=SC2086 # a list of words
  names="$(printf '|%s' $BUG_TESTS)"

  step clone "" "exit 0" git clone "$REPO" rover-link
  build_and_test_steps
  step traces sync "exit 0, last line \"TRACES OK: <n>/<n> verified\", or the committed samples if a source is down" \
    bash -c "uv run rover-link traces fetch || uv run rover-link traces fetch --offline"
  step trace_tests sync "exit 0, summary line with \"passed\" and no \"failed\" or \"error\"" \
    uv run pytest harness/tests -k "trace or channel or schedule or player" -q
  step bug_tests trace_tests "exit 0, finds all five tests named in the definition of done" \
    git grep -hE "def (${names#|})\(" -- '*.py'
  step leak_test "sync image" "exit 0, summary line with \"passed\", nothing skipped" \
    uv run pytest tests/integration -k test_player_no_ground_truth_leak -q
  quick_sweep_steps

  # Brought down with this file from here on: it starts the trace players.
  # Compose refuses every command with it, also `down`, unless this names a folder.
  # The sweep names one of its own for each run.
  if [ -f "$CLONE/$TRACE" ]; then
    OVERLAYS="$TRACE"
    export RL_SCHEDULE_DIR="$WORK/state"
  fi
  quiet_step realism_sweep "traces image" "exit 0, last line \"SWEEP COMPLETE: 12/12 cells\"" \
    uv run rover-link sweep configs/sweeps/realism_quick.yaml --out "$QUICK"
  step realism_analyze "sync $QUICK" "exit 0, summary_realism.csv with 12 rows" \
    uv run rover-link analyze "$QUICK"
  step realism_gate "sync $QUICK/summary_realism.csv" "exit 0, last line exactly \"GATES: 4/4 PASSED\"" \
    uv run rover-link gate "$QUICK" --gates configs/gates/phase4.yaml
  step comparison "sync $QUICK/summary_realism.csv results/published/summary.csv" \
    "exit 0, report.md compares both and has an error for each profile, static_vs_trace.png" \
    uv run rover-link report "$QUICK" --compare results/published
  step page "sync $PUBLISHED/summary_realism.csv" \
    "exit 0, page and README show the plot of the published realism sweep" \
    uv run python -m rover_link_harness.site results/published --out _site
}

dod_main phase4 "$@"
