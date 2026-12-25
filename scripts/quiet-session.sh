#!/bin/bash
# Runs a list of measurements unattended on a fresh clone of the project.
#
#   scripts/quiet-session.sh <list file> --out <folder> [--resume] [--dry-run]
#                            [--work <folder>]
#
# The list is a YAML file with blocks that run in order (there is an example in
# configs/sweeps/quiet/). A block is a sweep or a plain command:
#
#   blocks:
#     - name: bypass                        # a-z 0-9 - _, different for each block
#       command: uv run rover-link bypass-check --out "$RESULTS_DIR/quick/bypass.json"
#       minutes: 2                          # expected, for the plan
#     - name: quick
#       sweep: configs/sweeps/quick.yaml    # in the repository, like all files here
#       reps: 1
#       gates: configs/gates/phase1.yaml    # optional
#       compose: [docker/compose.more.yaml] # optional, passed on to the sweep
#     - name: tables
#       command: uv run python scripts/some_tables.py "$RESULTS_DIR"
#       minutes: 1
#       reads: [quick]                      # sweeps before it whose results it uses
#
# Commands run with bash in the root of the clone and stop at the first step
# that fails. $RESULTS_DIR holds one folder per block, named like the block;
# the CSV, JSON and Markdown files a command writes there are kept.
#
# --out gets the tables, JSON, reports, gate output and logs; start with
#   summary.md. The clone, the recordings, the raw runs and the plots stay in the
#   work folder (default: a new one in ~/rover-link-quiet), which can be deleted
#   when the session is over.
# --resume continues a stopped session, on the same commit and image. Blocks
#   that ended are not repeated, whatever their result, with two exceptions. A
#   sweep with missing cells measures those cells again. A command with "reads"
#   runs again when one of those sweeps has changed or was measured again; its
#   own folder in $RESULTS_DIR is emptied first. A block that did not run because
#   the machine was busy gets another chance.
# --dry-run checks the list against this checkout, prints the plan and changes
#   nothing.
#
# The session starts only when the 1-minute load is below 5, and waits for that
# again before every block and every cell. A block that finds no quiet moment
# within 30 minutes is not run, and the summary says so. A cell in that position
# runs anyway and is counted in the summary (see RL_WAIT_QUIET in sweep.py). So is
# a command during which the load went above 8: only its start was quiet.
#
# It needs 15 GB of free disk to start and 5 GB before every block.
#
# Exit code: 0 when every block ran to its end (gates may have failed: that is a
# result, shown in the summary), 1 when something failed or is missing, 2 when
# the session refused to start, 129, 130 or 143 when it was stopped.
#
# A Mac still sleeps when its lid is closed. lib.sh lists the settings that can
# be changed from the environment, such as the repository to clone.
set -uo pipefail

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)" || exit 2
# shellcheck source=scripts/lib.sh
. "$HERE/lib.sh" || exit 2

# What makes a measurement what it is. Results written into the clone are fine.
CODE_PATHS="configs docker harness ros_ws scripts pyproject.toml uv.lock Makefile"

usage() {
  sed -n '4,5s/^# \{0,1\}//p' "$HERE/quiet-session.sh" >&2
  exit 2
}

# ------------------------------------------------------------- session folders

# A session keeps the settings it was started with, or a resumed one would mix
# results of two versions.
setting() { # setting <name> <asked for> <default>: sets SETTING
  local file="$WORK/state/$1"
  if [ -f "$file" ]; then
    SETTING="$(cat "$file")"
    [ -n "$SETTING" ] || refuse "the saved $1 of this session is empty ($file). Start a new session"
    if [ -n "$2" ] && [ "$2" != "$SETTING" ]; then
      refuse "this session was started with $1 $SETTING, not $2"
    fi
  else
    SETTING="${2:-$3}"
    if ! printf '%s\n' "$SETTING" >"$file"; then
      rm -f "$file"
      refuse "cannot write to $WORK"
    fi
  fi
}

open_folders() {
  local kept="$OUT/logs/work-folder"
  local free need="$FREE_TO_START_GB" folder
  NEW=yes
  if [ -n "$RESUME" ]; then
    [ -f "$kept" ] || refuse "there is no session in $OUT to resume"
    if [ -n "$WORK" ] && [ "$WORK" != "$(cat "$kept")" ]; then
      refuse "this session works in $(cat "$kept"), not in $WORK"
    fi
    WORK="$(cat "$kept")"
    [ -f "$WORK/state/list.yaml" ] || refuse "the work folder $WORK of this session is gone"
    cmp -s "$LIST" "$WORK/state/list.yaml" ||
      refuse "the list is not the one this session was started with ($OUT/list.yaml)"
    NEW=""
    need="$FREE_TO_GO_ON_GB"
  else
    if [ -z "$WORK" ]; then
      WORK="$HOME/rover-link-quiet/$(basename "$OUT")-$(short_sum "$OUT")"
    fi
    is_empty_dir "$OUT" || refuse "$OUT is not empty. Use --resume, or another folder"
    is_empty_dir "$WORK" || refuse "the work folder $WORK is not empty. Choose another one"
  fi
  case "$WORK/" in
    "$OUT"/*) refuse "the work folder must not be inside --out: raw recordings do not belong there" ;;
  esac
  case "$OUT/" in
    "$WORK"/*) refuse "--out must not be inside the work folder" ;;
  esac
  for folder in "$WORK" "$OUT"; do
    free="$(free_gb "$folder")"
    [ "$free" -ge "$need" ] || refuse "$free GB free for $folder, a session needs $need"
  done
  mkdir -p "$WORK/state/done" "$WORK/results" "$OUT/logs" "$OUT/results" ||
    refuse "cannot create the folders"
  CLONE="$WORK/rover-link"
  # Not through "uv run", which passes an interrupt on a second time and so cuts
  # the clean-up of the sweep short.
  ROVER_LINK="$CLONE/.venv/bin/rover-link"
  PLAN="$WORK/state/plan"
  HISTORY="$OUT/blocks.tsv"
}

# Undoes open_folders when nothing has been measured, so that the same command
# works once the problem is solved.
discard_session() {
  if [ -n "$NEW" ]; then
    rm -rf "${WORK:?}" "${OUT:?}/logs" "${OUT:?}/results" "${OUT:?}/list.yaml"
    rmdir "$OUT" 2>/dev/null
    SESSION_LOG=""
  fi
}

prepare() {
  local id
  if [ ! -d "$CLONE" ]; then
    say "Cloning $REPO ($REF)"
    if ! clone_repo "$REPO" "$REF" "$WORK/state/clone.log" "$WORK/state/clone.log"; then
      id="$(tail -n 3 "$WORK/state/clone.log")"
      discard_session
      refuse "could not clone $REPO ($REF): $id"
    fi
  fi
  COMMIT="$(git -C "$CLONE" rev-parse HEAD)" || refuse "$CLONE is not a git clone"
  setting commit "$COMMIT" ""

  say "Installing the harness of commit $COMMIT"
  run_child "$CLONE" "$OUT/logs/uv-sync.log" "$OUT/logs/uv-sync.log" 1800 uv sync --frozen
  if [ "$CHILD_RC" -ne 0 ]; then
    refuse "uv sync failed, see $OUT/logs/uv-sync.log. Try again with --resume"
  fi

  if [ ! -f "$WORK/state/plan-done" ]; then
    rm -rf "$PLAN"
    mkdir -p "$PLAN"
    if ! (cd "$CLONE" && uv run --frozen python "$HERE/quiet_session_list.py" "$LIST" --write "$PLAN") \
      >"$WORK/state/plan.txt" 2>"$WORK/state/plan.err"; then
      id="$(cat "$WORK/state/plan.err")"
      discard_session
      refuse "bad list, checked against commit $COMMIT: $id"
    fi
    : >"$WORK/state/plan-done"
  fi
  say "$(cat "$WORK/state/plan.txt")"
  # Without this, no blocks would look like no failures.
  ROWS="$(cat "$PLAN/rows")"
  [ -n "$ROWS" ] || refuse "the plan is empty"

  if [ ! -f "$WORK/state/image-id" ]; then
    say "Building the image $IMAGE"
    # Named on the command line because make prefers a .env file to the environment.
    run_child "$CLONE" "$OUT/logs/image.log" "$OUT/logs/image.log" 1800 \
      make image "RL_IMAGE=$IMAGE" "COMPOSE_PROJECT_NAME=$PROJECT"
    if [ "$CHILD_RC" -ne 0 ]; then
      refuse "the image build failed, see $OUT/logs/image.log. Try again with --resume"
    fi
    id="$(image_id "$IMAGE")"
    [ -n "$id" ] || refuse "make image left no image called $IMAGE"
    printf '%s\n' "$id" >"$WORK/state/image-id"
  fi
  IMAGE_ID="$(cat "$WORK/state/image-id")"
  [ "$(image_id "$IMAGE")" = "$IMAGE_ID" ] ||
    refuse "$IMAGE is no longer the image this session measured. Start a new session"
}

json() { # json <text>: as a JSON string
  printf '"%s"' "$(printf '%s' "$1" | tr '\n\t' '  ' | sed 's/\\/\\\\/g; s/"/\\"/g')"
}

record_session() {
  local docker_facts
  docker_facts="$(docker info --format '{{.ServerVersion}} {{.NCPU}} {{.MemTotal}}')"
  # shellcheck disable=SC2086 # three words
  set -- $docker_facts
  DOCKER_LINE="Docker ${1:-unknown}, ${2:-?} CPUs, $(awk -v b="${3:-0}" 'BEGIN { printf "%.1f", b / 1073741824 }') GiB"
  if [ ! -f "$OUT/session.json" ]; then
    {
      printf '{\n  "started": %s,\n' "$(json "$(date -u '+%Y-%m-%dT%H:%M:%SZ')")"
      printf '  "repository": %s,\n  "ref": %s,\n' "$(json "$REPO")" "$(json "$REF")"
      printf '  "commit": %s,\n' "$(json "$COMMIT")"
      printf '  "image": %s,\n  "image_id": %s,\n' "$(json "$IMAGE")" "$(json "$IMAGE_ID")"
      printf '  "docker_version": %s,\n' "$(json "${1:-unknown}")"
      printf '  "docker_cpus": %s,\n  "docker_memory_bytes": %s,\n' "${2:-null}" "${3:-null}"
      printf '  "host": %s,\n' "$(json "$(uname -srm)")"
      printf '  "other_running_containers": %s\n}\n' "$(docker ps -q | wc -l | tr -d ' ')"
    } >"$OUT/session.json"
  elif ! grep -qF "\"docker_version\": $(json "${1:-unknown}")" "$OUT/session.json" ||
    ! grep -qF "\"docker_cpus\": ${2:-null}," "$OUT/session.json" ||
    ! grep -qF "\"docker_memory_bytes\": ${3:-null}," "$OUT/session.json"; then
    printf '%s resumed with other Docker settings: %s\n' \
      "$(date -u '+%Y-%m-%dT%H:%M:%SZ')" "$DOCKER_LINE" >>"$OUT/logs/docker-changed"
  fi
}

# --------------------------------------------------------------------- results

# Copies what may be published. The new copy replaces the old one only when it
# is complete.
collect() { # collect <block>
  local from="$WORK/results/$1" to="$OUT/results/$1" new="$OUT/results/.$1.new" file
  if [ ! -d "$from" ]; then return 0; fi
  rm -rf "$new"
  mkdir -p "$new" || return 1
  while IFS= read -r file; do
    mkdir -p "$new/$(dirname "$file")" && cp "$from/$file" "$new/$file" || return 1
  done < <(cd "$from" && find . -type f \( -name '*.csv' -o -name '*.json' -o -name '*.md' -o -name gates.txt \))
  rm -rf "$to"
  mv "$new" "$to"
}

# One line for every attempt, never changed afterwards.
# Columns: block attempt result cells total contended before peak after seconds gates note
record() { # record <result> <note>
  printf '%s\t%s\t%s\t%s\t%s\t%s\t%s\t%s\t%s\t%s\t%s\t%s\n' "$NAME" "$ATTEMPT" "$1" \
    "${DONE_CELLS:--}" "$CELLS" "${CONTENDED:--}" "${CHILD_BEFORE:--}" "${CHILD_PEAK:--}" \
    "${CHILD_AFTER:--}" "${CHILD_SECONDS:-0}" "${GATE_LINE:--}" "${2:--}" >>"$HISTORY"
  rm -f "$WORK/state/running"
  mkdir -p "$WORK/results/$NAME"
  {
    printf '{\n  "commit": %s,\n  "image_id": %s,\n  "attempts": [' "$(json "$COMMIT")" "$(json "$IMAGE_ID")"
    awk -F '\t' -v name="$NAME" '
      function number(v) { return v ~ /^[0-9.]+$/ ? v : "null" }
      $1 == name {
        printf "%s\n    {\"attempt\": %s, \"result\": \"%s\", ", (n++ ? "," : ""), $2, $3
        printf "\"load_before\": %s, \"load_peak\": %s, \"load_after\": %s, \"seconds\": %s}", \
          number($7), number($8), number($9), $10
      }' "$HISTORY"
    printf '\n  ]\n}\n'
  } >"$WORK/results/$NAME/block.json"
}

write_summary() { # write_summary <headline>
  local name _
  while IFS='|' read -r name _; do
    notes_on "$name"
  done <<<"$ROWS" >"$WORK/state/notes"
  {
    printf '# Quiet session: %s\n\n' "$1"
    if [ -s "$WORK/state/notes" ]; then
      printf '**Not everything is fine: see the list at the end.**\n\n'
    fi
    printf 'Commit %s, image %s, %s.\n' "$COMMIT" "$IMAGE_ID" "$DOCKER_LINE"
    printf 'The load is the 1-minute average. Every attempt has its own line.\n\n'
    echo '| Block | Attempt | Result | Cells | Contended | Load before | Peak | After | Minutes | Gates |'
    echo '|---|---|---|---|---|---|---|---|---|---|'
    while IFS='|' read -r name _; do
      awk -F '\t' -v name="$name" '
        $1 == name {
          found = 1
          printf "| %s | %s | %s | %s | %s | %s | %s | %s | %.1f | %s |\n", $1, $2, $3, \
            ($5 ? $4 "/" $5 : "-"), $6, $7, $8, $9, $10 / 60, $11
        }
        END { if (!found) printf "| %s | - | not run yet | - | - | - | - | - | - | - |\n", name }' \
        "$HISTORY"
    done <<<"$ROWS"
    if [ -f "$OUT/logs/docker-changed" ]; then
      printf '\nDocker changed during the session:\n\n'
      sed 's/^/- /' "$OUT/logs/docker-changed"
    fi
    if [ -s "$WORK/state/notes" ]; then
      printf '\n## Look at these\n\n'
      cat "$WORK/state/notes"
    fi
  } >"$OUT/.summary.md" && mv "$OUT/.summary.md" "$OUT/summary.md"
}

notes_on() { # notes_on <block>: everything about its last attempt that needs a look
  local _ attempt result cells contended peak note
  IFS=$'\t' read -r _ attempt result _ cells contended _ peak _ _ _ note \
    < <(awk -F '\t' -v name="$1" '$1 == name { l = $0 } END { print l }' "$HISTORY")
  if [ -z "$attempt" ]; then
    printf -- '- %s: not run yet\n' "$1"
    return
  fi
  if [ "$result" != ok ] || [ "$note" != - ]; then
    printf -- '- %s: %s: %s\n' "$1" "$result" "$note"
  fi
  # Cells have a mark of their own, and working out tables may be work.
  if [ "$cells" = 0 ] && [ "$result" != "not run" ] && [ ! -f "$PLAN/reads/$1" ] &&
    ! awk -v p="$peak" -v m="$MAX_PEAK" 'BEGIN { exit !(p ~ /^[0-9.]+$/ && p + 0 <= m) }'; then
    printf -- '- %s: ran on a busy machine (load up to %s), so its result does not count\n' \
      "$1" "${peak/#-/unknown}"
  fi
  if is_outdated "$1"; then
    printf -- '- %s: its results are older than those of a sweep it reads\n' "$1"
  fi
  if grep -qxF -- "$1" "$OUT/logs/stack-left" 2>/dev/null; then
    printf -- '- %s: its stack could not be brought down\n' "$1"
  fi
  sed -n 's/^ERROR: cell /  - cell /p' "$OUT/logs/$1.$attempt.log" 2>/dev/null
  case "$contended" in
    - | 0) ;;
    *) printf -- '- %s: contended cells: %s (load above 8 or not known while they ran), their numbers do not count\n' "$1" "$contended" ;;
  esac
  # One attempt may have measured only some of the cells.
  cat "$OUT/logs/$1".*.log 2>/dev/null | sed -n "s/^NOT QUIET: /- $1: started on a busy machine: /p"
  sed -n "s/^FAIL /- $1: gate failed: /p" "$OUT/results/$1/gates.txt" 2>/dev/null
}

# ---------------------------------------------------------------------- blocks

# What a command with "reads" was made from: the attempts at each sweep, and its
# table. Prints nothing for other blocks.
sweeps_read() { # sweeps_read <block>
  local sweep
  if [ ! -f "$PLAN/reads/$1" ]; then return 0; fi
  while read -r sweep; do
    printf '%s %s %s\n' "$sweep" \
      "$(awk -F '\t' -v name="$sweep" '$1 == name && $3 != "not run" { n++ } END { print n + 0 }' "$HISTORY")" \
      "$(cat "$WORK/results/$sweep/summary.csv" 2>/dev/null | cksum)"
  done <"$PLAN/reads/$1"
}

has_ended() { # has_ended <block>: a full disk can lose the line and keep the marker
  [ -e "$WORK/state/done/$1" ] && awk -F '\t' -v name="$1" '$1 == name { n++ } END { exit !n }' "$HISTORY"
}

is_outdated() { # is_outdated <block>: it ended, but a sweep it reads is no longer the same
  [ -e "$WORK/state/done/$1" ] && [ "$(cat "$WORK/state/done/$1")" != "$(sweeps_read "$1")" ]
}

ready_to_measure() { # sets NOTE when it is not
  local free folder
  if [ "$(git -C "$CLONE" rev-parse HEAD 2>/dev/null)" != "$COMMIT" ]; then
    NOTE="the clone is no longer on commit $COMMIT"
    return 1
  fi
  # shellcheck disable=SC2086 # a list of paths
  if ! NOTE="$(git -C "$CLONE" status --porcelain -- $CODE_PATHS 2>&1)" || [ -n "$NOTE" ]; then
    NOTE="files of the clone were changed: $(printf '%s' "$NOTE" | tr '\n\t' ', ')"
    return 1
  fi
  for folder in "$WORK" "$OUT"; do
    free="$(free_gb "$folder")"
    if [ "$free" -lt "$FREE_TO_GO_ON_GB" ]; then
      NOTE="only $free GB free for $folder, a block needs $FREE_TO_GO_ON_GB"
      return 1
    fi
  done
  if [ "$(image_id "$IMAGE")" != "$IMAGE_ID" ]; then
    NOTE="Docker does not have the image of this session any more"
    return 1
  fi
  if ! wait_quiet "$NAME"; then
    CHILD_BEFORE="$(load1)"
    NOTE="the machine was not quiet within $RLS_WAIT_MAX_S s"
    return 1
  fi
}

# An attempt that ended without a result still gets its line in the history.
record_interrupted() { # record_interrupted <why>
  DONE_CELLS="" CONTENDED="" GATE_LINE="" CHILD_SECONDS="" CHILD_AFTER=""
  IFS='|' read -r NAME ATTEMPT CELLS CHILD_BEFORE <"$WORK/state/running"
  LOG="$OUT/logs/$NAME.$ATTEMPT.log"
  if [ "$CELLS" -gt 0 ]; then count_cells; fi
  CHILD_PEAK="$(highest "$WORK/state/loads")"
  record interrupted "$1"
}

count_cells() { # cells of this attempt that have results, from its log
  DONE_CELLS="$(grep -c -e '^DONE: ' -e '^SKIP (done): ' "$LOG" 2>/dev/null)"
  # Anything but a number would make the comparisons below fail, and so pass.
  case "$DONE_CELLS" in "" | *[!0-9]*) DONE_CELLS=0 ;; esac
}

add_note() { NOTE="${NOTE:+$NOTE; }$1"; }

run_sweep() { # sets RESULT
  local args file dir="$WORK/results/$NAME" rows
  args=(sweep "$MATRIX" --out "$dir" --reps "$REPS" --resume)
  for file in $OVERLAYS; do args+=(--compose "$file"); done
  GATE_LINE="${GATES:+not evaluated}"
  # Tables of an earlier attempt must not pass for tables of this one.
  rm -f "$dir/summary.csv" "$dir/summary_phase2.csv" "$dir/bags.json" "$dir/meta.json" "$dir/report.md" "$dir/gates.txt"
  # The runner prints at least one line per cell, and one every 30 s while it waits.
  run_child "$CLONE" "$LOG" "$LOG" $((UNIT * 3 + 600)) "$ROVER_LINK" "${args[@]}"
  local before="$CHILD_BEFORE" peak="$CHILD_PEAK" after="$CHILD_AFTER" seconds="$CHILD_SECONDS"
  count_cells
  RESULT=ok
  if [ "$CHILD_RC" -ne 0 ]; then
    RESULT=failed
    add_note "the sweep ended with exit code $CHILD_RC"
  fi
  if [ -n "$CHILD_HUNG" ]; then add_note "it was stopped because it printed nothing for too long"; fi
  if [ "$DONE_CELLS" -ne "$CELLS" ]; then
    RESULT=failed
    add_note "$((CELLS - DONE_CELLS)) of $CELLS cells have no result"
  fi

  local analysis="$OUT/logs/$NAME.$ATTEMPT.analysis.log"
  if [ "$DONE_CELLS" -gt 0 ]; then
    run_child "$CLONE" "$analysis" "$analysis" 1800 "$ROVER_LINK" analyze "$dir"
    if [ "$CHILD_RC" -ne 0 ] || [ ! -s "$dir/summary.csv" ]; then
      RESULT=failed
      add_note "the analysis failed, see $(basename "$analysis")"
      # A half-written table is worse than none.
      rm -f "$dir/summary.csv" "$dir/summary_phase2.csv" "$dir/report.md"
    else
      rows=$(($(wc -l <"$dir/summary.csv") - 1))
      if [ "$rows" -ne "$DONE_CELLS" ]; then
        RESULT=failed
        add_note "summary.csv has $rows rows for $DONE_CELLS cells"
      fi
      CONTENDED="$(contended_cells "$dir/summary.csv")"
      if [ -n "$GATES" ]; then run_gates "$dir"; fi
    fi
  fi
  CHILD_BEFORE="$before" CHILD_PEAK="$peak" CHILD_AFTER="$after" CHILD_SECONDS="$seconds"
}

run_gates() { # run_gates <results folder>: a failed gate is a result, no result is a failure
  local errors="$OUT/logs/$NAME.$ATTEMPT.gates.log"
  run_child "$CLONE" "$1/gates.txt" "$errors" 1800 \
    "$ROVER_LINK" gate "$1" --gates "$GATES"
  GATE_LINE="$(tail -n 1 "$1/gates.txt" | sed -n '/^GATES: [0-9]*\/[0-9]* PASSED$/p')"
  if [ -z "$GATE_LINE" ]; then
    RESULT=failed
    GATE_LINE="not evaluated"
    add_note "the gates could not be evaluated, see $(basename "$errors")"
  elif [ "$DONE_CELLS" -ne "$CELLS" ]; then
    GATE_LINE="$GATE_LINE (incomplete data)"
  fi
}

run_command() { # sets RESULT
  # Results of an earlier attempt must not pass for results of this one.
  if [ -f "$PLAN/reads/$NAME" ]; then rm -rf "${WORK:?}/results/$NAME"; fi
  mkdir -p "$WORK/results/$NAME"
  run_child "$CLONE" "$LOG" "$LOG" $((UNIT * 3 + 600)) \
    env RESULTS_DIR="$WORK/results" bash "$PLAN/commands/$NAME.sh"
  RESULT=ok
  if [ "$CHILD_RC" -ne 0 ]; then
    RESULT=failed
    add_note "exit code $CHILD_RC, last line: $(tail -n 1 "$LOG" | tr '\t' ' ')"
  fi
  if [ -n "$CHILD_HUNG" ]; then add_note "it was stopped because it printed nothing for too long"; fi
}

collect_all() { # also what a stopped session has not copied yet
  local folder
  COPY_FAILED=""
  for folder in "$WORK"/results/*/; do
    if ! collect "$(basename "$folder")"; then
      say "WARNING: could not copy the results of $(basename "$folder") to $OUT"
      COPY_FAILED=yes
    fi
  done
}

run_block() {
  local ended=""
  ATTEMPT=$(($(awk -F '\t' -v name="$NAME" '$1 == name { n++ } END { print n + 0 }' "$HISTORY") + 1))
  LOG="$OUT/logs/$NAME.$ATTEMPT.log"
  NOTE="" DONE_CELLS="" CONTENDED="" GATE_LINE="" CHILD_HUNG=""
  CHILD_BEFORE="" CHILD_PEAK="" CHILD_AFTER="" CHILD_SECONDS=""
  if ready_to_measure; then
    : >"$WORK/state/loads"
    printf '%s|%s|%s|%s\n' "$NAME" "$ATTEMPT" "$CELLS" "$(load1)" >"$WORK/state/running"
    say "$NAME: started (attempt $ATTEMPT), log in $LOG"
    if [ "$KIND" = sweep ]; then run_sweep; else run_command; fi
    # The result of a command is final, good or bad: running it again until it
    # passes would be choosing a result. Missing cells have no result yet.
    if [ "$RESULT" = ok ] || { [ "$KIND" = command ] && [ -z "$CHILD_HUNG" ]; }; then ended=yes; fi
  else
    RESULT="not run"
  fi
  # Before the stack comes down, which takes a while: a stop during that time
  # must not make a command run twice.
  record "$RESULT" "$NOTE"
  if [ -n "$ended" ]; then sweeps_read "$NAME" >"$WORK/state/done/$NAME"; fi
  if ! compose_down; then
    say "WARNING: the stack of $NAME could not be brought down"
    echo "$NAME" >>"$OUT/logs/stack-left"
  fi
  collect_all
  say "$NAME: $RESULT${GATE_LINE:+, $GATE_LINE}${NOTE:+ ($NOTE)}"
  write_summary "running"
}

on_stop() {
  if [ -z "${IMAGE_ID:-}" ]; then
    say "Stopped before anything was measured. Continue with --resume."
    return
  fi
  if [ -f "$WORK/state/running" ]; then record_interrupted "stopped by hand"; fi
  write_summary "stopped, not finished"
  say "Stopped. Continue with --resume."
}

# ------------------------------------------------------------------------ main

main() {
  local dry_run="" bad
  LIST="" OUT="" RESUME="" COPY_FAILED=""
  while [ "$#" -gt 0 ]; do
    case "$1" in
      --out | --work)
        if [ "$#" -lt 2 ] || [ -z "$2" ]; then usage; fi
        if [ "$1" = --out ]; then OUT="$(absolute "${2%/}")"; else WORK="$(absolute "${2%/}")"; fi
        shift
        ;;
      --resume) RESUME=yes ;;
      --dry-run) dry_run=yes ;;
      -*) usage ;;
      *)
        if [ -n "$LIST" ]; then usage; fi
        LIST="$(absolute "$1")"
        ;;
    esac
    shift
  done
  if [ -z "$LIST" ] || [ -z "$OUT" ]; then usage; fi
  [ -f "$LIST" ] || refuse "$LIST does not exist"
  clean_env

  if [ -n "$dry_run" ]; then
    command -v uv >/dev/null 2>&1 || refuse "uv is not installed"
    say "Plan for $LIST, checked against this checkout ($HERE/..)."
    say "A session checks it again in its own clone of ${RLS_REPO:-$DEFAULT_REPO} (${RLS_REF:-main})."
    # An isolated environment leaves the checkout's own .venv alone.
    (cd "$HERE/.." && uv run --isolated --frozen --no-dev python -B "$HERE/quiet_session_list.py" "$LIST") ||
      refuse "bad list"
    say "The load is now $(load1); a session starts only below $MAX_LOAD. Nothing was changed."
    exit 0
  fi

  need_tools git uv make docker
  require_quiet
  if [ -n "${RLS_PROJECT:-}" ]; then PROJECT="$RLS_PROJECT" && check_project; fi
  open_folders
  trap finish EXIT
  take_lock
  SESSION_LOG="$OUT/logs/session.log"
  if [ -n "$NEW" ]; then
    if ! cp "$LIST" "$OUT/list.yaml" || ! cp "$LIST" "$WORK/state/list.yaml" ||
      ! printf '%s\n' "$WORK" >"$OUT/logs/work-folder"; then
      refuse "cannot write to $OUT or $WORK"
    fi
  fi
  setting project "${RLS_PROJECT:-}" "rl-quiet-$(short_sum "$WORK")" && PROJECT="$SETTING"
  setting image "${RLS_IMAGE:-}" "rover-link:quiet-$(short_sum "$WORK")" && IMAGE="$SETTING"
  handle_signals # from here on there may be something to bring down
  setting repository "${RLS_REPO:-}" "$DEFAULT_REPO" && REPO="$SETTING"
  setting ref "${RLS_REF:-}" main && REF="$SETTING"
  export COMPOSE_PROJECT_NAME="$PROJECT" RL_IMAGE="$IMAGE"
  export RL_WAIT_QUIET="$MAX_LOAD" RL_WAIT_QUIET_MAX_S="$RLS_WAIT_MAX_S"
  keep_awake
  prepare
  touch "$HISTORY"
  record_session
  # A session that was killed outright may have left its stack running.
  compose_down || refuse "cannot bring down what is left of the compose project $PROJECT"
  rm -f "$OUT/logs/stack-left"
  if [ -f "$WORK/state/running" ]; then record_interrupted "the session was killed"; fi
  if [ -n "$RESUME" ]; then collect_all; fi
  write_summary "running"

  while IFS='|' read -r NAME KIND _ UNIT CELLS MATRIX REPS GATES OVERLAYS <&3; do
    if is_outdated "$NAME"; then
      say "$NAME: runs again, because a sweep it reads has changed"
    elif has_ended "$NAME"; then
      say "$NAME: ended earlier, skipped"
      continue
    fi
    run_block
  done 3<<<"$ROWS"

  bad="$(while IFS='|' read -r NAME _; do
    awk -F '\t' -v name="$NAME" '$1 == name { r = $3 } END { if (r != "ok") print name }' "$HISTORY"
  done <<<"$ROWS" | tr '\n' ' ')"
  bad="$bad${COPY_FAILED:+(copying the results) }"
  if [ -f "$OUT/logs/stack-left" ]; then bad="$bad(bringing down a stack) "; fi
  if [ -n "$bad" ]; then
    write_summary "finished, with FAILURES in: $bad"
    say "FINISHED WITH FAILURES: $bad"
  else
    write_summary "finished, every block ran to its end"
    say "FINISHED: every block ran to its end."
  fi
  say "$(sed -n '/^## Look at these/,$p' "$OUT/summary.md")"
  say "Results: $OUT/summary.md"
  say "The clone and the raw runs are in $WORK. Delete that folder and the image $IMAGE when you do not need them."
  if [ -n "$bad" ]; then exit 1; fi
  exit 0
}

main "$@"
