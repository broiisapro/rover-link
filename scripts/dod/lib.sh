# shellcheck shell=bash
# Shared by the scripts that check whether a phase is finished. Sourced, never
# run. A phase script defines steps(), which calls step() once per command, and
# a check_<step>() function for every step that has more to check than its exit
# code. on_stop() runs after a signal. The last line is dod_main <phase> "$@".

# shellcheck source=scripts/lib.sh
. "$(dirname "${BASH_SOURCE[0]}")/../lib.sh" || exit 2

STEP=0
PASSED=""  # names of the steps that passed
FAILED=0
DRY_RUN=""
RESULT=""  # the result file
OUT_FILE=""
ERR_FILE=""
WHY=""     # why the current step fails
NOTE=""    # worth knowing, but not a failure

report() { # to the terminal and the result file
  printf '%s\n' "$*" 2>/dev/null || true
  printf '%s\n' "$*" >>"$RESULT"
}

why() { WHY="${WHY:+$WHY; }$*"; }

first_line() { head -n 1 "$OUT_FILE"; }
last_line() { tail -n 1 "$OUT_FILE"; }

expect_last_line() { # expect_last_line <exact text>
  [ "$(last_line)" = "$1" ] || why "last line is \"$(last_line)\", expected \"$1\""
}

expect_file() { # expect_file <path in the clone>
  [ -s "$CLONE/$1" ] || why "$1 is missing or empty"
}

missing_need() { # missing_need <needs...>: prints the first one that is not there
  local need
  for need in "$@"; do
    case "$need" in
      */*) if [ ! -e "$CLONE/$need" ]; then echo "$need does not exist" && return; fi ;;
      *) case " $PASSED " in *" $need "*) ;; *) echo "the step '$need' did not pass" && return ;; esac ;;
    esac
  done
}

# step <name> <needs> <what is expected> <command...>
# needs: steps that must have passed and files that must exist, separated by
# spaces. Only what the command cannot do without belongs there: after a
# failure, everything that can still tell something runs.
step() {
  local name="$1" needs="$2" expected="$3" missing verdict load
  shift 3
  STEP=$((STEP + 1))
  if [ -n "$DRY_RUN" ]; then
    printf '%2d. %-16s %s\n    %-16s -> %s\n' "$STEP" "$name" "$*" "" "$expected"
    return
  fi
  WHY="" NOTE=""
  # shellcheck disable=SC2086 # a list of words
  missing="$(missing_need $needs)"
  if [ -n "$missing" ]; then
    FAILED=$((FAILED + 1))
    report "$(printf 'FAIL  %2d %-16s not run: %s' "$STEP" "$name" "$missing")"
    return
  fi
  OUT_FILE="$(printf '%s/logs/%02d-%s.out' "$WORK" "$STEP" "$name")"
  ERR_FILE="${OUT_FILE%.out}.err"
  : >"$WORK/state/loads"
  say "      $STEP $name: $*"
  if [ "$name" = clone ]; then
    CHILD_RC=0
    clone_repo "$REPO" "$REF" "$OUT_FILE" "$ERR_FILE" || CHILD_RC=1
  else
    run_child "$CLONE" "$OUT_FILE" "$ERR_FILE" 3600 "$@"
  fi
  if [ -n "$CHILD_HUNG" ]; then why "stopped after an hour without output"; fi
  if [ "$CHILD_RC" -ne 0 ]; then
    why "exit code $CHILD_RC, last line: $(cat "$OUT_FILE" "$ERR_FILE" | tail -n 1)"
  elif [ "$(type -t "check_$name")" = function ]; then
    "check_$name"
  fi
  load="load ${CHILD_BEFORE:-?}, peak ${CHILD_PEAK:-?}, after ${CHILD_AFTER:-?}"
  if [ -z "$WHY" ]; then
    verdict=PASS
    PASSED="$PASSED $name"
  else
    verdict=FAIL
    FAILED=$((FAILED + 1))
  fi
  report "$(printf '%s  %2d %-16s %5d s  %s' "$verdict" "$STEP" "$name" "$CHILD_SECONDS" "$load")"
  if [ -n "$WHY" ]; then report "         $WHY (see ${OUT_FILE#"$WORK"/})"; fi
  if [ -n "$NOTE" ]; then report "         note: $NOTE"; fi
}

# A step whose numbers a busy machine would spoil waits for a quiet one first.
# The wait is not part of the time of the step.
quiet_step() {
  if [ -z "$DRY_RUN" ] && [ -z "$(missing_need clone image)" ] && ! wait_quiet "$1"; then
    report "      $1 starts on a busy machine: not quiet within $RLS_WAIT_MAX_S s"
  fi
  step "$@"
}

dod_usage() {
  echo "usage: $0 [--dry-run] [--work <folder>]" >&2
  exit 2
}

dod_main() { # dod_main <phase> <arguments of the script...>
  local phase="$1"
  shift
  while [ "$#" -gt 0 ]; do
    case "$1" in
      --dry-run) DRY_RUN=yes ;;
      --work)
        if [ "$#" -lt 2 ] || [ -z "$2" ]; then dod_usage; fi
        WORK="$(absolute "${2%/}")"
        shift
        ;;
      *) dod_usage ;;
    esac
    shift
  done
  clean_env
  WORK="${WORK:-$HOME/rover-link-dod/$phase-$(date '+%Y%m%d-%H%M%S')}"
  CLONE="$WORK/rover-link"
  REPO="${RLS_REPO:-$DEFAULT_REPO}"
  REF="${RLS_REF:-main}"
  PROJECT="${RLS_PROJECT:-rl-dod-$phase-$(short_sum "$WORK")}"
  IMAGE="${RLS_IMAGE:-rover-link:dod-$phase-$(short_sum "$WORK")}"
  check_project
  if [ -n "$DRY_RUN" ]; then
    echo "Plan for $phase, on a new clone of $REPO ($REF) in $WORK:"
    steps
    echo "The load is now $(load1); the check starts only below $MAX_LOAD. Nothing was changed."
    exit 0
  fi

  need_tools git uv make docker
  require_quiet
  is_empty_dir "$WORK" || refuse "$WORK is not empty"
  mkdir -p "$WORK/state" "$WORK/logs" || refuse "cannot create $WORK"
  handle_signals
  take_lock
  RESULT="$WORK/result.txt"
  # shellcheck disable=SC2034 # say() reads it
  SESSION_LOG="$WORK/logs/session.log"
  export COMPOSE_PROJECT_NAME="$PROJECT" RL_IMAGE="$IMAGE"
  keep_awake
  report "Check of $phase, $(date -u '+%Y-%m-%d %H:%M UTC'), $REPO ($REF)"
  report "$(docker info --format 'Docker {{.ServerVersion}}, {{.NCPU}} CPUs, {{.MemTotal}} bytes of memory')"
  steps
  compose_down || report "WARNING: the stack of project $PROJECT could not be brought down"
  report "Commit $(git -C "$CLONE" rev-parse HEAD 2>/dev/null || echo unknown), image $(image_id "$IMAGE" || echo unknown)"
  if [ "$FAILED" -gt 0 ]; then
    report "RESULT: FAIL, $FAILED of $STEP steps failed"
  else
    report "RESULT: PASS, all $STEP steps passed"
  fi
  echo "Result: $RESULT. You can delete $WORK and the image $IMAGE when you do not need them."
  if [ "$FAILED" -gt 0 ]; then exit 1; fi
  exit 0
}
