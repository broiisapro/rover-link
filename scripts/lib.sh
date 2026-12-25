# shellcheck shell=bash
# Shared by the scripts that measure on a fresh clone. Sourced, never run.
#
# shellcheck disable=SC2034 # most of these variables are read by the scripts
#
# Works with bash 3.2 (macOS) and bash 5 (Linux), so: no associative arrays, no
# mapfile, and no expansion of an array that may be empty.
#
# Settings from the environment, all optional:
#   RLS_REPO, RLS_REF     what to clone (the public repository, main)
#   RLS_PROJECT           compose project name (one of its own per work folder)
#   RLS_IMAGE             image name to build
#   RLS_POLL_S            seconds between two looks at a busy machine (30)
#   RLS_WAIT_MAX_S        longest wait for a quiet machine (1800)
#   RLS_SAMPLE_S          seconds between two load samples during a command (10)
#   RLS_STOP_S            how long an interrupted command may take to clean up (90)

MAX_LOAD=5
# A result does not count when the load went above this, for cells and commands alike.
MAX_PEAK=8
# A minute of measuring leaves about 80 MB behind, and an image takes a few GB.
FREE_TO_START_GB=15
FREE_TO_GO_ON_GB=5
RLS_POLL_S="${RLS_POLL_S:-30}"
RLS_WAIT_MAX_S="${RLS_WAIT_MAX_S:-1800}"
RLS_SAMPLE_S="${RLS_SAMPLE_S:-10}"
RLS_STOP_S="${RLS_STOP_S:-90}"
DEFAULT_REPO="https://github.com/broiisapro/rover-link.git"

WORK=""        # folder for the clone and the raw runs
CLONE=""       # the clone inside it
PROJECT=""     # compose project of this session
OVERLAYS=""    # compose overlays of the current block, separated by spaces
SESSION_LOG="" # say() writes here too, once it is set
CHILD=""       # process group of the running command
WATCHER=""     # process group of its watcher
KEEP_AWAKE=""  # pid of caffeinate
LAUNCHING=""
PENDING=""

say() {
  printf '%s\n' "$*" 2>/dev/null || true
  if [ -n "$SESSION_LOG" ]; then
    printf '%s %s\n' "$(date '+%H:%M:%S')" "$*" >>"$SESSION_LOG"
  fi
}

refuse() { # nothing was measured: exit code 2
  say "REFUSED: $*" >&2
  exit 2
}

# ---------------------------------------------------------------- load average

load1() { # prints nothing when the load cannot be read
  LC_ALL=C uptime 2>/dev/null |
    sed -n 's/.*load averages\{0,1\}: *\([0-9][0-9.]*\).*/\1/p'
}

is_quiet() { # is_quiet <load>: an unknown load is not quiet
  [ -n "$1" ] && awk -v a="$1" -v b="$MAX_LOAD" 'BEGIN { exit !(a + 0 < b + 0) }'
}

require_quiet() {
  local load
  load="$(load1)"
  is_quiet "$load" ||
    refuse "the 1-minute load is ${load:-unknown}, it must be below $MAX_LOAD to start"
}

nap() { # a sleep that a signal can end
  sleep "$1" >/dev/null 2>&1 &
  wait "$!"
}

wait_quiet() { # wait_quiet <what for>: fails when the longest wait is over
  local load start waited
  start="$(date +%s)"
  while :; do
    load="$(load1)"
    if is_quiet "$load"; then return 0; fi
    waited=$(($(date +%s) - start))
    if [ "$waited" -ge "$RLS_WAIT_MAX_S" ]; then return 1; fi
    say "$1: waiting, the load is ${load:-unknown} and must be below $MAX_LOAD ($waited s so far)"
    nap "$RLS_POLL_S"
  done
}

free_gb() { # free_gb <path>: whole GB free on the disk of a path, which may not exist yet
  local path="$1" free
  while [ ! -d "$path" ]; do path="$(dirname "$path")"; done
  free="$(df -Pk "$path" 2>/dev/null | awk 'NR == 2 && $4 ~ /^[0-9]+$/ { printf "%d", $4 / 1048576 }')"
  printf '%s\n' "${free:-0}"
}

highest() { # highest <file with one load per line>
  awk '$1 + 0 > m + 0 || NR == 1 { m = $1 } END { print m }' "$1"
}

contended_cells() { # contended_cells <summary.csv>: how many cells do not count
  awk -F , '
    NR == 1 { for (i = 1; i <= NF; i++) if ($i == "contended") column = i; next }
    column && $column != "False" { n++ }
    END { print (column ? n + 0 : "unknown") }' "$1"
}

# ------------------------------------------------------------------- processes

group_alive() { kill -0 -- "-$1" 2>/dev/null; }

wait_gone() { # wait_gone <group> <seconds>
  local end
  end=$(($(date +%s) + $2))
  while group_alive "$1"; do
    if [ "$(date +%s)" -ge "$end" ]; then return 1; fi
    sleep 0.1
  done
}

stop_group() { # ask first, so that the command can bring its own stack down
  kill -INT -- "-$1" 2>/dev/null
  wait_gone "$1" "$RLS_STOP_S" && return 0
  kill -TERM -- "-$1" 2>/dev/null
  wait_gone "$1" 10 && return 0
  kill -KILL -- "-$1" 2>/dev/null
  wait_gone "$1" 5
}

output_size() { cat "$@" 2>/dev/null | wc -c | tr -d ' '; }

watch_child() { # watch_child <group> <seconds of silence allowed> <output files...>
  local group="$1" silence="$2" size last="" since now
  shift 2
  trap - INT TERM HUP
  since="$(date +%s)"
  while group_alive "$group"; do
    if ! kill -0 "$$" 2>/dev/null; then
      # The script itself was killed outright. Nobody else is left to clean up.
      stop_group "$group"
      compose_down
      return
    fi
    load1 >>"$WORK/state/loads"
    size="$(output_size "$@")"
    now="$(date +%s)"
    if [ "$size" != "$last" ]; then
      last="$size"
      since="$now"
    elif [ $((now - since)) -ge "$silence" ]; then
      echo hung >"$WORK/state/hung"
      stop_group "$group"
      return
    fi
    sleep "$RLS_SAMPLE_S"
  done
}

# Runs a command in a process group of its own and waits for it. A signal to
# this script is therefore handled at once instead of after the command, which
# may take hours, and Ctrl-C reaches the command only through stopping().
# Sets CHILD_RC, CHILD_SECONDS, CHILD_BEFORE, CHILD_PEAK, CHILD_AFTER and
# CHILD_HUNG (not empty when it was stopped for being silent too long). The load
# samples are added to state/loads, which the caller empties to start a new peak.
run_child() { # run_child <folder> <stdout> <stderr> <seconds of silence> <command...>
  local dir="$1" out="$2" err="$3" silence="$4" start
  shift 4
  rm -f "$WORK/state/hung"
  CHILD_BEFORE="$(load1)"
  printf '%s\n' "${CHILD_BEFORE:-}" >>"$WORK/state/loads"
  start="$(date +%s)"
  LAUNCHING=yes
  set -m
  (
    cd "$dir" || exit 127
    trap - PIPE
    # A shell starts background jobs with SIGINT ignored, every child inherits
    # that, and bash cannot undo it. A sweep would then go on without the tools
    # that stop_group() has just ended.
    exec perl -e '$SIG{INT} = "DEFAULT"; exec { $ARGV[0] } @ARGV; exit 127' -- "$@"
  ) >>"$out" 2>>"$err" </dev/null &
  CHILD=$!
  watch_child "$CHILD" "$silence" "$out" "$err" >/dev/null 2>&1 </dev/null &
  WATCHER=$!
  set +m
  if [ -d "$WORK/lock" ]; then
    printf '%s\n' "$CHILD" "$WATCHER" >"$WORK/lock/groups"
  fi
  LAUNCHING=""
  if [ -n "$PENDING" ]; then stopping "$PENDING"; fi
  { wait "$CHILD"; } 2>/dev/null
  CHILD_RC=$?
  # Anything the command left running would disturb what comes next.
  if group_alive "$CHILD"; then stop_group "$CHILD"; fi
  CHILD=""
  # A watcher that is stopping a silent command has to finish that first.
  if [ -e "$WORK/state/hung" ]; then { wait "$WATCHER"; } 2>/dev/null; fi
  end_watcher
  CHILD_HUNG=""
  if [ -e "$WORK/state/hung" ]; then CHILD_HUNG=yes; fi
  CHILD_SECONDS=$(($(date +%s) - start))
  CHILD_AFTER="$(load1)"
  printf '%s\n' "${CHILD_AFTER:-}" >>"$WORK/state/loads"
  CHILD_PEAK="$(highest "$WORK/state/loads")"
}

end_watcher() {
  if [ -n "$WATCHER" ]; then
    kill -KILL -- "-$WATCHER" 2>/dev/null
    { wait "$WATCHER"; } 2>/dev/null
  fi
  WATCHER=""
}

keep_awake() { # ends by itself when this script ends
  if command -v caffeinate >/dev/null 2>&1; then
    caffeinate -i -s -w "$$" >/dev/null 2>&1 </dev/null &
    KEEP_AWAKE=$!
  fi
}

# Scripts set these two; both may read any variable of the script.
on_stop() { :; }

stopping() { # stopping <signal>: brings down what this session started, then ends
  if [ -n "$LAUNCHING" ]; then
    PENDING="$1"
    return
  fi
  trap '' INT TERM HUP
  say "Stopping. This takes up to $RLS_STOP_S s: the running command cleans up first."
  if [ -n "$CHILD" ]; then stop_group "$CHILD"; fi
  end_watcher
  if ! compose_down; then
    say "WARNING: could not bring the stack down. Do it by hand: docker compose -p $PROJECT down -v"
  fi
  on_stop
  case "$1" in
    INT) exit 130 ;;
    HUP) exit 129 ;;
    *) exit 143 ;;
  esac
}

finish() { # on every exit
  if [ -n "$KEEP_AWAKE" ]; then kill "$KEEP_AWAKE" 2>/dev/null; fi
  if [ -n "$WORK" ] && [ "$(cat "$WORK/lock/main" 2>/dev/null)" = "$$" ]; then
    rm -rf "$WORK/lock"
  fi
}

handle_signals() {
  # Without this, output piped into a program that Ctrl-C ends first would end
  # this script too, before it has brought its stack down.
  trap '' PIPE
  trap 'stopping INT' INT
  trap 'stopping TERM' TERM
  trap 'stopping HUP' HUP
  trap finish EXIT
}

take_lock() { # two sessions in one folder would measure each other
  local group main
  if [ -d "$WORK/lock" ]; then
    main="$(cat "$WORK/lock/main" 2>/dev/null)"
    if [ -n "$main" ] && kill -0 "$main" 2>/dev/null; then
      refuse "process $main is using $WORK. If that is not such a session, remove $WORK/lock"
    fi
    while read -r group; do
      if group_alive "$group"; then
        refuse "a command of the last session is still running (process group $group). Try again when it has ended; if it is something else, remove $WORK/lock"
      fi
    done < <(cat "$WORK/lock/groups" 2>/dev/null)
    rm -rf "$WORK/lock"
  fi
  mkdir "$WORK/lock" || refuse "could not lock $WORK"
  echo "$$" >"$WORK/lock/main"
}

# ----------------------------------------------------------------- environment

# Settings left over in the shell would change what is measured without a
# trace, and another Python environment would run another version of the code.
clean_env() {
  local name dropped=""
  for name in ${!RL_@} ${!COMPOSE_@} ${!GIT_@} ROS_DOMAIN_ID VIRTUAL_ENV PYTHONPATH PYTHONHOME \
    UV_PROJECT UV_PROJECT_ENVIRONMENT MAKEFLAGS MAKEFILES MFLAGS MAKELEVEL; do
    case "$name" in GIT_CONFIG* | GIT_SSH* | GIT_ASKPASS | GIT_TERMINAL_PROMPT) continue ;; esac
    if [ -n "${!name+set}" ]; then
      unset "$name"
      case "$name" in RL_* | COMPOSE_* | ROS_DOMAIN_ID) dropped="$dropped $name" ;; esac
    fi
  done
  # The harness reads the load with a decimal point.
  unset LC_ALL
  export LC_NUMERIC=C PYTHONUNBUFFERED=1 GIT_TERMINAL_PROMPT=0
  if [ -n "$dropped" ]; then say "Not used from your shell:$dropped"; fi
}

need_tools() {
  local tool
  for tool in perl "$@"; do
    command -v "$tool" >/dev/null 2>&1 || refuse "$tool is not installed"
  done
  docker info >/dev/null 2>&1 || refuse "Docker is not running"
}

absolute() { # absolute <path>: works for a path that does not exist yet
  case "$1" in
    /*) printf '%s\n' "$1" ;;
    *) printf '%s\n' "$PWD/${1#./}" ;;
  esac
}

short_sum() { printf '%s' "$1" | cksum | cut -d ' ' -f 1; }

is_empty_dir() { [ ! -e "$1" ] || { [ -d "$1" ] && [ -z "$(ls -A "$1")" ]; }; }

check_project() { # these stacks are brought down without asking
  case "$PROJECT" in
    rover-link) refuse "RLS_PROJECT must not be rover-link, the name of the everyday stack" ;;
    "" | [!a-z0-9]* | *[!a-z0-9_-]*) refuse "bad compose project name: '$PROJECT'" ;;
  esac
}

# --------------------------------------------------------------- clone, Docker

clone_repo() { # clone_repo <repository> <ref> <stdout> <stderr>: fills $CLONE
  local commit
  rm -rf "$CLONE.partial"
  run_child "$WORK" "$3" "$4" 1800 git clone -q --no-checkout "$1" "$CLONE.partial"
  if [ "$CHILD_RC" -ne 0 ]; then return 1; fi
  commit="$(git -C "$CLONE.partial" rev-parse -q --verify "refs/remotes/origin/$2^{commit}")" ||
    commit="$(git -C "$CLONE.partial" rev-parse -q --verify "$2^{commit}")" || {
    echo "$1 has no branch, tag or commit $2" >>"$4"
    return 1
  }
  git -C "$CLONE.partial" -c advice.detachedHead=false checkout -q --detach "$commit" \
    >>"$3" 2>>"$4" || return 1
  mv "$CLONE.partial" "$CLONE"
}

image_id() { docker image inspect "$1" --format '{{.Id}}' 2>/dev/null; }

compose_down() { # only ever this session's own project
  local file log="${SESSION_LOG:-/dev/null}" left args
  # Compose would take the name of the folder instead, which is somebody else's.
  if [ -z "$PROJECT" ]; then return 0; fi
  if [ ! -f "$CLONE/docker/compose.yaml" ]; then return 0; fi
  args=(compose -p "$PROJECT" --project-directory "$CLONE" -f "$CLONE/docker/compose.yaml")
  for file in $OVERLAYS; do args+=(-f "$CLONE/$file"); done
  docker "${args[@]}" down -v --remove-orphans >>"$log" 2>&1 || return 1
  left="$(docker ps -aq --filter "label=com.docker.compose.project=$PROJECT" 2>>"$log")" || return 1
  [ -z "$left" ]
}
