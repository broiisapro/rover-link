#!/usr/bin/env bash
# Container entrypoint: starts the side's Zenoh router, scrapes its log for
# link session events, then launches this side's nodes. With arguments it
# runs the given command instead (used by `docker compose ... exec` and
# `docker run ... <cmd>`).
set -euo pipefail

# shellcheck disable=SC1091
source /opt/rl/env.sh

if [ "$#" -gt 0 ]; then
  exec "$@"
fi

side="${RL_SIDE:-}"
profile="${RL_PROFILE:-}"
config_dir="${RL_CONFIG_DIR:-/opt/rl/configs}"
run_dir="${RL_RUN_DIR:-}"

if [ "$side" != "rover" ] && [ "$side" != "base" ]; then
  echo "entrypoint: RL_SIDE must be 'rover' or 'base' (got '${side}')" >&2
  exit 1
fi
if [ -z "$profile" ]; then
  echo "entrypoint: RL_PROFILE is not set" >&2
  exit 1
fi
if [ -z "$run_dir" ]; then
  echo "entrypoint: RL_RUN_DIR is not set" >&2
  exit 1
fi

router_config="$config_dir/profiles/$profile/zenoh_router.json5"
endpoints_config="$config_dir/profiles/$profile/endpoints.yaml"
if [ ! -f "$router_config" ]; then
  echo "entrypoint: router config not found: $router_config" >&2
  exit 1
fi
if [ ! -f "$endpoints_config" ]; then
  echo "entrypoint: endpoints config not found: $endpoints_config" >&2
  exit 1
fi

mkdir -p "$run_dir/$side"
router_log="$run_dir/$side/zenohd.log"
events_file="$run_dir/$side/zenoh_events.jsonl"
restart_flag="$(mktemp -u)"

# Router overrides: the endpoints from endpoints.yaml plus scouting disabled.
# The rover router connects to nothing; the base router connects to the rover.
router_override="$(python3 - "$endpoints_config" "$side" <<'PY'
import json
import sys

import yaml

path, side = sys.argv[1], sys.argv[2]
with open(path, encoding="utf-8") as handle:
    data = yaml.safe_load(handle)
parts = [
    "scouting/multicast/enabled=false",
    "scouting/gossip/enabled=false",
    f"listen/endpoints={json.dumps(list(data[f'{side}_router_listen']))}",
]
if side == "base":
    parts.append(f"connect/endpoints={json.dumps(list(data['base_router_connect']))}")
print(";".join(parts))
PY
)"

# The router runs in its own session so signals reach the whole ros2-run
# process group. RUST_LOG at zenoh_transport=debug is what makes the router
# log the transport open/close lines the scraper below matches. When the router
# exits it is started again only if the scraper asked for that.
: >"$router_log"
RUST_LOG="${RUST_LOG:-zenoh_transport=debug,zenoh=info}" \
ZENOH_ROUTER_CONFIG_URI="$router_config" \
ZENOH_CONFIG_OVERRIDE="$router_override" \
setsid bash -c '
  while true; do
    rm -f "$1"
    code=0
    ros2 run rmw_zenoh_cpp rmw_zenohd || code=$?
    if [ ! -e "$1" ]; then
      echo "entrypoint: zenoh router exited with code $code" >&3
      exit "$code"
    fi
  done
' router "$restart_flag" 3>&1 >>"$router_log" 2>&1 &
router_pid=$!

for _ in $(seq 1 50); do
  if ss -tln 2>/dev/null | awk '{print $4}' | grep -qE '[:.]7447$'; then
    break
  fi
  if ! kill -0 "$router_pid" 2>/dev/null; then
    echo "entrypoint: zenoh router exited during startup; see $router_log" >&2
    exit 1
  fi
  sleep 0.2
done
if ! ss -tln 2>/dev/null | awk '{print $4}' | grep -qE '[:.]7447$'; then
  echo "entrypoint: zenoh router did not listen on 7447 within 10 s; see $router_log" >&2
  kill -TERM -- "-$router_pid" 2>/dev/null || true
  exit 1
fi

# Session-event scraper. Provisional patterns for rmw_zenoh 0.2.11 (Zenoh
# 1.8.0) at zenoh_transport=debug:
#   open:  "New transport opened between <self> and <remote> - whatami: <kind>"
#   close: "Closing transport with peer: <remote>"
# Only router-to-router transports are radio-link events; local client
# sessions are ignored.
#
# It also restarts the router in two cases.
#
# First, when it gives up its last session with the other router because it heard
# nothing for too long. After a long outage the two sides give up at different
# times. If they meet again in between, the side that still has the old session
# adds the new links to it, because it goes by the router's ID. It then never
# announces its topics to the other side again: both links are up and nothing gets
# through, for good. A restarted router has a new ID and cannot be mistaken. It
# costs nothing, because at that moment there is no link anyway. When the other
# router was restarted, the connection ends at once instead, and that one already
# has a new ID.
#
# Second, when it has lost track of the other one. Zenoh 1.10.1
# can close a dead session a second time after the new one is open, and then
# drops the live router from its routing. Both links stay up, almost nothing is
# forwarded, and it does not recover (eclipse-zenoh/zenoh#2864). The router then
# logs about 90 of the lines below per second. A single burst of 15 was seen on
# a link that went on working, so a restart takes 50 within 5 seconds.
#
# These lines can come from the healthy router: it no longer understands what
# the other one sends. Restarting either of the two is enough, because a new
# router has a new ID and both then build up their routing from nothing.
#
# baseline stands for the stock settings, so it gets no such help.
python3 -u - "$router_log" "$events_file" "$restart_flag" "$profile" <<'PY' &
import json
import os
import re
import signal
import sys
import time
from collections import deque
from pathlib import Path

log_path, events_path, restart_flag, profile = sys.argv[1:5]
lost_track = re.compile(
    r"Cannot find link|Could not find corresponding link in routers network"
    r"|unknown link mapping|unknown routing context id|from unknown router node_id"
    r"|unknown node mapping|Cannot find local psid for context"
)
LINES, WITHIN_S, PAUSE_S = 50, 5.0, 30.0
recent = deque(maxlen=LINES)
last_restart = float("-inf")


def restart_router(events, why):
    print(f"entrypoint: {why}; restarting the router", flush=True)
    Path(restart_flag).touch()
    for comm in Path("/proc").glob("[0-9]*/comm"):
        try:
            if comm.read_text().strip() == "rmw_zenohd":
                os.kill(int(comm.parent.name), signal.SIGKILL)
        except (FileNotFoundError, ProcessLookupError):
            pass
    record = {"event": "router_restarted", "t_ns": time.time_ns()}
    events.write(json.dumps(record, separators=(",", ":")) + "\n")


ansi = re.compile(r"\x1b\[[0-9;]*m")
opened = re.compile(r"New transport opened between \S+ and (\S+) - whatami: (\w+)")
closed = re.compile(r"Closing transport with peer: (\S+)")
silent = re.compile(r"RX task failed: .*: expired after|Unable to push non droppable")

remote_kind = {}
live = set()  # the other routers this one has a session with
gave_up = False  # a link of the newest session heard nothing for too long
with open(log_path, encoding="utf-8", errors="replace") as log, \
        open(events_path, "a", encoding="utf-8", buffering=1) as events:
    while True:
        line = log.readline()
        if not line:
            time.sleep(0.2)
            continue
        line = ansi.sub("", line)
        if lost_track.search(line):
            now = time.monotonic()
            recent.append(now)
            enough = len(recent) == LINES and now - recent[0] <= WITHIN_S
            if profile != "baseline" and enough and now - last_restart > PAUSE_S:
                last_restart = now
                recent.clear()
                restart_router(events, "the router lost track of the other side")
                live.clear()
            continue
        if silent.search(line):
            gave_up = True
            continue
        match = opened.search(line)
        if match:
            zid, kind = match.group(1), match.group(2)
            remote_kind[zid] = kind
            if kind == "router":
                live.add(zid)
                gave_up = False
                record = {"event": "session_restored", "t_ns": time.time_ns()}
                events.write(json.dumps(record, separators=(",", ":")) + "\n")
            continue
        match = closed.search(line)
        if match and remote_kind.get(match.group(1)) == "router":
            record = {"event": "session_lost", "t_ns": time.time_ns()}
            events.write(json.dumps(record, separators=(",", ":")) + "\n")
            # Zenoh can close one session twice, and after a restart of the other
            # router its old session ends while the new one is in use.
            if live == {match.group(1)} and gave_up and profile != "baseline":
                restart_router(events, "the other side was silent for too long")
            live.discard(match.group(1))
            gave_up = False
PY
scraper_pid=$!

# Job control gives the launch job a normal SIGINT disposition; without it a
# background job in a non-interactive shell inherits SIGINT ignored and ros2
# launch can never handle the forwarded interrupt.
set -m
ros2 launch rover_link_bringup "${side}.launch.py" &
launch_pid=$!

forward_sigint() {
  # The other side may stop first, and that is no reason to restart the router.
  kill -TERM "$scraper_pid" 2>/dev/null || true
  kill -INT "$launch_pid" 2>/dev/null || true
}
trap forward_sigint INT TERM

status=0
# After the trap fires, wait until the launch process has actually exited.
# Until then it may still be shutting its nodes down, and stopping the
# router first would tear the transport out from under them.
while kill -0 "$launch_pid" 2>/dev/null; do
  wait "$launch_pid" || status=$?
done

kill -TERM "$scraper_pid" 2>/dev/null || true
kill -TERM -- "-$router_pid" 2>/dev/null || true
wait "$scraper_pid" 2>/dev/null || true
wait "$router_pid" 2>/dev/null || true
exit "$status"
