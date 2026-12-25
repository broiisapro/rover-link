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
router_links="$(mktemp)"
live_config="$(mktemp --suffix=.json5)"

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
connect = list(data["base_router_connect"])
# The override is split at every ';', so router_links writes such a list.
if side == "base" and not any(";" in endpoint for endpoint in connect):
    parts.append(f"connect/endpoints={json.dumps(connect)}")
print(";".join(parts))
PY
)"

# Several links to one router need two things that a fixed list cannot give.
#
# Zenoh reopens a lost link only if the link's own address is, letter for
# letter, in its list: numbers instead of names, `rel=` spelled out, no '#'.
# Otherwise a radio that comes back is never used again.
#
# It also opens the links one after the other and waits for each, so a radio
# that is down would block the ones behind it. The radios that answer come
# first. Opening them all at once is no way out: the first routing messages can
# then be lost over UDP, and nothing gets through at all.
cat >"$router_links" <<'PY'
import json
import re
import socket
import sys
import time

import yaml

config, endpoints, side, out, wait_s = sys.argv[1:6]
with open(endpoints, encoding="utf-8") as handle:
    links = list(yaml.safe_load(handle)["base_router_connect"])
with open(config, encoding="utf-8") as handle:
    text = handle.read()

if side == "base" and any(";" in link for link in links):
    parts = [re.fullmatch(r"(\w+)/([^:/]+):(\d+)(\?[^#]*)", link).groups() for link in links]
    hosts = {(host, int(port)): None for _, host, port, _ in parts}
    answered = []
    deadline = time.monotonic() + float(wait_s)
    asked_again = False
    while len(answered) < len(hosts) and not asked_again and time.monotonic() < deadline:
        # The router may have started after a radio was asked and before the next
        # one was. So once one has answered, the silent ones are asked once more.
        asked_again = bool(answered)
        for host, port in [link for link in hosts if link not in answered]:
            try:
                hosts[host, port] = socket.gethostbyname(host)
                socket.create_connection((hosts[host, port], port), timeout=1).close()
                answered.append((host, port))
            except OSError:
                pass
        time.sleep(0.2)
    for host, port in hosts:
        if (host, port) not in answered:
            print(f"entrypoint: {host} does not answer; its links come last", flush=True)
    parts.sort(key=lambda part: (part[1], int(part[2])) not in answered)
    # Without an address the name has to do. The link then opens later, but is
    # not reopened once it is lost.
    links = [
        f"{protocol}/{hosts[host, int(port)] or host}:{port}{options}"
        for protocol, host, port, options in parts
    ]
    empty = re.compile(r'^    endpoints: \[\n\s*// "<proto>/<address>"\n    \],', re.MULTILINE)
    text, count = empty.subn(lambda _: f"    endpoints: {json.dumps(links)},", text)
    if count != 1:
        sys.exit(f"entrypoint: no place for the connect endpoints in {config}")
with open(out, "w", encoding="utf-8") as handle:
    handle.write(text)
PY

# The router runs in its own session so signals reach the whole ros2-run
# process group. RUST_LOG at zenoh_transport=debug is what makes the router
# log the transport open/close lines the scraper below matches. When the router
# exits it is started again only if the scraper asked for that. Any other end
# goes into the events file, because the container's output is gone after a run.
: >"$router_log"
# shellcheck disable=SC2016 # the inner shell expands these, not this one
RUST_LOG="${RUST_LOG:-zenoh_transport=debug,zenoh=info}" \
ZENOH_ROUTER_CONFIG_URI="$live_config" \
ZENOH_CONFIG_OVERRIDE="$router_override" \
setsid bash -c '
  while true; do
    rm -f "$1"
    code=0
    {
      python3 "$2" "$3" "$4" "$5" "$ZENOH_ROUTER_CONFIG_URI" 5 >&3 2>&3 &&
        ros2 run rmw_zenoh_cpp rmw_zenohd
    } || code=$?
    if [ ! -e "$1" ]; then
      echo "entrypoint: zenoh router exited with code $code" >&3
      printf "{\"event\":\"router_exited\",\"t_ns\":%s,\"code\":%s}\n" "$(date +%s%N)" "$code" >>"$6"
      exit "$code"
    fi
  done
' router "$restart_flag" "$router_links" "$router_config" "$endpoints_config" "$side" "$events_file" 3>&1 >>"$router_log" 2>&1 &
router_pid=$!

for _ in $(seq 1 75); do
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
  echo "entrypoint: zenoh router did not listen on 7447 within 15 s; see $router_log" >&2
  kill -TERM -- "-$router_pid" 2>/dev/null || true
  exit 1
fi

# Session-event scraper. Patterns for rmw_zenoh 0.2.13 (Zenoh 1.10.1) at zenoh_transport=debug:
#   open:  "New transport opened between <self> and <remote> - whatami: <kind>"
#   close: "Closing transport with peer: <remote>"
# Only router-to-router transports are radio-link events; local client
# sessions are ignored.
#
# It also restarts a router that has lost track of the other one. Zenoh 1.10.1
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
python3 -u - "$router_log" "$events_file" "$restart_flag" "$profile" "$router_pid" <<'PY' &
import json
import os
import re
import signal
import sys
import time
from collections import deque
from pathlib import Path

log_path, events_path, restart_flag, profile, router_group = sys.argv[1:6]
lost_track = re.compile(
    r"Cannot find link|Could not find corresponding link in routers network"
    r"|unknown link mapping|unknown routing context id|from unknown router node_id"
    r"|unknown node mapping|Cannot find local psid for context"
)
LINES, WITHIN_S, PAUSE_S = 50, 5.0, 30.0
recent = deque(maxlen=LINES)
last_restart = float("-inf")


def restart_router(events):
    # Only the router of this script: on Linux the host sees the routers of every
    # container, so another one may have the same name.
    print("entrypoint: the router lost track of the other side; restarting it", flush=True)
    Path(restart_flag).touch()
    for comm in Path("/proc").glob("[0-9]*/comm"):
        try:
            pid = int(comm.parent.name)
            if comm.read_text().strip() == "rmw_zenohd" and os.getpgid(pid) == int(router_group):
                os.kill(pid, signal.SIGKILL)
        except (FileNotFoundError, ProcessLookupError):
            pass
    record = {"event": "router_restarted", "t_ns": time.time_ns()}
    events.write(json.dumps(record, separators=(",", ":")) + "\n")


ansi = re.compile(r"\x1b\[[0-9;]*m")
opened = re.compile(r"New transport opened between \S+ and (\S+) - whatami: (\w+)")
closed = re.compile(r"Closing transport with peer: (\S+)")

remote_kind = {}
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
                restart_router(events)
            continue
        match = opened.search(line)
        if match:
            zid, kind = match.group(1), match.group(2)
            remote_kind[zid] = kind
            if kind == "router":
                record = {"event": "session_restored", "t_ns": time.time_ns()}
                events.write(json.dumps(record, separators=(",", ":")) + "\n")
            continue
        match = closed.search(line)
        if match and remote_kind.get(match.group(1)) == "router":
            record = {"event": "session_lost", "t_ns": time.time_ns()}
            events.write(json.dumps(record, separators=(",", ":")) + "\n")
PY
scraper_pid=$!

# Job control gives the launch job a normal SIGINT disposition; without it a
# background job in a non-interactive shell inherits SIGINT ignored and ros2
# launch can never handle the forwarded interrupt.
set -m
ros2 launch rover_link_bringup "${side}.launch.py" &
launch_pid=$!

# RL_EXTRA_LAUNCH="<package> <launch file>" starts a second launch file next to
# this side's own nodes. If the image does not have it, or if it ends early, the
# side keeps running: driving by hand must not depend on it.
extra_pid=""
if [ -n "${RL_EXTRA_LAUNCH:-}" ]; then
  read -r extra_package extra_file <<<"$RL_EXTRA_LAUNCH"
  extra_prefix="$(ros2 pkg prefix "$extra_package" 2>/dev/null || true)"
  if [ -n "$extra_prefix" ] && [ -f "$extra_prefix/share/$extra_package/launch/$extra_file" ]; then
    echo "entrypoint: also launching $extra_package $extra_file"
    ros2 launch "$extra_package" "$extra_file" &
    extra_pid=$!
  else
    echo "entrypoint: $extra_package $extra_file is not in this image; continuing without it"
  fi
fi

# shellcheck disable=SC2329 # the trap below calls it
forward_sigint() {
  kill -INT "$launch_pid" 2>/dev/null || true
  if [ -n "$extra_pid" ]; then
    kill -INT "$extra_pid" 2>/dev/null || true
  fi
}
trap forward_sigint INT TERM

status=0
# After the trap fires, wait until the launch process has actually exited.
# Until then it may still be shutting its nodes down, and stopping the
# router first would tear the transport out from under them.
while kill -0 "$launch_pid" 2>/dev/null; do
  wait "$launch_pid" || status=$?
done
if [ -n "$extra_pid" ]; then
  kill -INT "$extra_pid" 2>/dev/null || true
  while kill -0 "$extra_pid" 2>/dev/null; do
    wait "$extra_pid" || true
  done
fi

kill -TERM "$scraper_pid" 2>/dev/null || true
kill -TERM -- "-$router_pid" 2>/dev/null || true
wait "$scraper_pid" 2>/dev/null || true
wait "$router_pid" 2>/dev/null || true
exit "$status"
