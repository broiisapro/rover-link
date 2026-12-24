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

# Wait until every peer name the router connects to resolves. Both containers
# start at the same moment, so the base can be ahead of the rover's DNS entry.
# Zenoh retries a tcp/ address whose name does not resolve yet, but for a udp/
# address it gives up and the router exits, which leaves the side without a
# router for good.
python3 - "$endpoints_config" "$side" <<'PY'
import re
import socket
import sys
import time

import yaml

TIMEOUT_S = 30.0

path, side = sys.argv[1], sys.argv[2]
with open(path, encoding="utf-8") as handle:
    endpoints = yaml.safe_load(handle).get(f"{side}_router_connect") or []
# "udp/rover:7447?rel=0#so_sndbuf=32768" -> "rover"
addresses = [re.split(r"[?#]", url.split("/", 1)[1])[0] for url in endpoints]
hosts = {address.rpartition(":")[0].strip("[]") for address in addresses}
started = time.monotonic()
for host in sorted(hosts):
    waited = False
    while True:
        try:
            socket.getaddrinfo(host, None)
            break
        except socket.gaierror as error:
            if time.monotonic() - started >= TIMEOUT_S:
                sys.exit(f"entrypoint: {host!r} did not resolve within {TIMEOUT_S:.0f} s: {error}")
            waited = True
            time.sleep(0.1)
    if waited:
        print(f"entrypoint: waited {time.monotonic() - started:.1f} s for the name {host!r}")
PY

# The router runs in its own session so signals reach the whole ros2-run
# process group. RUST_LOG at zenoh_transport=debug is what makes the router
# log the transport open/close lines the scraper below matches.
RUST_LOG="${RUST_LOG:-zenoh_transport=debug,zenoh=info}" \
ZENOH_ROUTER_CONFIG_URI="$router_config" \
ZENOH_CONFIG_OVERRIDE="$router_override" \
setsid ros2 run rmw_zenoh_cpp rmw_zenohd >"$router_log" 2>&1 &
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
python3 -u - "$router_log" "$events_file" <<'PY' &
import json
import re
import sys
import time

log_path, events_path = sys.argv[1], sys.argv[2]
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

forward_sigint() {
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
