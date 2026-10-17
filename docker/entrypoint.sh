#!/usr/bin/env bash
# Container entrypoint. The full stack start (Zenoh router plus bringup
# launch) is added by a later change; until then run any given command and
# idle otherwise.
set -euo pipefail

# shellcheck disable=SC1091
source /opt/rl/env.sh

if [ "$#" -gt 0 ]; then
  exec "$@"
fi

echo "entrypoint: stack start not implemented yet"
exec sleep infinity
