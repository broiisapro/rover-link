#!/usr/bin/env bash
# Readiness check wrapper: source the ROS environment, then run ready.py.
set -euo pipefail

# shellcheck disable=SC1091
source /opt/rl/env.sh

exec python3 /opt/rl/ready.py "$@"
