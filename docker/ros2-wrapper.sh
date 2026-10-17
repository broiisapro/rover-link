#!/usr/bin/env bash
# `ros2` wrapper so that `docker compose ... exec <side> ros2 ...` works
# without manually sourcing the ROS environment first.

# shellcheck disable=SC1091
source /opt/rl/env.sh

exec /opt/ros/jazzy/bin/ros2 "$@"
