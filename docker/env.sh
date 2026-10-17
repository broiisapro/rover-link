#!/usr/bin/env bash
# ROS 2 and Rover Link workspace environment. Sourced by the entrypoint, the
# `ros2` wrapper and interactive shells.

# The ROS setup scripts reference unset variables, so nounset is disabled
# around them and restored afterwards if the caller had it on.
if [[ $- == *u* ]]; then
  _rl_restore_nounset=1
  set +u
fi

if [ -f /opt/ros/jazzy/setup.bash ]; then
  # shellcheck disable=SC1091
  source /opt/ros/jazzy/setup.bash
fi

if [ -f /opt/rl/ros_ws/install/setup.bash ]; then
  # shellcheck disable=SC1091
  source /opt/rl/ros_ws/install/setup.bash
fi

if [ "${_rl_restore_nounset:-0}" = "1" ]; then
  unset _rl_restore_nounset
  set -u
fi
