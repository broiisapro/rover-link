#!/usr/bin/env bash
# Build and test the ROS workspace in a throwaway copy, so the workspace baked
# into the image stays untouched. Fails on build errors and on any failing
# test, and prints colcon's summary line last.
set -euo pipefail

work_dir="$(mktemp -d)"
trap 'rm -rf "$work_dir"' EXIT

cp -r /opt/rl/ros_ws/src "$work_dir/src"

# The ROS setup scripts reference unset variables, so nounset is disabled
# around them. Only the ROS underlay is sourced: the temp build must not see
# the workspace baked into the image.
set +u
# shellcheck disable=SC1091
source /opt/ros/jazzy/setup.bash
set -u

cd "$work_dir"
colcon build --event-handlers console_cohesion+
# `colcon test` exits 0 even when tests fail, so the result check below is
# what makes this script fail on failing tests.
colcon test --event-handlers console_cohesion+
colcon test-result --verbose
