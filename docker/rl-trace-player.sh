#!/usr/bin/env bash
# Puts the trace player on the PATH. It needs no ROS environment. `exec` matters:
# the player removes its qdisc on SIGTERM, so the signal has to reach Python.
python3 /opt/rl/trace_player/rl_trace_player.py "$@"
exit $?
