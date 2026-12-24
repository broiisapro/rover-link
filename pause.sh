#!/usr/bin/env bash
# What can a container do about TCP's growing retry pause?
K="net.ipv4.tcp_rto_max_ms"
echo "kernel $(uname -r)"
run() { docker run --rm --entrypoint bash "$@"; }
echo "-- as the stack runs (NET_ADMIN)"
run --cap-add NET_ADMIN "$RL_IMAGE" -c "cat /proc/sys/net/ipv4/tcp_rto_max_ms; echo 5000 > /proc/sys/net/ipv4/tcp_rto_max_ms; cat /proc/sys/net/ipv4/tcp_rto_max_ms; grep ' /proc/sys ' /proc/mounts"
echo "-- set when the container starts"
run --sysctl "$K=5000" "$RL_IMAGE" -c "cat /proc/sys/net/ipv4/tcp_rto_max_ms"
echo "-- a setting this kernel does not have"
run --sysctl net.ipv4.tcp_no_such_thing=1 "$RL_IMAGE" -c "echo started"
echo "-- close one connection"
run --cap-add NET_ADMIN "$RL_IMAGE" -c '
python3 - <<PY
import socket, subprocess, time
server = socket.create_server(("127.0.0.1", 7447))
client = socket.create_connection(("127.0.0.1", 7447))
peer, _ = server.accept()
done = subprocess.run(["ss", "-K", "-tn", "dport", "=", ":7447"], capture_output=True, text=True)
print("ss code", done.returncode, done.stdout, done.stderr)
time.sleep(0.2)
client.settimeout(1)
try:
    print("client reads", client.recv(1))
except Exception as problem:
    print("client:", type(problem).__name__, problem)
PY'
exit 0
