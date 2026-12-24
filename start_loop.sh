#!/usr/bin/env bash
# Start and stop a tuned stack many times. Notes which router link was up first
# and keeps the router logs of every start that fails.
set -uo pipefail
label="$1"; cycles="$2"; fails=0; udp_first=0; broken_map=0
export RL_PROFILE=tuned RL_RERUN_MODE=off
mkdir -p evidence
dc() { docker compose --project-directory . -f docker/compose.yaml "$@"; }
for i in $(seq 1 "$cycles"); do
  export RL_RUN_DIR=/runs/loop-$i COMPOSE_PROJECT_NAME=rl-loop-$i
  mkdir -p "runs/loop-$i"
  dc up -d >/dev/null 2>&1
  ok=1
  for side in rover base; do
    for _ in $(seq 1 150); do dc exec -T "$side" ss -tln 2>/dev/null | grep -q ':7447' && break; sleep 0.2; done
    out=$(dc exec -T "$side" /opt/rl/ready.sh --timeout 20 2>&1) || { ok=0; echo "  $side: $(tail -n 1 <<<"$out")"; }
  done
  base_log="runs/loop-$i/base/zenohd.log"; rover_log="runs/loop-$i/rover/zenohd.log"
  first=$(sudo grep -a 'New transport link opened' "$base_log" | head -n 1 | grep -oE 'src: (tcp|udp)' | cut -d' ' -f2)
  [ "$first" = udp ] && udp_first=$((udp_first + 1))
  unknown=$(sudo grep -ac 'unknown link mapping' "$rover_log")
  [ "$unknown" -gt 0 ] && broken_map=$((broken_map + 1))
  echo "$label $i $([ $ok = 1 ] && echo READY || echo FAILED) first link: ${first:-none}, unknown mapping lines: $unknown"
  if [ $ok = 0 ]; then
    fails=$((fails + 1)); mkdir -p "evidence/$label-$i"
    sudo cp "$base_log" "evidence/$label-$i/base.log"; sudo cp "$rover_log" "evidence/$label-$i/rover.log"
  fi
  dc down -v -t 2 >/dev/null 2>&1
done
sudo chown -R "$(id -u)" evidence
echo "RESULT $label: $fails of $cycles starts failed; udp first in $udp_first; unknown mapping in $broken_map"
