#!/usr/bin/env bash
# Cut the radio link of one running tuned stack again and again, each time for
# longer than the session timeout, and see whether everything flows again.
set -uo pipefail
label="$1"; cycles="$2"; cut_s="$3"; fails=0; udp_first=0; mapping=0; sessions=0; restarts=0
export RL_PROFILE=tuned RL_RERUN_MODE=off RL_RUN_DIR=/runs/outage COMPOSE_PROJECT_NAME=rl-outage
mkdir -p runs/outage evidence
dc() { docker compose --project-directory . -f docker/compose.yaml "$@"; }
in_base() { dc exec -T base bash -c "$1"; }
iface() { dc exec -T "$1" bash -c "ip -o route get \$(getent ahostsv4 $2 | head -n1 | cut -d' ' -f1)" | grep -oE 'dev [^ ]+' | cut -d' ' -f2; }
opened() { in_base "grep -a 'New transport link opened' /runs/outage/base/zenohd.log" | grep -oE 'src: (tcp|udp)' | cut -d' ' -f2; }
unknown() { in_base "cat /runs/outage/*/zenohd.log | grep -ac 'unknown link mapping'"; }
lost() { in_base "grep -c session_lost /runs/outage/base/zenoh_events.jsonl"; }
restarted() { in_base "cat /runs/outage/*/zenoh_events.jsonl | grep -c router_restarted"; }
sizes() { in_base "find /runs/outage -name '*.jsonl' ! -name 'zenoh_events*' -printf '%P %s\n'" | sort; }
grown() { sizes > /tmp/a; sleep 10; sizes > /tmp/b; join /tmp/a /tmp/b | awk '$3>$2 {print $1}'; }
ready() { dc exec -T "$1" /opt/rl/ready.sh --timeout "$2" 2>&1 | tail -n 1; }

dc up -d >/dev/null 2>&1
for side in rover base; do
  for _ in $(seq 1 150); do dc exec -T "$side" ss -tln 2>/dev/null | grep -q ':7447' && break; sleep 0.2; done
  echo "start $side: $(ready $side 60)"
done
R=$(iface rover base); B=$(iface base rover); echo "interfaces: rover $R, base $B"
grown > /tmp/before; echo "logs that grow while healthy: $(tr '\n' ' ' < /tmp/before)"
for i in $(seq 1 "$cycles"); do
  n=$(opened | wc -l); l=$(lost); u=$(unknown); q=$(restarted)
  dc exec -T rover tc qdisc replace dev "$R" root netem loss 100% || exit 1
  dc exec -T base tc qdisc replace dev "$B" root netem loss 100% || exit 1
  sleep "$cut_s"
  dc exec -T rover tc qdisc del dev "$R" root || exit 1
  dc exec -T base tc qdisc del dev "$B" root || exit 1
  t0=$(date +%s); rr=$(ready rover 60); rb=$(ready base 60); t1=$(date +%s)
  grown > /tmp/after; dead=$(comm -23 /tmp/before /tmp/after | tr '\n' ' ')
  order=$(opened | tail -n +$((n + 1)) | tr '\n' ' '); closed=$(( $(lost) - l )); new=$(( $(unknown) - u ))
  again=$(( $(restarted) - q )); restarts=$((restarts + again))
  [ "$closed" -gt 0 ] && sessions=$((sessions + 1))
  [ "${order%% *}" = udp ] && udp_first=$((udp_first + 1))
  [ "$new" -gt 0 ] && mapping=$((mapping + 1))
  if [[ $rr == READY* && $rb == READY* && -z $dead ]]; then verdict=BACK; else
    verdict=FAILED; fails=$((fails + 1)); fi
  echo "$label $i $verdict in $((t1 - t0)) s; sessions lost: $closed; links opened: ${order:-none}; unknown mapping: $new; router restarts: $again"
  if [ $verdict = FAILED ] || [ "$again" -gt 0 ]; then
    for side in rover base; do in_base "cat /runs/outage/$side/zenohd.log" > "evidence/$label-$i-$side.log"; done
  fi
  if [ $verdict = FAILED ]; then
    echo "  rover: $rr"; echo "  base: $rb"; echo "  logs that stopped: ${dead:-none}"
    for side in rover base; do
      in_base "cat /runs/outage/$side/zenohd.log" > "evidence/$label-$i-$side.log"
      dc exec -T $side ss -tuanp > "evidence/$label-$i-$side-ss.txt" 2>&1
    done
    sleep 60; echo "  60 s later: rover $(ready rover 20) | base $(ready base 20)"
    dc restart -t 5 >/dev/null 2>&1; sleep 15; echo "  after a restart: rover $(ready rover 60) | base $(ready base 60)"
  fi
done
echo "RESULT $label: $fails of $cycles outages did not recover; session lost in $sessions; udp first in $udp_first; unknown mapping in $mapping; router restarts $restarts"
dc down -v -t 2 >/dev/null 2>&1
