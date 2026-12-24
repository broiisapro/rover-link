#!/usr/bin/env bash
# Start and stop the stack many times in one start order; keep all evidence of a start that fails.
set -uo pipefail
order="$1"; cycles="$2"; fails=0
mkdir -p evidence
for i in $(seq 1 "$cycles"); do
  profile=tuned; [ $((i % 2)) = 0 ] && profile=baseline
  export RL_PROFILE=$profile RL_RUN_DIR=/runs/loop-$i COMPOSE_PROJECT_NAME=rl-loop-$i RL_RERUN_MODE=off
  dc() { docker compose --project-directory . -f docker/compose.yaml "$@"; }
  mkdir -p "runs/loop-$i"
  case "$order" in
    together) dc up -d >/dev/null 2>&1 ;;
    base-first) dc up -d --no-deps base >/dev/null 2>&1; sleep 4; dc up -d --no-deps rover >/dev/null 2>&1 ;;
    rover-first) dc up -d --no-deps rover >/dev/null 2>&1; sleep 4; dc up -d --no-deps base >/dev/null 2>&1 ;;
  esac
  ok=1; t0=$(date +%s)
  for side in rover base; do
    # As the tests do: a session made before the local router listens never connects.
    for _ in $(seq 1 150); do dc exec -T "$side" ss -tln 2>/dev/null | grep -q ':7447' && break; sleep 0.2; done
    out=$(dc exec -T "$side" /opt/rl/ready.sh --timeout 30 2>&1); rc=$?
    [ $rc = 0 ] || { ok=0; echo "  $side: $(tail -n 1 <<<"$out")"; }
  done
  echo "$order $i $profile $([ $ok = 1 ] && echo READY || echo FAILED) $(( $(date +%s) - t0 ))s load $(cut -d' ' -f1 /proc/loadavg)"
  if [ $ok = 0 ]; then
    fails=$((fails + 1)); e=evidence/$order-$i-$profile; mkdir -p "$e"
    for side in rover base; do
      dc exec -T "$side" ss -tunap > "$e/$side-ss.txt" 2>&1
      dc exec -T "$side" getent hosts rover > "$e/$side-dns.txt" 2>&1
      dc logs --no-color "$side" > "$e/$side-container.txt" 2>&1
      sudo cp "runs/loop-$i/$side/zenohd.log" "$e/$side-zenohd.log"
    done
    docker inspect -f '{{.Name}} {{.State.StartedAt}}' $(dc ps -q) > "$e/started.txt"
    # Does it ever recover, and does a restart of one router help?
    dc exec -T rover /opt/rl/ready.sh --timeout 45 2>&1 | grep READY | sed 's/^/  45 s later: /'
    echo "  routers linked (rover log): $(grep -c 'whatami: router' "$e/rover-zenohd.log"), (base log): $(grep -c 'whatami: router' "$e/base-zenohd.log")"
  fi
  dc down -v -t 2 >/dev/null 2>&1
done
sudo chown -R "$(id -u)" evidence
echo "RESULT $order: $fails of $cycles starts failed"
