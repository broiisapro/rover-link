#!/bin/bash
# Run every command of the document, in order, as written there.
set -u
awk '/^```bash/{on=1;next} /^```/{on=0} on' docs/epic-08-dual-radio-failover.md > /tmp/commands.txt
cat /tmp/commands.txt
fail=0
while read -r line; do
  [ -z "$line" ] && continue
  echo "::group::RUN $line"
  bash -c "$line" < /dev/null; code=$?
  echo "::endgroup::"
  echo "EXIT $code :: $line"
  [ $code = 0 ] || fail=1
done < /tmp/commands.txt
cat results/failover/summary_phase2.csv
exit $fail
