#!/usr/bin/env bash
# Run one part of the integration tests, so that several machines can share
# them: `integration-tests.sh <part> <parts> [--without-netem]`.
#
# The files are dealt out like cards, in alphabetical order. A new file joins by
# itself, also in a subfolder, and every file is in exactly one part. A file is
# never split, because its tests may share a running stack.
#
# --without-netem leaves out the tests that shape the link.
set -euo pipefail

part=$1
parts=$2
mode=${3:-}

files=()
position=0
# The names pytest itself looks for.
found=$(find -L tests/integration -name 'test_*.py' -o -name '*_test.py' | LC_ALL=C sort)
for file in $found; do
  position=$((position + 1))
  [ $(((position - 1) % parts + 1)) -eq "$part" ] || continue
  # Every file that shapes the link says so in one of these words.
  if [ "$mode" = --without-netem ] && grep -qE 'netem|"apply"|import bypass|bypass-check' "$file"; then
    echo "left out: $file"
    continue
  fi
  files+=("$file")
done

# Without a file name pytest would run all of them.
if [ "${#files[@]}" -eq 0 ]; then
  echo "part $part of $parts has no tests" >&2
  exit 1
fi

mkdir -p results
uv run pytest "${files[@]}" -m docker -q --durations=15 | tee results/tests.txt
