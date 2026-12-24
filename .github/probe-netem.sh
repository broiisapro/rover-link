#!/usr/bin/env bash
# Ask `rover-link probe` whether this runner can shape the link, and write
# `available=true|false` for the next steps.
#
# "Not available" counts only when the probe says so in words. Exit code 2 alone
# is not enough: a missing command or a mistyped one also ends with 2, and then
# most of the integration tests would be skipped without anybody noticing.
set -euo pipefail

code=0
out=$(uv run rover-link probe) || code=$?
printf '%s\n' "$out"
if [ "$code" -eq 0 ] && grep -q '^netem: available$' <<< "$out"; then
  echo "available=true" >> "$GITHUB_OUTPUT"
elif [ "$code" -eq 2 ] && grep -q '^netem: unavailable$' <<< "$out"; then
  echo "available=false" >> "$GITHUB_OUTPUT"
else
  echo "::error::the netem probe itself failed (exit code $code)"
  exit 1
fi
