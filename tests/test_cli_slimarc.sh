#!/usr/bin/env bash
# A CLI built on the slim bucket arc (#259) solves as the default build does:
# the same paths, costs and statistics on every fixture, mono and bidir. Only
# the banner and the run times differ.
# Usage: test_cli_slimarc.sh <default bgspprc-solve> <slimarc bgspprc-solve> <fixtures dir>
set -euo pipefail

DEFAULT=$1
SLIM=$2
FIXTURES=$3

if ! "$SLIM" --version | grep -q '\[slim bucket arc\]'; then
  echo "FAIL: the slim build's banner does not name it" >&2
  exit 1
fi
if "$DEFAULT" --version | grep -q '\[slim bucket arc\]'; then
  echo "FAIL: the default build's banner names the slim arc" >&2
  exit 1
fi

# Everything but the banner and the times; one thread, so the statistics are
# deterministic.
run() {
  "$@" 2>&1 | tail -n +2 | sed -E 's/ +[0-9.]+ms$//'
}

fail=0
n=0
for inst in "$FIXTURES"/spprclib/*.sppcc "$FIXTURES"/tiny.vrp "$FIXTURES"/tiny.graph \
  "$FIXTURES"/tiny.sppg "$FIXTURES"/tiny_side.sppg; do
  for mode in "" --mono; do
    args=(--ng 8 --stats --max-paths 0 --no-parallel)
    if [[ -n "$mode" ]]; then
      args+=("$mode")
    fi
    ref=$(run "$DEFAULT" "${args[@]}" "$inst")
    out=$(run "$SLIM" "${args[@]}" "$inst")
    n=$((n + 1))
    if [[ "$ref" != "$out" ]]; then
      echo "FAIL: $(basename "$inst") ${mode:-bidir}: the builds differ" >&2
      diff <(echo "$ref") <(echo "$out") >&2 || true
      fail=1
    fi
  done
done
if [[ "$fail" != 0 ]]; then
  exit 1
fi
echo "PASS: $n runs alike in both builds"
