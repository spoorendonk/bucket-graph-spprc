#!/usr/bin/env bash
# A seconds-long slice of the benchmark behind the README's results: two
# spprclib instances (committed under fixtures/spprclib, as the fetched sets
# are not in a fresh checkout) through run_benchmarks.sh at ng 8 into a
# temporary CSV, then check_optimal.sh against the committed ng 8 optima.
# Usage: benchmark_smoke.sh <bgspprc-solve>
set -euo pipefail

here="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
bench="$here/../benchmarks"
tmp="$(mktemp -d)"
trap 'rm -rf "$tmp"' EXIT

SOLVE="$1" BGSPPRC_CSV="$tmp/bgspprc.csv" \
  "$bench/run_benchmarks.sh" --ng 8 --timeout 60 "$here/fixtures/spprclib"

rows="$(tail -n +2 "$tmp/bgspprc.csv" | grep -c ',spprclib,8,para_bidir_vec,.*,OK$' || true)"
if [[ "$rows" -ne 2 ]]; then
  echo "FAIL: expected 2 OK rows in the CSV, found $rows" >&2
  cat "$tmp/bgspprc.csv" >&2
  exit 1
fi

summary="$("$bench/check_optimal.sh" --csv "$tmp/bgspprc.csv" | tee /dev/stderr | tail -n 1)"
if [[ "$summary" != "Summary: PASS=2  FAIL=0  SKIP=0  TOTAL=2" ]]; then
  echo "FAIL: check_optimal.sh: $summary" >&2
  exit 1
fi
echo "PASS: benchmark smoke"
