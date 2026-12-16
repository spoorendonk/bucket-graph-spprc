#!/usr/bin/env bash
# A seconds-long slice of the benchmark behind the README's results: two
# spprclib instances (committed under fixtures/spprclib, as the fetched sets
# are not in a fresh checkout) through run_benchmarks.sh at ng 8 into a
# temporary CSV, each cost then checked against its ng 8 optimum, within 0.001
# either way (check_optimal.sh checks one side and needs bash 4, which macOS
# lacks). The optima are those of rcspp-dataset's spprclib/optimal-ng8.csv,
# written here since a fresh checkout has no fetched table either.
# RUN_PREFIX is cleared: under a push that holds
# the machine lock, a prefix taking it again would wait for the push.
# Usage: benchmark_smoke.sh <bgspprc-solve>
# Exits 77, which ctest reads as a skip, where neither timeout nor gtimeout
# is installed (an older macOS without coreutils): the harness needs one.
set -euo pipefail

if ! command -v timeout >/dev/null && ! command -v gtimeout >/dev/null; then
  echo "SKIP: run_benchmarks.sh needs timeout or gtimeout (brew install coreutils)"
  exit 77
fi

here="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
bench="$here/../benchmarks"
tmp="$(mktemp -d)"
trap 'rm -rf "$tmp"' EXIT

RUN_PREFIX='' SOLVE="$1" BGSPPRC_CSV="$tmp/bgspprc.csv" \
  "$bench/run_benchmarks.sh" --ng 8 --timeout 30 "$here/fixtures/spprclib"

# Every instance in the fixtures solved (OK) and at its optimum.
if ! awk -F, -v eps=0.001 '
  BEGIN { opt["B-n45-k6-54"] = -135225.000; opt["B-n50-k8-40"] = -13463.000 }
  FNR == 1 { next }
  {
    n++
    if ($9 != "OK" || !($1 in opt) || $5 > opt[$1] + eps || $5 < opt[$1] - eps) {
      print "FAIL: " $1 " status=" $9 " cost=" $5 " optimal=" opt[$1]; bad = 1
    }
  }
  END { if (n != 2) { print "FAIL: expected 2 rows, found " n; bad = 1 } exit bad }
' "$tmp/bgspprc.csv" >&2; then
  cat "$tmp/bgspprc.csv" >&2
  exit 1
fi
echo "PASS: benchmark smoke"
