#!/usr/bin/env bash
# The prize-collecting family (#319) through its converter and growing ng
# sets on the two-word ng set build.
#
#   fixture  tests/fixtures/pathwyse/synthetic-pc-8 under each choice of main
#            resource, from --ng 1: its ng relaxation has a cycle, and its
#            elementary optimum is -3776 (test_pathwyse_to_sppg.py brute-forces
#            it).
#   record   a handful of the fetched instances (fetch_prize_collecting.sh)
#            that finish in about a second, each at its PC_results.csv
#            objective; exits 77, which ctest reads as a skip, without them.
#
# Usage: pc_smoke.sh <bgspprc-solve-ng2> <python> fixture|record
set -euo pipefail

solve="$1"
python="$2"
mode="$3"
here="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
convert="$here/../benchmarks/pathwyse_to_sppg.py"
record="${INSTANCES_DIR:-$here/../benchmarks/instances}/prize_collecting"
tmp="$(mktemp -d)"
trap 'rm -rf "$tmp"' EXIT

# solve_one FILE EXPECTED [ARGS...]: one run, its cost and an elementary stop.
solve_one() {
  local file="$1" expected="$2"
  shift 2
  local out
  out="$("$solve" "$@" --dynamic-ng "$file")"
  if ! grep -q "cost=$expected\.000 " <<<"$out" || ! grep -q "status=elementary" <<<"$out"; then
    echo "FAIL: $(basename "$file") $*: expected cost=$expected, elementary" >&2
    echo "$out" >&2
    return 1
  fi
}

case "$mode" in
fixture)
  for main in cap nodelim both binding; do
    "$python" "$convert" convert --main "$main" --outdir "$tmp/$main" \
      "$here/fixtures/pathwyse/synthetic-pc-8"
    solve_one "$tmp/$main/synthetic-pc-8.sppg" -3776 --ng 1
  done
  ;;
record)
  if [[ ! -f "$record/PC_results.csv" ]]; then
    echo "SKIP: no prize-collecting record (benchmarks/fetch_prize_collecting.sh)"
    exit 77
  fi
  for name in Loggi-n401-k23.vrp-n50-c25-nl8-tw0 Loggi-n401-k23.vrp-n50-c25-nl8-tw1 \
    Loggi-n601-k42.vrp-n50-c25-nl8-tw0 Loggi-n401-k23.vrp-n100-c25-nl8-tw1; do
    expected="$(awk -F, -v n="$name" '$1 == n { print $4 }' "$record/PC_results.csv")"
    "$python" "$convert" convert --outdir "$tmp" "$record/pathwyse/$name"
    solve_one "$tmp/$name.sppg" "$expected" --ng 8
  done
  ;;
*)
  echo "usage: pc_smoke.sh <bgspprc-solve-ng2> <python> fixture|record" >&2
  exit 2
  ;;
esac
echo "PASS: prize-collecting $mode smoke"
