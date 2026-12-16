#!/usr/bin/env bash
# A CLI built on the 2-word global ng set (#223) falls back on the local
# remap for an instance of more than 128 vertices: it says so on stderr and
# solves as the default build does.
# Usage: test_cli_ng_fallback.sh <default bgspprc-solve> <ng2 bgspprc-solve>
set -euo pipefail

DEFAULT=$1
NG2=$2
TMP=$(mktemp -d)
trap 'rm -rf "$TMP"' EXIT

# make_instance N FILE: N-1 customers and a depot; the readers add a sink copy.
make_instance() {
awk -v n="$1" 'BEGIN {
  print "NAME : fallback"
  print "TYPE : SPPCC"
  print "DIMENSION : " n
  print "CAPACITY : 30"
  print "EDGE_WEIGHT_SECTION"
  for (i = 0; i < n; i++) {
    row = ""
    for (j = 0; j < n; j++) {
      d = (i == j) ? 0 : 5 + (i > j ? i - j : j - i) % 17 + (i + j) % 5
      row = row " " d
    }
    print row
  }
  print "NODE_WEIGHT_SECTION"
  row = ""
  for (i = 0; i < n; i++) {
    # The weight of a customer is minus its profit, so a path improves.
    row = row " " (i == 0 ? 0 : -(20 + i % 9))
  }
  print row
  print "DEMAND_SECTION"
  for (i = 0; i < n; i++) {
    print " " i + 1, (i == 0 ? 0 : 10)
  }
  print "EOF"
}' >"$2"
}

# 132 vertices: past the 2-word set's 128.
INST="$TMP/fallback.sppcc"
make_instance 131 "$INST"

ref=$("$DEFAULT" --ng 8 "$INST" 2>/dev/null | grep -o 'cost=[^ ]*')
out=$("$NG2" --ng 8 "$INST" 2>"$TMP/err" | grep -o 'cost=[^ ]*')

if ! grep -q "exceed the 2-word ng set; using the local ng remap" "$TMP/err"; then
  echo "FAIL: no fallback note on stderr:" >&2
  cat "$TMP/err" >&2
  exit 1
fi
if [[ "$ref" == "cost=0.000" || -z "$ref" ]]; then
  echo "FAIL: no improving path to compare ($ref)" >&2
  exit 1
fi
if [[ "$ref" != "$out" ]]; then
  echo "FAIL: default build $ref, ng2 build $out" >&2
  exit 1
fi
echo "PASS: fallback noted, $out in both builds"

# --ng K past 31 keeps K entries where the global ng set takes the view, and
# 31 where the local remap does (#310). Row 2 of --write-ng is customer 1's set.
entries() {  # entries <solver> <instance> <out dir>
  mkdir -p "$3"
  "$1" --ng 40 --write-ng "$3" "$2" >/dev/null 2>&1
  sed -n 2p "$3"/*.ng40.csv | tr -cd 1 | wc -c
}
SMALL="$TMP/small.sppcc"
make_instance 50 "$SMALL"
n=0
for check in "$NG2 $SMALL 40" "$DEFAULT $SMALL 31" "$NG2 $INST 31"; do
  read -r solver inst want <<<"$check"
  n=$((n + 1))
  got=$(entries "$solver" "$inst" "$TMP/ng$n")
  if [[ "$got" -ne "$want" ]]; then
    echo "FAIL: --ng 40 with $(basename "$solver") on $(basename "$inst"): $got entries, not $want" >&2
    exit 1
  fi
done
echo "PASS: --ng 40 keeps 40 entries on the global ng set, 31 on the local remap"
