#!/usr/bin/env bash
# The CLI on VRPSolver pricing problems with rank-1 cuts (#281), in a build
# with cut states of 1 and 2 words. The optima of the two synthetic fixtures
# come from a brute force over their routes. Without the cuts they are -81.75
# and -33, at full memory -51.25 and -8.25, over elementary routes -38.25 and
# -17, so each part of the file counts.
# Usage: test_cli_pricing.sh <bgspprc-solve with widths 1,2> <default bgspprc-solve> <fixtures>
set -euo pipefail

SOLVE=$1
DEFAULT=$2
DIR=$3/pricing
TMP=$(mktemp -d)
trap 'rm -rf "$TMP"' EXIT

fail() {
  echo "FAIL: $*" >&2
  exit 1
}

# expect_cost <cost> <file> [option...]
expect_cost() {
  local want=$1 file=$2
  shift 2
  local out
  out=$("$SOLVE" "$@" "$file" 2>&1) || fail "$(basename "$file") $*: $out"
  grep -q "cost=$want " <<<"$out" || fail "$(basename "$file") $*: no cost=$want in: $out"
}

# expect_error <text> <command...>
expect_error() {
  local want=$1
  shift
  if "$@" >"$TMP/out" 2>&1; then
    fail "no error from: $*"
  fi
  grep -q -- "$want" "$TMP/out" || fail "no '$want' in: $(cat "$TMP/out")"
}

# split_cut <file> <copies>: the first cut as that many copies, which share
# its penalty. The problem stays the same, and its state grows by a bit a copy
# (the fixtures' first cut has denominator 2).
split_cut() {
  awk -v copies="$2" '
    /"customers"/ && !done {
      match($0, /"penalty": [0-9.]+/)
      head = substr($0, 1, RSTART + 10)
      penalty = substr($0, RSTART + 11, RLENGTH - 11) / copies
      tail = substr($0, RSTART + RLENGTH)
      for (k = 0; k < copies; k++) printf "%s%.17g%s\n", head, penalty, tail
      done = 1
      next
    }
    { print }' "$1"
}

for mode in "" "--mono" "--no-parallel" "--no-jump-arcs" "--steps 1,1" "--max-paths 0"; do
  # shellcheck disable=SC2086 # a mode is a list of options, maybe empty
  expect_cost -63.250 "$DIR/tiny_vertex.json" $mode
  # shellcheck disable=SC2086
  expect_cost -27.000 "$DIR/tiny_arc.json" $mode
done

# A directory's .json files are instances, and their best routes are written.
mkdir "$TMP/routes"
"$SOLVE" --write-routes "$TMP/routes" "$DIR" >"$TMP/out" 2>&1 || fail "$(cat "$TMP/out")"
[[ "$(cat "$TMP/routes/tiny_vertex.routes.json")" == $'[\n[0,1,4,5,2,5,4,7]\n]' ]] ||
  fail "routes of tiny_vertex: $(cat "$TMP/routes/tiny_vertex.routes.json")"
[[ "$(cat "$TMP/routes/tiny_arc.routes.json")" == $'[\n[0,4,5,1,3,4,7]\n]' ]] ||
  fail "routes of tiny_arc: $(cat "$TMP/routes/tiny_arc.routes.json")"
expect_error "not overwriting it" "$SOLVE" --write-routes "$TMP/routes" "$DIR/tiny_arc.json"
# Written beside the instance, they are not taken for one.
mkdir "$TMP/beside"
cp "$DIR/tiny_arc.json" "$TMP/beside"
"$SOLVE" --write-routes "$TMP/beside" "$TMP/beside" >"$TMP/out" 2>&1 || fail "$(cat "$TMP/out")"
[[ -f "$TMP/beside/tiny_arc.routes.json" ]] || fail "no routes beside the instance"
"$SOLVE" "$TMP/beside" >"$TMP/out" 2>&1 || fail "with routes beside: $(cat "$TMP/out")"
expect_error "is not a directory" "$SOLVE" --write-routes "$TMP/none" "$DIR/tiny_arc.json"

# 64 copies and the other cuts take a second word; 128 and the others do not
# fit in two, and no cut is left out.
for name in vertex arc; do
  split_cut "$DIR/tiny_$name.json" 64 >"$TMP/wide_$name.json"
  split_cut "$DIR/tiny_$name.json" 128 >"$TMP/wider_$name.json"
  [[ $(grep -c '"customers"' "$TMP/wider_$name.json") == 132 ]] || fail "cuts not split"
  expect_error "its 132 cuts need a wider state" "$SOLVE" "$TMP/wider_$name.json"
done
expect_cost -63.250 "$TMP/wide_vertex.json"
expect_cost -27.000 "$TMP/wide_arc.json"

expect_error "drop --ng" "$SOLVE" --ng 8 "$DIR/tiny_arc.json"

# The file's bucket arcs (#288) admit the fixtures' optimal routes, at the
# file's width and at ξ's.
for mode in "--bucket-arcs" "--bucket-arcs --file-step" "--bucket-arcs --mono" \
  "--bucket-arcs --file-step --no-jump-arcs" "--file-step --steps 0,1"; do
  # shellcheck disable=SC2086 # a mode is a list of options
  expect_cost -63.250 "$DIR/tiny_vertex.json" $mode
  # shellcheck disable=SC2086
  expect_cost -27.000 "$DIR/tiny_arc.json" $mode
done
# A file may leave them out, and then neither option solves it.
sed 's/"bucket_arcs"/"no_bucket_arcs"/' "$DIR/tiny_arc.json" >"$TMP/no_bucket_arcs.json"
expect_cost -27.000 "$TMP/no_bucket_arcs.json"
expect_error "has no bucket_arcs" "$SOLVE" --bucket-arcs "$TMP/no_bucket_arcs.json"
expect_error "has no bucket_arcs" "$SOLVE" --file-step "$TMP/no_bucket_arcs.json"
# Nor does any other input, which has none.
expect_error "read only .json" "$SOLVE" --bucket-arcs "$3/tiny.sppcc"
expect_error "read only .json" "$SOLVE" --file-step "$3/tiny.sppg"
for other in "--steps 1,1" "--xi 50" "--auto-steps" "--acyclic-steps"; do
  # shellcheck disable=SC2086
  expect_error "--file-step sets the first step" "$SOLVE" --file-step $other "$DIR/tiny_arc.json"
done
mkdir "$TMP/sppg"
expect_error "does not take .json" "$SOLVE" --write-sppg "$TMP/sppg" "$DIR/tiny_arc.json"
# --write-path (#315) leaves a pricing file's routes to --write-routes, and
# refuses it before the solve.
mkdir "$TMP/paths"
expect_error "routes with --write-routes" "$SOLVE" --write-path "$TMP/paths" "$DIR/tiny_arc.json"
! grep -q "cost=" "$TMP/out" || fail "--write-path solved a .json: $(cat "$TMP/out")"

# A build without widths, the default, knows neither the files nor the option.
if [[ "$("$DEFAULT" --version)" != *"cut states"* ]]; then
  expect_error "unknown extension" "$DEFAULT" "$DIR/tiny_arc.json"
  expect_error "Unknown option: --write-routes" "$DEFAULT" --write-routes "$TMP" "$DIR/tiny_arc.json"
fi
echo "PASS"
