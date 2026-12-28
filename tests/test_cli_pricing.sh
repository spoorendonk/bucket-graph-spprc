#!/usr/bin/env bash
# The CLI on VRPSolver pricing problems with rank-1 cuts (#281), in a build
# with cut states of 1 and 2 words. The optima of the two tiny synthetic files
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

# ng sets of 32 are past the 31 entries the local remap keeps, so a build
# without BGSPPRC_NG_WORDS refuses them rather than price another problem (#314).
ng_file() {
  awk -v n="$1" 'BEGIN {
    for (v = 1; v <= n; v++) { all = all (v > 1 ? "," : "") v; d = d ",1" }
    for (v = 1; v <= n; v++) sets = sets ",[" all "]"
    printf "{\"format\":\"vrpsolver-pricing-2\",\"num_customers\":%d,\"source\":0,", n
    printf "\"sink\":%d,\"capacity\":10,\"route_fixed_cost\":0,\"cuts\":[],", n + 1
    printf "\"demand\":[0%s,0],\"ng\":[[]%s,[]],", d, sets
    printf "\"arcs\":{\"tail\":[0,1],\"head\":[1,%d],\"reduced_cost\":[-1,0]}}\n", n + 1
  }'
}
ng_file 31 >"$TMP/ng31.json"
ng_file 32 >"$TMP/ng32.json"
expect_cost -1.000 "$TMP/ng31.json"
if [[ "$("$SOLVE" --version)" == *"ng set"* ]]; then
  expect_cost -1.000 "$TMP/ng32.json"
else
  expect_error "more than 31 entries in the ng set of customer 1" "$SOLVE" "$TMP/ng32.json"
fi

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

# Symmetric mode (#317) finds the default mode's optima on the symmetric
# fixtures, with cuts of either memory, without cuts, and with the file's
# bucket arcs, which leave out the routes at the whole arcs' optimum.
for name in vertex arc; do
  awk '/"cuts": \[/ { print "  \"cuts\": [],"; skip = 1 }
       !skip { print }
       skip && /^  \],/ { skip = 0 }' "$DIR/sym_$name.json" >"$TMP/no_cuts_$name.json"
done
for mode in "" "--no-parallel" "--no-jump-arcs" "--mid-frac 0" "--steps 1,1" "--file-step"; do
  for symmetric in "" "--symmetric" "--symmetric --no-arrival-join-bound" \
    "--symmetric --arrival-join-bound --join-skip-extended"; do
    # shellcheck disable=SC2086 # a mode is a list of options, maybe empty
    {
      expect_cost -64.250 "$DIR/sym_vertex.json" $mode $symmetric
      expect_cost -24.750 "$DIR/sym_arc.json" $mode $symmetric
      expect_cost -82.250 "$TMP/no_cuts_vertex.json" $mode $symmetric
      expect_cost -30.750 "$TMP/no_cuts_arc.json" $mode $symmetric
      expect_cost -58.000 "$DIR/sym_vertex.json" $mode $symmetric --bucket-arcs
      expect_cost -15.750 "$DIR/sym_arc.json" $mode $symmetric --bucket-arcs
    }
  done
done
"$SOLVE" --symmetric --stats "$DIR/sym_arc.json" >"$TMP/out" 2>&1 || fail "$(cat "$TMP/out")"
grep -q "bidir=symmetric" "$TMP/out" || fail "no bidir=symmetric in: $(cat "$TMP/out")"
# Fixing and eliminating at a gap above the optimum keeps it.
"$SOLVE" --symmetric --bucket-arcs --fix 20 --eliminate 20 "$DIR/sym_arc.json" >"$TMP/out" 2>&1 ||
  fail "$(cat "$TMP/out")"
grep -q "check=ok" "$TMP/out" || fail "no check=ok in: $(cat "$TMP/out")"
# Its routes are in the file's numbering, from 0 to n + 1.
mkdir "$TMP/symmetric"
"$SOLVE" --symmetric --max-paths 1 --write-routes "$TMP/symmetric" "$DIR"/sym_*.json \
  >"$TMP/out" 2>&1 || fail "$(cat "$TMP/out")"
[[ "$(cat "$TMP/symmetric/sym_vertex.routes.json")" == $'[\n[0,1,4,5,2,5,4,7]\n]' ]] ||
  fail "routes of sym_vertex: $(cat "$TMP/symmetric/sym_vertex.routes.json")"
grep -q "^sym_vertex  *json  *n=8 " "$TMP/out" || fail "no n=8 in: $(cat "$TMP/out")"
grep -qx "  0 1 4 5 2 5 4 7" "$TMP/out" || fail "no printed route in: $(cat "$TMP/out")"
[[ "$(cat "$TMP/symmetric/sym_arc.routes.json")" == $'[\n[0,4,3,1,5,4,7]\n]' ]] ||
  fail "routes of sym_arc: $(cat "$TMP/symmetric/sym_arc.routes.json")"
# A file that is not symmetric is refused, as are the options the mode has no
# use for and the other formats.
expect_error "and its arc back, 11, differ in reduced_cost" \
  "$SOLVE" --symmetric "$DIR/tiny_arc.json"
sed '/"denominator": 5/s/"memory": \[6, /"memory": [/' "$DIR/sym_arc.json" >"$TMP/memory.json"
! cmp -s "$DIR/sym_arc.json" "$TMP/memory.json" || fail "no arc taken from the memory"
expect_cost -24.750 "$TMP/memory.json"
expect_error "has arc 12 in its memory and not its arc back" \
  "$SOLVE" --symmetric "$TMP/memory.json"
for other in "--mono" "--acyclic-steps" "--balance-midpoint" "--mid-frac 0.4" "--eliminate 1 --eliminate-label-based"; do
  # shellcheck disable=SC2086
  expect_error "--symmetric joins forward labels" \
    "$SOLVE" --symmetric $other "$DIR/sym_arc.json"
done
expect_error "--symmetric takes only .json" "$SOLVE" --symmetric "$3/tiny.sppcc"

# --cross-join finds the same optima from fewer labels, with --symmetric (#333)
# and without (#357).
labels() {
  "$SOLVE" --stats "$@" 2>&1 | sed -n 's/.*n_labels_created=\([0-9]*\).*/\1/p'
}
# Elimination and fixing keep them (#355).
for mode in "" "--no-parallel" "--mid-frac 0" "--steps 1,1" "--file-step" "--max-paths 1" \
  "--fix 1" "--eliminate 1" "--fix 20 --eliminate 20" "--steps 1,1 --fix 1 --eliminate 1" \
  "--steps 1,1 --fix 1 --eliminate 1 --no-jump-arcs"; do
  # shellcheck disable=SC2086 # a mode is a list of options, maybe empty
  {
    for symmetric in "" "--symmetric"; do
      expect_cost -64.250 "$DIR/sym_vertex.json" $mode $symmetric --cross-join
      expect_cost -24.750 "$DIR/sym_arc.json" $mode $symmetric --cross-join
      expect_cost -82.250 "$TMP/no_cuts_vertex.json" $mode $symmetric --cross-join
      expect_cost -30.750 "$TMP/no_cuts_arc.json" $mode $symmetric --cross-join
    done
  }
done
for name in vertex arc; do
  for symmetric in "" "--symmetric"; do
    # shellcheck disable=SC2086 # maybe empty
    {
      off=$(labels $symmetric --no-cross-join "$DIR/sym_$name.json")
      on=$(labels $symmetric --cross-join "$DIR/sym_$name.json")
    }
    [[ -n $off && -n $on && $on -lt $off ]] ||
      fail "sym_$name $symmetric: labels '$off' without, '$on' with"
  done
done
expect_error "--cross-join joins across" \
  "$SOLVE" --symmetric --cross-join --join-dominance "$DIR/sym_arc.json"

# A build without widths, the default, knows neither the files nor the option.
if [[ "$("$DEFAULT" --version)" != *"cut states"* ]]; then
  expect_error "unknown extension" "$DEFAULT" "$DIR/tiny_arc.json"
  expect_error "Unknown option: --write-routes" "$DEFAULT" --write-routes "$TMP" "$DIR/tiny_arc.json"
  expect_error "Unknown option: --symmetric" "$DEFAULT" --symmetric "$DIR/sym_arc.json"
fi
echo "PASS"
