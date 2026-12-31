#!/usr/bin/env bash
# Integration tests for bgspprc-solve CLI.
# Usage: test_cli.sh <solver-binary> <fixtures-dir>
set -euo pipefail

SOLVER="$(cd "$(dirname "$1")" && pwd)/$(basename "$1")"  # absolute: a check cds
FIXTURES="$2"
PASS=0
FAIL=0

run_test() {
  local name="$1"
  shift
  if "$@" ; then
    echo "PASS: $name"
    PASS=$((PASS + 1))
  else
    echo "FAIL: $name"
    FAIL=$((FAIL + 1))
  fi
}

# Helpers that capture output
expect_exit() {
  local expected="$1"
  shift
  local rc=0
  "$@" >/dev/null 2>&1 || rc=$?
  [ "$rc" -eq "$expected" ]
}

expect_exit_and_output() {
  local expected_exit="$1"
  local expected_str="$2"
  shift 2
  local out rc=0
  out=$("$@" 2>&1) || rc=$?
  [ "$rc" -eq "$expected_exit" ] && grep -q -e "$expected_str" <<<"$out"
}

TMP=$(mktemp -d)
trap 'rm -rf "$TMP"' EXIT

# ── Tests ──

run_test "no args → exit 1" \
  expect_exit 1 "$SOLVER"

run_test "--version → exit 0, prints bgspprc" \
  expect_exit_and_output 0 "bgspprc " "$SOLVER" --version

run_test "--version → prints semver MAJOR.MINOR.PATCH" \
  expect_exit_and_output 0 "bgspprc [0-9][0-9]*\.[0-9][0-9]*\.[0-9]" "$SOLVER" --version

# --help prints the usage on stdout alone and exits 0; without a path the same
# usage goes to stderr, exit 1. docs/options.md shows the usage verbatim,
# between its help:start and help:end markers, inside a ```text fence.
check_help() {
  local out rc=0
  out=$("$SOLVER" "$@" 2>"$TMP/help.err") || rc=$?
  [ "$rc" -eq 0 ] && [ ! -s "$TMP/help.err" ] && [[ "$out" == "Usage: bgspprc-solve "* ]]
}
check_usage_on_stderr() {
  local rc=0
  "$SOLVER" >"$TMP/help.out" 2>"$TMP/help.err" || rc=$?
  [ "$rc" -eq 1 ] && [ ! -s "$TMP/help.out" ] && diff <("$SOLVER" --help) "$TMP/help.err"
}
check_help_doc() {
  local doc
  doc="$(dirname "${BASH_SOURCE[0]}")/../docs/options.md"
  diff <("$SOLVER" --help) \
    <(awk '/<!-- help:end -->/ { on = 0 } on && !/^```/ { print } /<!-- help:start -->/ { on = 1 }' "$doc")
}
run_test "--help → exit 0, usage on stdout only" check_help --help
run_test "-h → exit 0, usage on stdout only" check_help -h
run_test "no path → the same usage on stderr, exit 1" check_usage_on_stderr
run_test "docs/options.md shows --help verbatim" check_help_doc

# The README's example solve, `$ ./build/bgspprc-solve ARGS` in a console
# fence, prints the result line under it, but for the time, from the repo
# root. Not the path line: among equal-cost optima, which one is returned may
# differ between standard libraries.
check_readme_solve() {
  local root args want got
  root="$(dirname "${BASH_SOURCE[0]}")/.."
  args=$(awk 'sub(/^\$ \.\/build\/bgspprc-solve /, "") { print; exit }' "$root/README.md")
  want=$(awk 'f { print; exit } /^\$ \.\/build\/bgspprc-solve / { f = 1 }' "$root/README.md")
  [ -n "$args" ] && [ -n "$want" ] || return 1
  # shellcheck disable=SC2086  # the README's arguments, split as a shell would
  got=$(cd "$root" && "$SOLVER" $args 2>/dev/null) || return 1
  got=${got%%$'\n'*}
  diff <(sed -E 's/ +[0-9.]+ms$//' <<<"$want") <(sed -E 's/ +[0-9.]+ms$//' <<<"$got")
}
run_test "README's example solve prints what the README shows" check_readme_solve

run_test "unknown option → exit 1" \
  expect_exit 1 "$SOLVER" --bogus

run_test "single file tiny.sppcc → exit 0, has cost=" \
  expect_exit_and_output 0 "cost=" "$SOLVER" "$FIXTURES/tiny.sppcc"

run_test "single file tiny.graph → exit 0, has cost=" \
  expect_exit_and_output 0 "cost=" "$SOLVER" "$FIXTURES/tiny.graph"

run_test "single file tiny.vrp → exit 0, has cost=" \
  expect_exit_and_output 0 "cost=" "$SOLVER" "$FIXTURES/tiny.vrp"

run_test "--mono tiny.sppcc → exit 0" \
  expect_exit_and_output 0 "cost=" "$SOLVER" --mono "$FIXTURES/tiny.sppcc"

run_test "--ng 2 tiny.sppcc → exit 0" \
  expect_exit_and_output 0 "cost=" "$SOLVER" --ng 2 "$FIXTURES/tiny.sppcc"

run_test "directory mode → processes all files" \
  expect_exit_and_output 0 "cost=" "$SOLVER" "$FIXTURES"

run_test "default theta in output" \
  expect_exit_and_output 0 "theta=-1e-06" "$SOLVER" "$FIXTURES/tiny.sppcc"

run_test "--theta 1e9 overrides default" \
  expect_exit_and_output 0 "theta=1e+09" "$SOLVER" --theta 1e9 "$FIXTURES/tiny.sppcc"

run_test "--theta 0 shows theta=0" \
  expect_exit_and_output 0 "theta=0" "$SOLVER" --theta 0 "$FIXTURES/tiny.sppcc"

run_test "--stats prints n_buckets" \
  expect_exit_and_output 0 "n_buckets=" "$SOLVER" --stats "$FIXTURES/tiny.sppcc"

run_test "--stats prints n_labels_created" \
  expect_exit_and_output 0 "n_labels_created=" "$SOLVER" --stats "$FIXTURES/tiny.sppcc"

run_test "--stats prints label_state_bytes" \
  expect_exit_and_output 0 "label_state_bytes=" "$SOLVER" --stats "$FIXTURES/tiny.sppcc"

run_test "--csv prints header row" \
  expect_exit_and_output 0 "name,type,n_verts" "$SOLVER" --csv "$FIXTURES/tiny.sppcc"

run_test "--csv produces data row" \
  expect_exit_and_output 0 "tiny,sppcc," "$SOLVER" --csv "$FIXTURES/tiny.sppcc"

run_test "--timing prints fw=" \
  expect_exit_and_output 0 "fw=" "$SOLVER" --timing "$FIXTURES/tiny.sppcc"

run_test "--timing prints the build phases (#255)" \
  expect_exit_and_output 0 "build:   construct=" "$SOLVER" --timing "$FIXTURES/tiny.sppcc"

run_test "--no-jump-arcs exits 0" \
  expect_exit_and_output 0 "cost=" "$SOLVER" --no-jump-arcs "$FIXTURES/tiny.sppcc"

run_test "--ng-metric distance with --ng 2" \
  expect_exit_and_output 0 "cost=" "$SOLVER" --ng 2 --ng-metric distance "$FIXTURES/tiny.sppcc"

run_test "--ng-metric cost with --ng 2" \
  expect_exit_and_output 0 "cost=" "$SOLVER" --ng 2 --ng-metric cost "$FIXTURES/tiny.sppcc"

run_test "single file tiny.sppg → optimal cost=9.000" \
  expect_exit_and_output 0 "cost=9.000" "$SOLVER" --theta 1e9 "$FIXTURES/tiny.sppg"

run_test "--mono tiny.sppg → optimal cost=9.000" \
  expect_exit_and_output 0 "cost=9.000" "$SOLVER" --theta 1e9 --mono "$FIXTURES/tiny.sppg"

run_test "--ng 2 tiny.sppg → optimal cost=9.000" \
  expect_exit_and_output 0 "cost=9.000" "$SOLVER" --theta 1e9 --ng 2 "$FIXTURES/tiny.sppg"

run_test "--ng 1 cycle.sppg → the ng optimum laps the cycle, cost=-80.000 (#310)" \
  expect_exit_and_output 0 "cost=-80.000" "$SOLVER" --ng 1 "$FIXTURES/cycle.sppg"

check_dynamic_ng() {
  local out
  out=$("$SOLVER" --ng 1 --dynamic-ng "$FIXTURES/cycle.sppg" 2>&1) || return 1
  grep -q "cost=-20.000" <<<"$out" &&
    grep -q "dynamic_ng: rounds=2  entries_added=3  status=elementary" <<<"$out" &&
    ! grep -q "warning" <<<"$out"
}
run_test "--dynamic-ng cycle.sppg → the elementary optimum, cost=-20.000 in 2 rounds (#310)" \
  check_dynamic_ng

check_dynamic_ng_round_limit() {
  local out err
  out=$("$SOLVER" --ng 1 --dynamic-ng --dynamic-ng-rounds 1 --csv "$FIXTURES/cycle.sppg" \
    2>"$TMP/dyn.err") || return 1
  err=$(cat "$TMP/dyn.err")
  grep -q ",ng_rounds,ng_entries_added,ng_status$" <<<"$out" &&
    grep -q "^cycle,.*,-80.000,.*,1,0,round-limit$" <<<"$out" &&
    grep -q "warning: --dynamic-ng stopped (round-limit).*lower bound" <<<"$err"
}
run_test "--dynamic-ng-rounds 1 → round-limit, a lower bound warned (#310)" \
  check_dynamic_ng_round_limit

run_test "--dynamic-ng --dynamic-ng-seconds 60 → elementary (#310)" \
  expect_exit_and_output 0 "status=elementary" \
  "$SOLVER" --ng 1 --dynamic-ng --dynamic-ng-seconds 60 "$FIXTURES/cycle.sppg"

check_dynamic_ng_cutoff() {
  local out
  out=$("$SOLVER" --ng 1 --dynamic-ng --dynamic-ng-cutoff "$FIXTURES/cycle.sppg" 2>&1) || return 1
  grep -q "cost=-20.000" <<<"$out" &&
    grep -q "dynamic_ng: .*status=elementary" <<<"$out"
}
run_test "--dynamic-ng-cutoff cycle.sppg → the elementary optimum (#337)" \
  check_dynamic_ng_cutoff

run_test "--dynamic-ng-cutoff without --dynamic-ng → exit 1" \
  expect_exit_and_output 1 "bounds --dynamic-ng" \
  "$SOLVER" --ng 1 --dynamic-ng-cutoff "$FIXTURES/cycle.sppg"

check_dynamic_ng_paths() {
  local out
  out=$("$SOLVER" --ng 1 --dynamic-ng --dynamic-ng-paths 100 "$FIXTURES/cycle.sppg" 2>&1) || return 1
  grep -q "cost=-20.000  paths=1 " <<<"$out" &&
    grep -q "dynamic_ng: .*status=elementary" <<<"$out"
}
run_test "--dynamic-ng-paths 100 cycle.sppg → the elementary optimum, one path (#364)" \
  check_dynamic_ng_paths

run_test "--dynamic-ng-paths without --dynamic-ng → exit 1" \
  expect_exit_and_output 1 "grows --dynamic-ng" \
  "$SOLVER" --ng 1 --dynamic-ng-paths 100 "$FIXTURES/cycle.sppg"

run_test "--dynamic-ng-paths -1 → exit 1" \
  expect_exit_and_output 1 "Invalid dynamic-ng-paths" \
  "$SOLVER" --ng 1 --dynamic-ng --dynamic-ng-paths -1 "$FIXTURES/cycle.sppg"

# Checks the optimum and prints the rounds, which --dynamic-ng-paths changes on this file.
dynamic_ng_rounds() {
  local out
  out=$("$SOLVER" --ng 4 --dynamic-ng "$@" "$FIXTURES/spprclib/B-n50-k8-40.sppcc" 2>&1) || return 1
  grep -q "cost=-12832.000  paths=1 " <<<"$out" &&
    grep -q "dynamic_ng: .*status=elementary" <<<"$out" &&
    sed -n 's/.*dynamic_ng: rounds=\([0-9]*\) .*/\1/p' <<<"$out"
}
check_dynamic_ng_paths_off() {
  local off on default
  off=$(dynamic_ng_rounds --dynamic-ng-paths 0) &&
    on=$(dynamic_ng_rounds --dynamic-ng-paths 100) &&
    default=$(dynamic_ng_rounds) &&
    [ "$on" -lt "$off" ] && [ "$default" -eq "$on" ]
}
run_test "--dynamic-ng-paths 0 → more rounds than 100, the default (#364)" \
  check_dynamic_ng_paths_off

run_test "--dynamic-ng --ng 0 → exit 1" \
  expect_exit_and_output 1 "drop --ng 0" "$SOLVER" --ng 0 --dynamic-ng "$FIXTURES/cycle.sppg"

run_test "--dynamic-ng --stage heuristic1 → exit 1" \
  expect_exit_and_output 1 "drop --stage" \
  "$SOLVER" --ng 1 --dynamic-ng --stage heuristic1 "$FIXTURES/cycle.sppg"

run_test "--dynamic-ng-rounds without --dynamic-ng → exit 1" \
  expect_exit_and_output 1 "limit --dynamic-ng" \
  "$SOLVER" --ng 1 --dynamic-ng-rounds 2 "$FIXTURES/cycle.sppg"

run_test "--dynamic-ng-seconds 0 → exit 1" \
  expect_exit_and_output 1 "Invalid dynamic-ng-seconds" \
  "$SOLVER" --ng 1 --dynamic-ng --dynamic-ng-seconds 0 "$FIXTURES/cycle.sppg"

run_test "--dynamic-ng without ng sets → exit 1, says --ng K" \
  expect_exit_and_output 1 "give --ng K" "$SOLVER" --dynamic-ng "$FIXTURES/cycle.sppg"

# --concurrent-setup (#257), on by default (#367), --arc-costs-at-build
# (#258), off by default (#379), and their --no- forms: the same optimum.
for setup in --concurrent-setup --no-concurrent-setup --arc-costs-at-build --no-arc-costs-at-build; do
  run_test "$setup tiny.sppg → optimal cost=9.000" \
    expect_exit_and_output 0 "cost=9.000" "$SOLVER" --theta 1e9 "$setup" "$FIXTURES/tiny.sppg"
done

run_test "tiny_side.sppg → non-main resource cuts to cost=10.000" \
  expect_exit_and_output 0 "cost=10.000" "$SOLVER" --theta 1e9 "$FIXTURES/tiny_side.sppg"

run_test "--ng 2 tiny_side.sppg → cost=10.000" \
  expect_exit_and_output 0 "cost=10.000" "$SOLVER" --theta 1e9 --ng 2 "$FIXTURES/tiny_side.sppg"

run_test "malformed sppg → exit 1, error names the line" \
  expect_exit_and_output 1 "nan_cost.sppg: line 5: bad number" "$SOLVER" "$FIXTURES/bad/nan_cost.sppg"

run_test "infinite arc consumption → exit 1" \
  expect_exit_and_output 1 "non-finite consumption of resource 1" "$SOLVER" "$FIXTURES/bad/inf_consumption.sppg"

run_test "unbounded main window → exit 1" \
  expect_exit_and_output 1 "unbounded window at vertex 1" "$SOLVER" "$FIXTURES/bad/unbounded_main.sppg"

run_test "--write-sppg converts tiny.graph" \
  expect_exit_and_output 0 "tiny.sppg" "$SOLVER" --write-sppg "$TMP" "$FIXTURES/tiny.graph"

run_test "converted tiny.graph solves to cost=9.000" \
  expect_exit_and_output 0 "cost=9.000" "$SOLVER" --theta 1e9 "$TMP/tiny.sppg"

run_test "--write-sppg into a missing directory → exit 1" \
  expect_exit 1 "$SOLVER" --write-sppg "$TMP/missing" "$FIXTURES/tiny.graph"

run_test "--write-sppg never overwrites (same stem twice) → exit 1" \
  expect_exit_and_output 1 "exists, not overwriting" "$SOLVER" --write-sppg "$TMP" "$FIXTURES/tiny.vrp"

run_test "--write-sppg missing input → exit 1, cannot open" \
  expect_exit_and_output 1 "cannot open" "$SOLVER" --write-sppg "$TMP" "$FIXTURES/missing.graph"

run_test "--write-ng writes tiny.vrp's ng sets" \
  expect_exit_and_output 0 "tiny.ng2.csv" "$SOLVER" --write-ng "$TMP" --ng 2 "$FIXTURES/tiny.vrp"

# n x n, one 1 per row at least (v itself), the sink's row only its own bit.
check_ng_csv() {
  local f="$TMP/tiny.ng2.csv" n
  n=$(wc -l <"$f")
  awk -F, -v n="$n" '
    NF != n { exit 1 }
    { ones = 0; for (j = 1; j <= NF; j++) { if ($j != 0 && $j != 1) exit 1; ones += $j }
      if ($NR != 1 || ones > 2) exit 1; last = ones }
    END { if (last != 1) exit 1 }' "$f"
}
run_test "--write-ng csv is n x n 0/1 with each v in N(v), |N(v)| <= 2" check_ng_csv

run_test "--write-ng never overwrites → exit 1" \
  expect_exit_and_output 1 "exists, not overwriting" "$SOLVER" --write-ng "$TMP" --ng 2 "$FIXTURES/tiny.vrp"

run_test "--write-ng without --ng → exit 1" \
  expect_exit_and_output 1 "needs --ng K" "$SOLVER" --write-ng "$TMP" "$FIXTURES/tiny.sppcc"

run_test "--write-ng on a .graph → exit 1" \
  expect_exit_and_output 1 "sppcc and .vrp only" "$SOLVER" --write-ng "$TMP" --ng 2 "$FIXTURES/tiny.graph"

# --write-path (#315): FILE's best path at theta 1e9 into a fresh directory,
# solved with OPTIONS (a list of words); its file is the version line, then
# the LINEs.
check_write_path() {
  local f="$1" opts="$2" stem
  shift 2
  stem=$(basename "${f%.*}")
  rm -rf "$TMP/wp" && mkdir "$TMP/wp" || return 1
  # shellcheck disable=SC2086 # opts is a list of words
  "$SOLVER" --theta 1e9 --write-path "$TMP/wp" $opts "$f" >/dev/null 2>&1 || return 1
  head -1 "$TMP/wp/$stem.path" | grep -q "^# bgspprc .*: $stem\.[a-z]*$" &&
    diff <(tail -n +2 "$TMP/wp/$stem.path") <(printf '%s\n' "$@") >/dev/null
}
sed 's/^ 1$/ 2/' "$FIXTURES/tiny.vrp" >"$TMP/depot2.vrp"  # DEPOT_SECTION's 1
# Customers worth 100 each, at a demand of 1: the best walk laps them. An odd
# capacity makes the walk start and end at one customer, so the nearer one (3)
# makes it the only optimum.
sed -e 's/^CAPACITY : 100$/CAPACITY : 99/' -e 's/^  0 0 0 0$/  0 -100 -100 0/' \
  -e 's/^ 2 10$/ 2 1/' -e 's/^ 3 20$/ 3 1/' "$FIXTURES/tiny.sppcc" >"$TMP/laps.sppcc"
run_test "--write-path: a .sppcc's ids from 1, the sink its depot" \
  check_write_path "$FIXTURES/tiny.sppcc" "" "# elementary: yes  exact: yes" "cost 10" "path 1 3 1"
run_test "--write-path: a .vrp's ids from 1, the sink its depot" \
  check_write_path "$FIXTURES/tiny.vrp" "" "# elementary: yes  exact: yes" "cost 6" "path 1 2 1"
run_test "--write-path: a .vrp's sink is the DEPOT_SECTION's vertex" \
  check_write_path "$TMP/depot2.vrp" "" "# elementary: yes  exact: yes" "cost 6" "path 2 1 2"
# --symmetric on .sppcc and .vrp (#391): the default mode's best cost from
# fewer labels, the routes in the file's numbering, and an error for a file
# whose distances are not symmetric.
symmetric_field() { # NAME ARGS...: NAME=value of a --stats solve
  local name="$1"
  shift
  "$SOLVER" --stats "$@" 2>&1 | sed -n "s/.*[[:space:]]$name=\([-0-9.]*\).*/\1/p" | head -1
}
check_symmetric_cost() {
  local off on
  off=$(symmetric_field cost "$@") && on=$(symmetric_field cost --symmetric "$@") || return 1
  [ -n "$off" ] && [ "$off" == "$on" ]
}
check_symmetric() {
  local off on
  check_symmetric_cost "$@" || return 1
  off=$(symmetric_field n_labels_created --no-parallel "$@")
  on=$(symmetric_field n_labels_created --no-parallel --symmetric "$@")
  [ -n "$off" ] && [ -n "$on" ] && [ "$on" -le "$off" ]
}
for file in spprclib/B-n45-k6-54.sppcc spprclib/B-n50-k8-40.sppcc; do
  for opts in "--ng 8" "--ng 24" "--ng 8 --ng-metric distance" "--ng 8 --no-cross-join" \
    "--ng 8 --steps 1,1" "--ng 8 --fix 20 --eliminate 20"; do
    # shellcheck disable=SC2086 # opts is a list of words
    run_test "--symmetric $opts $file: the same cost, no more labels" \
      check_symmetric $opts "$FIXTURES/$file"
  done
done
run_test "--symmetric without ng sets: the same cost" \
  check_symmetric --theta 1e9 "$FIXTURES/tiny.vrp"
run_test "--symmetric --write-path: a .sppcc's own ids" \
  check_write_path "$FIXTURES/tiny.sppcc" "--symmetric" "# elementary: yes  exact: yes" \
  "cost 10" "path 1 3 1"
run_test "--symmetric --write-path: a .vrp whose depot is vertex 2" \
  check_write_path "$TMP/depot2.vrp" "--symmetric" "# elementary: yes  exact: yes" "cost 6" \
  "path 2 1 2"
sed 's/^ 10  0  3  8$/ 10  0  4  8/' "$FIXTURES/tiny.sppcc" >"$TMP/asymmetric.sppcc"
run_test "an asymmetric .sppcc solves without --symmetric" \
  expect_exit_and_output 0 "cost=" "$SOLVER" "$TMP/asymmetric.sppcc"
run_test "--symmetric: an asymmetric .sppcc → exit 1, with the arc" \
  expect_exit_and_output 1 "not symmetric: the distance from 2 to 3 is 4, and back 3" \
  "$SOLVER" --symmetric "$TMP/asymmetric.sppcc"
run_test "--symmetric: a .graph → exit 1" \
  expect_exit_and_output 1 "symmetric takes .sppcc" "$SOLVER" --symmetric "$FIXTURES/tiny.graph"
# .sppg (#393): the .sppcc and .vrp files converted, whose arcs carry their
# head's dual and demand, then with a node limit as a resource of its own: a
# main one, or one past the first two.
mkdir "$TMP/sppg" "$TMP/limit" "$TMP/side"
"$SOLVER" --write-sppg "$TMP/sppg" "$FIXTURES/spprclib/B-n45-k6-54.sppcc" \
  "$FIXTURES/tiny.vrp" >/dev/null 2>&1
node_limit() { # FILE N_MAIN MOST: FILE and a node limit, the source counted
  awk -v main="$2" -v most="$3" '
    $1 == "p" { $6 = 2; $7 = main }
    $1 == "t" { source = $2 }
    $1 == "w" { $0 = $0 " " ($2 == source) " " most }
    $1 == "a" { $0 = $0 " 1" }
    { print }' "$1"
}
B45="$TMP/sppg/B-n45-k6-54.sppg"
node_limit "$B45" 2 6 >"$TMP/limit/B45.sppg"
node_limit "$B45" 1 6 >"$TMP/side/B45.sppg"
for file in "$B45" "$TMP/sppg/tiny.sppg" "$TMP/limit/B45.sppg" "$TMP/side/B45.sppg"; do
  for opts in "--ng 8" "--ng 8 --dynamic-ng" "--ng 8 --threads 1"; do
    # shellcheck disable=SC2086
    run_test "--symmetric $opts ${file#"$TMP/"}: the same cost (#393)" \
      check_symmetric_cost --theta 1e9 $opts "$file"
  done
done
check_node_limit() { # the limit binds, so the cases above test its join
  local free limited side
  free=$(symmetric_field cost --symmetric --ng 8 "$B45") || return 1
  limited=$(symmetric_field cost --symmetric --ng 8 "$TMP/limit/B45.sppg") || return 1
  side=$(symmetric_field cost --symmetric --ng 8 "$TMP/side/B45.sppg") || return 1
  [[ -n "$free" && "$free" != "$limited" && "$limited" == "$side" ]]
}
run_test "--symmetric: a node limit of an .sppg binds, main or not (#393)" check_node_limit
run_test "--symmetric --write-path: an .sppg's own ids (#393)" \
  check_write_path "$TMP/sppg/tiny.sppg" "--symmetric --ng 8" \
  "# elementary: yes  exact: yes" "cost 6" "path 0 1 4"
refused_sppg() { # REASON AWK: B45 with a node limit, changed by AWK
  awk "$2 { print }" "$TMP/side/B45.sppg" >"$TMP/refused.sppg"
  expect_exit_and_output 1 "$1" "$SOLVER" --symmetric "$TMP/refused.sppg"
}
# shellcheck disable=SC2016 # awk's fields
run_test "--symmetric: an .sppg arc unlike its arc back → exit 1 (#393)" \
  refused_sppg "not symmetric: the cost" '$1 == "a" && $2 == 3 && $3 == 7 { $4 += 1 }'
# shellcheck disable=SC2016 # awk's fields
run_test "--symmetric: an .sppg consumption unlike the arc back's → exit 1 (#393)" \
  refused_sppg "not symmetric: the consumption of resource 1" \
  '$1 == "a" && $2 == 3 && $3 == 7 { $6 = 2 }'
# shellcheck disable=SC2016 # awk's fields
run_test "--symmetric: an .sppg with one vertex's own window → exit 1 (#393)" \
  refused_sppg "resource 1 has another window at vertex 5" '$1 == "w" && $2 == 5 { $6 = 4 }'
# shellcheck disable=SC2016 # awk's fields
run_test "--symmetric: an .sppg resource that is not disposable → exit 1 (#393)" \
  refused_sppg "resource 1 is not disposable" '$1 == "t" { print; $0 = "k d n" }'
# shellcheck disable=SC2016 # awk's fields
run_test "--symmetric: an .sppg arc into the source → exit 1 (#393)" \
  refused_sppg "no arc into the source" '$1 == "a" && $2 == 3 && $3 == 7 { $3 = 0 }'
# shellcheck disable=SC2016 # awk's fields
run_test "--symmetric: an .sppg arc from the source to the sink → exit 1 (#393)" \
  refused_sppg "no arc from the source to the sink" \
  '$1 == "a" && $2 == 0 && $3 == 7 { $3 = 45 }'
# shellcheck disable=SC2016 # awk's fields
run_test "--symmetric: a missing .sppg arc into the sink, by its own ids → exit 1 (#393)" \
  refused_sppg "no arc from 7 back to 45" '$1 == "a" && $2 == 7 && $3 == 45 { $3 = 7 }'

run_test "--symmetric --mono → exit 1" \
  expect_exit_and_output 1 "drop --mono" "$SOLVER" --symmetric --mono "$FIXTURES/tiny.sppcc"

run_test "--write-path: a .graph's own ids" \
  check_write_path "$FIXTURES/tiny.graph" "" "# elementary: yes  exact: yes" "cost 9" "path 0 2 3 4"
run_test "--write-path: a .sppg's own ids" \
  check_write_path "$TMP/tiny.sppg" "" "# elementary: yes  exact: yes" "cost 9" "path 0 2 3 4"
run_test "--write-path: a heuristic solve is not exact" \
  check_write_path "$FIXTURES/tiny.graph" "--stage heuristic1" "# elementary: yes  exact: no" \
  "cost 9" "path 0 2 3 4"
# 99 visits fill the capacity: 3 (2 3)x49 costs 5 out, 98 arcs of 3, 5 back,
# less 9900; starting at 2 instead costs 10 more.
run_test "--write-path: a walk that repeats a vertex says so" \
  check_write_path "$TMP/laps.sppcc" "" "# elementary: no  exact: yes" "cost -9596" \
  "path 1$(printf ' 3 2%.0s' {1..49}) 3 1"
check_write_path_kept() {
  local out rc=0
  out=$("$SOLVER" --theta 1e9 --write-path "$TMP/wp" "$TMP/laps.sppcc" 2>&1) || rc=$?
  [ "$rc" -eq 1 ] && grep -q "laps.path exists, not overwriting it" <<<"$out" &&
    ! grep -q "cost=" <<<"$out"
}
run_test "--write-path never overwrites → exit 1, before solving" check_write_path_kept
check_write_path_none() {
  rm -rf "$TMP/wp" && mkdir "$TMP/wp" || return 1
  expect_exit_and_output 0 "no path below theta: --write-path wrote nothing" \
    "$SOLVER" --write-path "$TMP/wp" "$FIXTURES/tiny.sppcc" && [ ! -e "$TMP/wp/tiny.path" ]
}
run_test "--write-path, no path → exit 0, no file" check_write_path_none
run_test "--write-path into a missing directory → exit 1" \
  expect_exit_and_output 1 "is not a directory" "$SOLVER" --write-path "$TMP/missing" \
  "$FIXTURES/tiny.sppcc"
run_test "--write-path with --write-ng → exit 1" \
  expect_exit_and_output 1 "do not solve" "$SOLVER" --write-path "$TMP/wp" --write-ng "$TMP" --ng 2 \
  "$FIXTURES/tiny.vrp"

run_test "missing input → exit 1, cannot open" \
  expect_exit_and_output 1 "cannot open" "$SOLVER" "$FIXTURES/missing.graph"

run_test "unknown extension → exit 1" \
  expect_exit_and_output 1 "unknown extension" "$SOLVER" "$FIXTURES/../test_cli.sh"

run_test "--ng-metric distance on sppg → exit 1, not an abort" \
  expect_exit_and_output 1 "needs coordinates" "$SOLVER" --ng 2 --ng-metric distance "$FIXTURES/tiny.sppg"

# ── Malformed data, and what --ng and --steps do on .graph (#176) ──

sed 's/^ 2 3 0$/ 2 oops 0/' "$FIXTURES/tiny.vrp" >"$TMP/bad.vrp"
sed 's/^ 10  0  3  8$/ 10  0  x  8/' "$FIXTURES/tiny.sppcc" >"$TMP/bad.sppcc"
sed '/^NODE_WEIGHT_SECTION/,$d' "$FIXTURES/tiny.sppcc" >"$TMP/cut.sppcc"
sed 's/^n 3 3 1 2$/n 9 3 1 2/' "$FIXTURES/tiny.graph" >"$TMP/bad.graph"

# A bad file is named on stderr, exits 1, and the files around it are solved.
check_bad_file() {
  local bad="$1" rc=0
  shift
  "$SOLVER" "$@" "$FIXTURES/tiny.sppcc" "$bad" "$FIXTURES/tiny.sppcc" \
    >"$TMP/out" 2>"$TMP/err" || rc=$?
  [ "$rc" -eq 1 ] && grep -qF "$bad: " "$TMP/err" &&
    [ "$(grep -c "cost=" "$TMP/out")" -eq 2 ]
}

# The same for a conversion: the good file after it is converted.
check_bad_conversion() {
  local bad="$1" rc=0
  rm -rf "$TMP/conv"
  mkdir "$TMP/conv"
  "$SOLVER" --write-sppg "$TMP/conv" "$bad" "$FIXTURES/tiny.sppcc" >"$TMP/out" 2>"$TMP/err" || rc=$?
  [ "$rc" -eq 1 ] && grep -qF "$bad: " "$TMP/err" && [ -f "$TMP/conv/tiny.sppg" ] &&
    [ "$(wc -l <"$TMP/out")" -eq 1 ]
}

for bad in bad.vrp bad.sppcc cut.sppcc bad.graph; do
  run_test "$bad → exit 1, the other files solved" check_bad_file "$TMP/$bad"
  run_test "--write-sppg $bad → exit 1, the other file converted" check_bad_conversion "$TMP/$bad"
done

run_test "--write-ng on a malformed file → exit 1, not an abort" \
  expect_exit_and_output 1 "bad.vrp: vrp: malformed line" "$SOLVER" --write-ng "$TMP" --ng 2 "$TMP/bad.vrp"

# A path the file system refuses is that path's failure alone: here the
# output's name is too long to look up, and a link points at itself.
LONG=$(printf 'a%.0s' {1..251})
check_long_stem() {
  local rc=0
  rm -rf "$TMP/conv"
  mkdir "$TMP/conv"
  cp "$FIXTURES/tiny.vrp" "$TMP/$LONG.vrp" || return 1
  "$SOLVER" --write-sppg "$TMP/conv" "$TMP/$LONG.vrp" "$FIXTURES/tiny.sppcc" \
    >"$TMP/out" 2>"$TMP/err" || rc=$?
  [ "$rc" -eq 1 ] && grep -qF "$LONG.vrp: " "$TMP/err" && [ -f "$TMP/conv/tiny.sppg" ]
}
run_test "--write-sppg with a name too long → exit 1, the other file converted" check_long_stem
ln -s loop.vrp "$TMP/loop.vrp"
run_test "a link to itself → exit 1, the other files solved" check_bad_file "$TMP/loop.vrp"

# tiny.graph has sets of size 2, so --ng 3 has to build them.
run_test "--ng-metric distance on a .graph → exit 1, the other files solved" \
  check_bad_file "$FIXTURES/tiny.graph" --ng 3 --ng-metric distance

# ── Counts a .sppg p line declares and its data does not bear out (#179) ──

# Run under a limit of 1 GB of address space, which makes reading the counts
# into memory an allocation failure with another message: 2e9 vertices take
# 2 GB at a byte each. Single-threaded, since the stacks of a thread per CPU
# count against it. Only where the limit holds (macOS has none) and may be set
# (not where a lower one is): a reader that broke could take the machine's
# memory.
check_sppg_counts() {
  local error="$1" rc=0
  (
    ulimit -v 1000000 || exit 2
    "$SOLVER" --no-parallel --no-parallel-bidir \
      "$FIXTURES/tiny.sppg" "$TMP/counts.sppg" "$FIXTURES/tiny.sppg" >"$TMP/out" 2>"$TMP/err"
  ) || rc=$?
  [ "$rc" -eq 1 ] && grep -qF "counts.sppg: $error" "$TMP/err" &&
    [ "$(grep -c "cost=" "$TMP/out")" -eq 2 ]
}

if [ "$(uname -s)" = Linux ] && (ulimit -v 1000000) 2>/dev/null; then
  BEAR_OUT="line 1: more vertices or resources than the w, a and l lines bear out"
  printf 'p sppg 1 2000000000 0 1 1\nt 0 1\n' >"$TMP/counts.sppg"
  run_test ".sppg with 2e9 vertices and no lines → exit 1" check_sppg_counts "$BEAR_OUT"
  printf 'p sppg 1 2000000000 1 1 1\nt 0 1\nw 1999999999 0 1\na 0 1999999999 1 1\n' \
    >"$TMP/counts.sppg"
  run_test ".sppg with 2e9 vertices and a line naming the last → exit 1" \
    check_sppg_counts "$BEAR_OUT"
  printf 'p sppg 1 1 0 2000000000 1\nt 0 0\n' >"$TMP/counts.sppg"
  run_test ".sppg with 2e9 resources and no lines → exit 1" check_sppg_counts "$BEAR_OUT"
  printf 'p sppg 1 2 2000000000 1 1\nt 0 1\na 0 1 1 1\n' >"$TMP/counts.sppg"
  run_test ".sppg with 2e9 arcs and one a line → exit 1" \
    check_sppg_counts "line 0: fewer a lines than n_arcs"
  printf 'p sppg 1 2000000000 0 0 0\nlayers\nt 0 1\nl 1999999999 0\n' >"$TMP/counts.sppg"
  run_test ".sppg with 2e9 layered vertices and one l line → exit 1" \
    check_sppg_counts "line 0: layers given but not one l line per vertex"
else
  echo "SKIP: .sppg counts, the 1 GB address-space limit cannot be set here"
fi

# Customers 1 and 2 form a negative cycle; windows allow many laps.
cat >"$TMP/lap.graph" <<'EOF'
p lap 4 5 0
v 0 0 20 0 100
v 1 0 20 1 100
v 2 0 20 1 100
v 3 0 20 0 100
e 0 0 1 1 1
e 1 1 2 -3 1
e 2 2 1 -3 1
e 3 1 3 1 1
e 4 2 3 1 1
EOF
solve_lap() { "$SOLVER" "$@" "$TMP/lap.graph" 2>/dev/null | grep -o "cost=[^ ]*"; }
check_lap() {
  local default none
  default=$(solve_lap) || return 1
  none=$(solve_lap --ng 0) || return 1
  [ "$default" = "$(solve_lap --ng 8)" ] && [ "$default" = "cost=-1.000" ] &&
    [ -n "$none" ] && [ "$default" != "$none" ]
}
run_test ".graph without sets or a size → --ng 8" check_lap

# Grid sizes tell the steps apart: the library's xi rule (the default, #289),
# per-vertex (--auto-steps), 50 for time and 20 for capacity, or the ones
# given.
buckets() { "$SOLVER" --stats "$@" "$TMP/lap.graph" 2>/dev/null | grep -o "n_buckets=[0-9]*"; }
check_graph_steps() {
  local default auto given
  default=$(buckets) || return 1
  auto=$(buckets --auto-steps) || return 1
  given=$(buckets --steps 5,5) || return 1
  [ "$default" != "$auto" ] && [ "$default" != "$given" ] && [ "$auto" != "$given" ] &&
    [ "$(buckets --xi 100)" = "$default" ] &&
    [ "$(buckets --xi 25)" != "$default" ] &&
    [ "$(buckets --steps 0,0)" = "$default" ] &&
    [ "$(buckets --steps -1,-1)" = "$default" ] &&
    [ "$(buckets --auto-steps --steps 5,5)" = "$auto" ] &&
    [ "$(buckets --steps 5,0)" = "$(buckets --steps 5,20)" ] &&
    [ "$(buckets --steps 0,5)" = "$(buckets --steps 50,5)" ]
}
run_test ".graph: default = --xi 100; --steps and --auto-steps" check_graph_steps

# The first resource of a .graph (#291): time by default, and then --steps is
# time, capacity; --first-resource capacity swaps both. lap.graph's windows are
# 20 long and its capacity 100, so the steps tell the two apart.
check_first_resource() {
  local time capacity
  time=$(buckets --steps 50,5) || return 1
  capacity=$(buckets --first-resource capacity --steps 50,5) || return 1
  [ "$time" != "$capacity" ] &&
    [ "$(buckets --first-resource time --steps 50,5)" = "$time" ] &&
    [ "$(buckets --first-resource capacity --steps 5,50)" = "$time" ] &&
    [ "$(buckets --first-resource capacity --steps 5,0)" = \
      "$(buckets --first-resource capacity --steps 5,50)" ] &&
    [ "$(buckets --first-resource capacity --steps 0,5)" = \
      "$(buckets --first-resource capacity --steps 20,5)" ]
}
run_test ".graph: time first, --first-resource capacity swaps" check_first_resource
check_orders_agree() {
  local args a b
  for args in "--ng 0" "--ng 2" "--ng 8" "--ng 8 --mono"; do
    # shellcheck disable=SC2086  # one or more options, split
    a=$(solve_lap $args) && b=$(solve_lap $args --first-resource capacity) || return 1
    [ -n "$a" ] && [ "$a" = "$b" ] || return 1
  done
}
run_test ".graph: the same cost in both orders" check_orders_agree
# An .sppg keeps its file's order, which --write-sppg takes from the option:
# the w line's first window is time's or capacity's.
check_sppg_order() {
  local dir
  for dir in time capacity; do
    mkdir "$TMP/first-$dir" || return 1
    "$SOLVER" --first-resource "$dir" --write-sppg "$TMP/first-$dir" "$TMP/lap.graph" \
      >/dev/null 2>&1 || return 1
  done
  mkdir "$TMP/first-default" || return 1
  "$SOLVER" --write-sppg "$TMP/first-default" "$TMP/lap.graph" >/dev/null 2>&1 || return 1
  cmp -s "$TMP/first-default/lap.sppg" "$TMP/first-time/lap.sppg" &&
    ! cmp -s "$TMP/first-time/lap.sppg" "$TMP/first-capacity/lap.sppg"
}
run_test "--write-sppg writes a .graph's resources in the order chosen" check_sppg_order
run_test "--first-resource with neither resource → exit 1" \
  expect_exit_and_output 1 "use time|capacity" "$SOLVER" --first-resource demand "$TMP/lap.graph"

# --acyclic-steps (#221): the same optimum with no cyclic SCC; a second step
# may be given, a first step or --auto-steps not; an arc that uses no first
# resource is refused.
acyclic_stats() { "$SOLVER" --ng 8 --stats "$@" "$FIXTURES/spprclib/B-n45-k6-54.sppcc" 2>/dev/null; }
check_acyclic() {
  local out
  out=$(acyclic_stats --acyclic-steps) || return 1
  grep -q "cost=-135225.000" <<<"$out" &&
    grep -q "n_cyclic_sccs_fw=0  n_cyclic_sccs_bw=0" <<<"$out" &&
    grep -q "n_dominated_after_extension_fw=0  n_dominated_after_extension_bw=0" <<<"$out" &&
    out=$(acyclic_stats --acyclic-steps --steps 0,1) &&
    grep -q "cost=-135225.000" <<<"$out"
}
run_test "--acyclic-steps → optimal, no cyclic SCC" check_acyclic
run_test "--acyclic-steps with a first step → exit 1" \
  expect_exit_and_output 1 "drop --auto-steps" "$SOLVER" --acyclic-steps --steps 5,1 \
  "$FIXTURES/tiny.sppcc"
run_test "--acyclic-steps with --auto-steps → exit 1" \
  expect_exit_and_output 1 "drop --auto-steps" "$SOLVER" --acyclic-steps --auto-steps \
  "$FIXTURES/tiny.sppcc"
run_test "--acyclic-steps on a .graph with a free arc → exit 1" \
  expect_exit_and_output 1 "acyclic_steps needs every arc" "$SOLVER" --acyclic-steps \
  --first-resource capacity "$FIXTURES/tiny.graph"
run_test "--acyclic-steps on it with time first → exit 0" \
  expect_exit_and_output 0 "cost=9.000" "$SOLVER" --acyclic-steps --theta 1e9 \
  "$FIXTURES/tiny.graph"

# --eager-dominance (#222): the same optimum, fewer labels kept.
non_dominated() { grep -o "n_non_dominated=[0-9]*" | head -1 | cut -d= -f2; }
check_eager() {
  local on off
  on=$(acyclic_stats --eager-dominance) || return 1
  off=$(acyclic_stats) || return 1
  grep -q "cost=-135225.000" <<<"$on" &&
    [[ $(non_dominated <<<"$on") -lt $(non_dominated <<<"$off") ]]
}
run_test "--eager-dominance → optimal, fewer labels kept" check_eager

# --no-eager-dominance (#226): one main resource takes it off by default, and
# the last of the two flags wins.
check_no_eager() {
  local on off no last_on last_off
  on=$(acyclic_stats --eager-dominance | non_dominated) || return 1
  off=$(acyclic_stats | non_dominated) || return 1
  no=$(acyclic_stats --no-eager-dominance | non_dominated) || return 1
  last_on=$(acyclic_stats --no-eager-dominance --eager-dominance | non_dominated) || return 1
  last_off=$(acyclic_stats --eager-dominance --no-eager-dominance | non_dominated) || return 1
  [[ $on -lt $off && $no -eq $off && $last_on -eq $on && $last_off -eq $off ]]
}
run_test "--no-eager-dominance → the default on one main resource; last flag wins" \
  check_no_eager

# Two main resources take eager dominance on by default (#294).
graph_stats() { "$SOLVER" --ng 8 --theta 100 --stats "$@" "$FIXTURES/tiny.graph" 2>/dev/null; }
check_eager_graph() {
  local dflt on off
  dflt=$(graph_stats) || return 1
  on=$(graph_stats --eager-dominance | non_dominated) || return 1
  off=$(graph_stats --no-eager-dominance | non_dominated) || return 1
  grep -q "cost=9.000" <<<"$dflt" &&
    [[ $(non_dominated <<<"$dflt") -eq $on && $on -lt $off ]]
}
run_test "eager dominance on by default on a .graph" check_eager_graph

# --release-dominated (#231, on by default since #242): the same optimum and
# label counts as --no-release-dominated, fewer slots; the last flag wins.
# Without --release-parents (on by default since #248), whose cascade would
# free these labels too.
# stat_of prints nothing for a key --stats lacks: same_stat then fails.
stat_of() { grep -o "$1=[0-9]*" | head -1 | cut -d= -f2; }
same_stat() {
  local a b
  a=$(stat_of "$1" <<<"$2")
  b=$(stat_of "$1" <<<"$3")
  [[ -n $a && $a -eq $b ]]
}
# --join-dominance (#321): the same labelling and optimum, labels kept out of
# the join; none with --mono or eager dominance.
check_join_dominance() {
  local on off mono eager
  on=$(acyclic_stats --join-dominance) || return 1
  off=$(acyclic_stats --no-cross-join) || return 1  # off with the option too
  mono=$(acyclic_stats --join-dominance --mono) || return 1
  eager=$(acyclic_stats --join-dominance --eager-dominance) || return 1
  grep -q "cost=-135225.000" <<<"$on" &&
    same_stat n_labels_created "$on" "$off" &&
    same_stat n_dominance_checks "$on" "$off" &&
    [[ $(stat_of n_join_dominated <<<"$on") -gt 0 ]] &&
    [[ $(stat_of n_join_dominated <<<"$mono") == 0 ]] &&
    [[ $(stat_of n_join_dominated <<<"$eager") == 0 ]] &&
    ! grep -q n_join_dominated <<<"$off"
}
run_test "--join-dominance → optimal, dominated labels out of the join" check_join_dominance

# --scc-c-best (#339): the same optimum and counts, on the default grid and a
# fine one.
check_scc_c_best() {
  local on off step
  for step in "" 1; do
    on=$(acyclic_stats ${step:+--steps "$step,0"} --scc-c-best) || return 1
    off=$(acyclic_stats ${step:+--steps "$step,0"} --no-scc-c-best) || return 1
    grep -q "cost=-135225.000" <<<"$on" &&
      same_stat n_labels_created "$on" "$off" &&
      same_stat n_non_dominated "$on" "$off" &&
      same_stat n_dominance_checks "$on" "$off" || return 1
  done
}
run_test "--scc-c-best → optimal, the same counts" check_scc_c_best

# --skip-batch-sorts (#352): the same optimum and counts.
check_skip_batch_sorts() {
  local on off
  on=$(acyclic_stats --skip-batch-sorts) || return 1
  off=$(acyclic_stats --no-skip-batch-sorts) || return 1
  grep -q "cost=-135225.000" <<<"$on" &&
    same_stat n_labels_created "$on" "$off" &&
    same_stat n_non_dominated "$on" "$off" &&
    same_stat n_dominance_checks "$on" "$off"
}
run_test "--skip-batch-sorts → optimal, the same counts" check_skip_batch_sorts

# --completion-prune (#318), the default at any thread count (#371): the same
# optimum, fewer labels kept with theta 1% above it, in each mode. Without the
# early test (#374), which would leave it little to drop.
prune_stats() {
  "$SOLVER" --ng 8 --theta -133872 --stats "$@" \
    "$FIXTURES/spprclib/B-n45-k6-54.sppcc" 2>/dev/null
}
check_completion_prune() {
  local mode threads on off unset
  for mode in "" --mono; do
    for threads in 1 2; do
      on=$(prune_stats --threads "$threads" ${mode:+"$mode"} \
        --no-early-completion-prune --no-completion-prune --completion-prune) || return 1
      off=$(prune_stats --threads "$threads" ${mode:+"$mode"} \
        --completion-prune --no-completion-prune) || return 1
      unset=$(prune_stats --threads "$threads" ${mode:+"$mode"} \
        --no-early-completion-prune) || return 1
      grep -q "cost=-135225.000" <<<"$on" || return 1
      grep -q "cost=-135225.000" <<<"$off" || return 1
      same_stat n_labels_created "$on" "$unset" || return 1
      [[ $(non_dominated <<<"$on") -lt $(non_dominated <<<"$off") ]] || return 1
    done
  done
}
run_test "--completion-prune → optimal, fewer labels kept" check_completion_prune

# --early-completion-prune (#374), the default: the same labels kept and
# compared (it skips no dead end on this instance), fewer built,
# and nothing without the completion prune.
check_early_completion_prune() {
  local mode threads on off unset none
  for mode in "" --mono; do
    for threads in 1 2; do
      on=$(prune_stats --threads "$threads" ${mode:+"$mode"} \
        --no-early-completion-prune --early-completion-prune) || return 1
      off=$(prune_stats --threads "$threads" ${mode:+"$mode"} \
        --early-completion-prune --no-early-completion-prune) || return 1
      unset=$(prune_stats --threads "$threads" ${mode:+"$mode"}) || return 1
      grep -q "cost=-135225.000" <<<"$on" || return 1
      [[ $(non_dominated <<<"$on") == "$(non_dominated <<<"$off")" ]] || return 1
      same_stat n_dominance_checks "$on" "$off" || return 1
      same_stat n_labels_created "$on" "$unset" || return 1
      [[ $(stat_of n_labels_created <<<"$on") -lt $(stat_of n_labels_created <<<"$off") ]] ||
        return 1
    done
  done
  on=$(prune_stats --mono --no-completion-prune --early-completion-prune) || return 1
  none=$(prune_stats --mono --no-completion-prune --no-early-completion-prune) || return 1
  same_stat n_labels_created "$on" "$none"
}
run_test "--early-completion-prune → the same labels kept, fewer built" \
  check_early_completion_prune

# --completion-from-backward (#376): the same optimum from fewer labels built
# where backward is labelled first, on one thread, and nothing on two.
check_completion_from_backward() {
  local threads on off unset
  for threads in 1 2; do
    on=$(prune_stats --threads "$threads" \
      --no-completion-from-backward --completion-from-backward) || return 1
    off=$(prune_stats --threads "$threads" \
      --completion-from-backward --no-completion-from-backward) || return 1
    unset=$(prune_stats --threads "$threads") || return 1
    grep -q "cost=-135225.000" <<<"$on" || return 1
    same_stat n_labels_created "$on" "$unset" || return 1
    if [[ "$threads" == 1 ]]; then
      [[ $(stat_of n_labels_created <<<"$on") -lt $(stat_of n_labels_created <<<"$off") ]] ||
        return 1
    else
      same_stat n_labels_created "$on" "$off" || return 1
    fi
  done
}
run_test "--completion-from-backward → optimal, fewer labels built on one thread" \
  check_completion_from_backward

# --scan-index-from (#369): the same labels made, kept and compared, from more
# memory for the label columns; a negative number is refused.
check_scan_index_from() {
  local on off
  on=$(prune_stats --threads 1 --scan-index-from 1) || return 1
  off=$(prune_stats --threads 1 --scan-index-from 0) || return 1
  grep -q "cost=-135225.000" <<<"$on" || return 1
  [[ $(non_dominated <<<"$on") == "$(non_dominated <<<"$off")" ]] || return 1
  same_stat n_labels_created "$on" "$off" || return 1
  same_stat n_dominance_checks "$on" "$off" || return 1
  [[ $(stat_of label_column_bytes <<<"$on") -gt $(stat_of label_column_bytes <<<"$off") ]] ||
    return 1
  ! prune_stats --scan-index-from -1 2>/dev/null
}
run_test "--scan-index-from → the same labels, larger columns" check_scan_index_from

# --drop-below-midpoint (#350): the same optimum and labels made, fewer kept and
# compared, on a graph with time windows. On by default there, with two main
# resources (#347).
midpoint_stats() {
  "$SOLVER" --ng 8 --threads 1 --stats "$@" \
    "$FIXTURES/midpoint/R209_25_snap436.graph" 2>/dev/null
}
check_drop_below_midpoint() {
  local on off unset
  on=$(midpoint_stats --mid-frac 0.2 --drop-below-midpoint) || return 1
  off=$(midpoint_stats --mid-frac 0.2 --no-drop-below-midpoint) || return 1
  unset=$(midpoint_stats --mid-frac 0.2) || return 1
  grep -q "cost=-2737.407 " <<<"$on" &&
    grep -q "cost=-2737.407 " <<<"$off" &&
    same_stat n_labels_created "$on" "$off" &&
    [[ $(stat_of n_non_dominated_bw <<<"$on") -lt $(stat_of n_non_dominated_bw <<<"$off") ]] &&
    [[ $(stat_of n_dominance_checks <<<"$on") -lt $(stat_of n_dominance_checks <<<"$off") ]] &&
    same_stat n_non_dominated_bw "$on" "$unset" &&
    same_stat n_dominance_checks "$on" "$unset"
}
run_test "--drop-below-midpoint → optimal, fewer bw labels kept" check_drop_below_midpoint

# --prune-to-built-paths (#332): as many paths and the same best cost as
# with it off, from fewer candidates; on by default (#361), without a count
# too, and --enumerate refuses a count.
built_stats() {
  "$SOLVER" --ng 8 --threads 1 --max-paths 0 --stats "$@" \
    "$FIXTURES/spprclib/B-n45-k6-54.sppcc" 2>/dev/null
}
check_built_paths() {
  local on off unset plain
  on=$(built_stats --max-built-paths 5 --no-prune-to-built-paths --prune-to-built-paths) ||
    return 1
  off=$(built_stats --max-built-paths 5 --no-prune-to-built-paths) || return 1
  unset=$(built_stats --max-built-paths 5) || return 1
  plain=$(built_stats) || return 1
  grep -q "cost=-135225.000  paths=5" <<<"$on" &&
    grep -q "cost=-135225.000  paths=5" <<<"$off" &&
    same_stat n_labels_created "$on" "$off" &&
    [[ $(stat_of n_path_candidates <<<"$on") -lt $(stat_of n_path_candidates <<<"$off") ]] &&
    same_stat n_path_candidates "$on" "$unset" &&
    built_stats --prune-to-built-paths >/dev/null &&
    ! built_stats --max-built-paths -1 >/dev/null &&
    ! built_stats --eliminate 100 --enumerate --max-built-paths 5 >/dev/null &&
    ! grep -q n_path_candidates <<<"$plain"
}
run_test "--prune-to-built-paths → same paths count, fewer candidates" check_built_paths

# --max-join-candidates (#383): past it a solve without a limit returns that
# many paths and warns, one with a limit the same as without the bound.
join_bound() {
  "$SOLVER" --ng 8 --threads 2 --max-paths 0 "$@" \
    "$FIXTURES/spprclib/B-n45-k6-54.sppcc" 2>"$TMP/err"
}
check_join_bound() {
  local all cut some
  all=$(join_bound --max-join-candidates 0) && ! grep -q warning "$TMP/err" || return 1
  all=$(grep -o "cost=.* paths=[0-9]* " <<<"$all") || return 1  # without the time
  some=$(join_bound) && grep -qF -- "$all" <<<"$some" && ! grep -q warning "$TMP/err" || return 1
  cut=$(join_bound --max-join-candidates 20) || return 1
  grep -q "cost=-135225.000  paths=20 " <<<"$cut" && ! grep -q "paths=20 " <<<"$all" &&
    [ "$(grep -c "warning: the join found more paths than it keeps" "$TMP/err")" -eq 1 ] ||
    return 1
  some=$(join_bound --max-join-candidates 20 --max-built-paths 5 --no-prune-to-built-paths) &&
    grep -q "cost=-135225.000  paths=5 " <<<"$some" && ! grep -q warning "$TMP/err" || return 1
  ! join_bound --max-join-candidates -1 >/dev/null && ! join_bound --max-join-candidates x >/dev/null
}
run_test "--max-join-candidates → the cheapest paths and a warning" check_join_bound

# --ng-reachability (#338): the same optimum, fewer labels kept (on one thread
# without the completion prune, which drops them first); nothing to do without
# ng sets.
check_ng_reachability() {
  local on off none_on none_off
  on=$(acyclic_stats --threads 1 --no-completion-prune --ng-reachability) || return 1
  off=$(acyclic_stats --threads 1 --no-completion-prune) || return 1
  none_on=$(graph_stats --ng 0 --ng-reachability) || return 1
  none_off=$(graph_stats --ng 0) || return 1
  grep -q "cost=-135225.000" <<<"$on" &&
    [[ $(non_dominated <<<"$on") -lt $(non_dominated <<<"$off") ]] &&
    same_stat n_labels_created "$none_on" "$none_off" &&
    same_stat n_non_dominated "$none_on" "$none_off"
}
run_test "--ng-reachability → optimal, fewer labels kept" check_ng_reachability

check_release() {
  local on off dflt_dom last_on last_off
  on=$(acyclic_stats --no-release-parents --release-dominated) || return 1
  off=$(acyclic_stats --no-release-parents --no-release-dominated) || return 1
  # release_dominated's default, with parents off.
  dflt_dom=$(acyclic_stats --no-release-parents) || return 1
  last_on=$(acyclic_stats --no-release-parents --no-release-dominated --release-dominated) ||
    return 1
  last_off=$(acyclic_stats --no-release-parents --release-dominated --no-release-dominated) ||
    return 1
  grep -q "cost=-135225.000" <<<"$on" &&
    same_stat n_labels_created "$on" "$off" &&
    same_stat n_non_dominated "$on" "$off" &&
    [[ $(stat_of n_label_slots <<<"$on") -lt $(stat_of n_label_slots <<<"$off") ]] &&
    same_stat n_label_slots "$on" "$dflt_dom" &&
    same_stat n_label_slots "$on" "$last_on" &&
    same_stat n_label_slots "$off" "$last_off"
}
run_test "--release-dominated → optimal, same labels, fewer slots; on by default" \
  check_release

# --shrink-label-columns (#234, on by default since #249): the same optimum
# and label counts as --no-shrink-label-columns, fewer column bytes; the last
# flag wins.
check_shrink() {
  local on off dflt last_on last_off b_on b_off
  on=$(acyclic_stats --shrink-label-columns) || return 1
  off=$(acyclic_stats --no-shrink-label-columns) || return 1
  dflt=$(acyclic_stats) || return 1
  last_on=$(acyclic_stats --no-shrink-label-columns --shrink-label-columns) || return 1
  last_off=$(acyclic_stats --shrink-label-columns --no-shrink-label-columns) || return 1
  b_on=$(stat_of label_column_bytes <<<"$on")
  b_off=$(stat_of label_column_bytes <<<"$off")
  grep -q "cost=-135225.000" <<<"$on" &&
    grep -q "cost=-135225.000" <<<"$off" &&
    same_stat n_labels_created "$on" "$off" &&
    same_stat n_non_dominated "$on" "$off" &&
    same_stat n_dominance_checks "$on" "$off" &&
    [[ -n $b_on && -n $b_off && $b_on -lt $b_off ]] &&
    same_stat label_column_bytes "$on" "$dflt" &&
    same_stat label_column_bytes "$on" "$last_on" &&
    same_stat label_column_bytes "$off" "$last_off"
}
run_test "--shrink-label-columns → optimal, same labels, fewer column bytes; on by default" \
  check_shrink

# --release-parents (#240, on by default since #248): the same optimum and
# label counts as --no-release-parents (release_dominated alone), and fewer
# slots; the last flag wins; nothing without --release-dominated. Only a
# cyclic SCC drops a label it extended, so the grid is coarse: 5 cyclic SCCs a
# direction at step 20.
check_release_parents() {
  local on off dflt last_on last_off no_dom no_both
  on=$(acyclic_stats --steps 20,1 --release-parents) || return 1
  off=$(acyclic_stats --steps 20,1 --no-release-parents) || return 1
  dflt=$(acyclic_stats --steps 20,1) || return 1
  last_on=$(acyclic_stats --steps 20,1 --no-release-parents --release-parents) || return 1
  last_off=$(acyclic_stats --steps 20,1 --release-parents --no-release-parents) || return 1
  no_dom=$(acyclic_stats --steps 20,1 --no-release-dominated) || return 1
  no_both=$(acyclic_stats --steps 20,1 --no-release-dominated --no-release-parents) || return 1
  grep -q "cost=-135225.000" <<<"$on" &&
    same_stat n_labels_created "$on" "$off" &&
    same_stat n_non_dominated "$on" "$off" &&
    [[ $(stat_of n_label_slots <<<"$on") -lt $(stat_of n_label_slots <<<"$off") ]] &&
    same_stat n_label_slots "$on" "$dflt" &&
    same_stat n_label_slots "$on" "$last_on" &&
    same_stat n_label_slots "$off" "$last_off" &&
    same_stat n_label_slots "$no_dom" "$no_both"
}
run_test "--release-parents → optimal, same labels, fewer slots; on by default" \
  check_release_parents

# --grow-label-blocks (#235, on by default since #250): the same optimum,
# label counts and slots as --no-grow-label-blocks, fewer pool bytes; the
# last flag wins.
check_grow() {
  local on off dflt last_on last_off b_on b_off
  on=$(acyclic_stats --grow-label-blocks) || return 1
  off=$(acyclic_stats --no-grow-label-blocks) || return 1
  dflt=$(acyclic_stats) || return 1
  last_on=$(acyclic_stats --no-grow-label-blocks --grow-label-blocks) || return 1
  last_off=$(acyclic_stats --grow-label-blocks --no-grow-label-blocks) || return 1
  b_on=$(stat_of label_pool_bytes <<<"$on")
  b_off=$(stat_of label_pool_bytes <<<"$off")
  grep -q "cost=-135225.000" <<<"$on" &&
    grep -q "cost=-135225.000" <<<"$off" &&
    same_stat n_labels_created "$on" "$off" &&
    same_stat n_non_dominated "$on" "$off" &&
    same_stat n_dominance_checks "$on" "$off" &&
    same_stat n_label_slots "$on" "$off" &&
    [[ -n $b_on && -n $b_off && $b_on -lt $b_off ]] &&
    same_stat label_pool_bytes "$on" "$dflt" &&
    same_stat label_pool_bytes "$on" "$last_on" &&
    same_stat label_pool_bytes "$off" "$last_off"
}
run_test "--grow-label-blocks → optimal, same labels, fewer pool bytes; on by default" \
  check_grow

# A solve's sets hold 31 entries at most, and so do the ones written for it;
# on the global ng set (the banner says "ng set") they hold K (#310).
awk 'BEGIN {
  n = 40
  print "NAME : big\nDIMENSION : " n "\nCAPACITY : 100\nNODE_COORD_SECTION"
  for (i = 1; i <= n; i++) print i, i % 7, i * i % 11
  print "DEMAND_SECTION"; for (i = 1; i <= n; i++) print i, (i > 1)
  print "DEPOT_SECTION\n1\n-1\nPROFIT_SECTION"; for (i = 1; i <= n; i++) print i, i % 5
}' >"$TMP/big.vrp"
check_write_ng_cap() {
  "$SOLVER" --write-ng "$TMP" --ng 31 "$TMP/big.vrp" >/dev/null 2>&1 || return 1
  "$SOLVER" --write-ng "$TMP" --ng 36 "$TMP/big.vrp" >/dev/null 2>&1 || return 1
  local want=31
  if grep -q "ng set" <<<"$("$SOLVER" --version)"; then
    want=36
    ! cmp -s "$TMP/big.ng31.csv" "$TMP/big.ng36.csv" || return 1
  else
    cmp -s "$TMP/big.ng31.csv" "$TMP/big.ng36.csv" || return 1
  fi
  awk -F, -v want="$want" \
    'NR < 41 { n = 0; for (j = 1; j <= NF; j++) n += $j; if (n != want) exit 1 }' "$TMP/big.ng36.csv"
}
run_test "--write-ng with K > 31 writes the entries a solve keeps" check_write_ng_cap

# ── Negative consumption of the first main resource (#271) ──

# 0→1→2→3→4, consuming 7, 0, -2, 7 of [0, 12]: solved forward only, with one
# warning on stderr, which --mono does not need.
cat >"$TMP/falls.sppg" <<'EOF'
p sppg 1 5 4 1 1
t 0 4
k d
domain general
w 0 0 12
w 1 0 12
w 2 0 12
w 3 0 12
w 4 0 12
a 0 1 -1 7
a 1 2 -1 0
a 2 3 -1 -2
a 3 4 -1 7
EOF
check_falls() {
  "$SOLVER" "$@" "$TMP/falls.sppg" >"$TMP/out" 2>"$TMP/err" &&
    grep -q "cost=-4.000  paths=1" "$TMP/out" && ! grep -q "warning" "$TMP/out"
}
check_falls_bidir() {
  check_falls "$@" && [ "$(grep -c "warning" "$TMP/err")" -eq 1 ] &&
    grep -qF "falls.sppg: warning: an arc consumes a negative amount" "$TMP/err"
}
check_falls_mono() { check_falls --mono && ! grep -q "warning" "$TMP/err"; }
run_test "negative consumption → solved forward only, with a warning" check_falls_bidir
run_test "negative consumption --parallel → the same" check_falls_bidir --parallel
run_test "negative consumption --mono → no warning" check_falls_mono

# ── Label cap (#174) ──

# A solve cut by the label cap: exit 0, one warning on stderr naming the file
# and without the "cost=" the benchmark scripts look for, none of it on stdout.
expect_cap_warning() {
  local file="$1" warnings
  shift
  "$SOLVER" --max-scc-labels 1 --steps 1000,1000 --theta 1e9 "$@" "$file" >"$TMP/out" 2>"$TMP/err" || return 1
  warnings=$(grep -c "warning: the label cap" "$TMP/err") || return 1
  [ "$warnings" -eq 1 ] &&
    grep -qF "$file: warning: the label cap" "$TMP/err" &&
    grep -q "not exact" "$TMP/err" &&
    ! grep -q "unbounded" "$TMP/err" &&
    ! grep -q "cost=" "$TMP/err" &&
    ! grep -q "warning" "$TMP/out"
}

expect_no_cap_warning() {
  "$SOLVER" "$@" >"$TMP/out" 2>"$TMP/err" || return 1
  ! grep -qE "label cap|memory limit|unbounded" "$TMP/out" "$TMP/err"
}

# Each format, with and without ng-path, has its own solve in the CLI. One
# bucket per vertex puts the customers of these in one SCC, so a cap of 1 cuts.
for file in tiny.sppcc tiny.vrp cap/cyclic.graph cap/cyclic.sppg; do
  for ng in 0 2; do
    for mode in --mono --no-parallel-bidir --parallel --no-parallel; do
      run_test "capped $file --ng $ng $mode → warning, exit 0" \
        expect_cap_warning "$FIXTURES/$file" --ng "$ng" "$mode"
      run_test "uncapped $file --ng $ng $mode → no warning" \
        expect_no_cap_warning --steps 1000,1000 --theta 1e9 --ng "$ng" "$mode" "$FIXTURES/$file"
    done
  done
done

run_test "capped cyclic_side.sppg → warning, exit 0" \
  expect_cap_warning "$FIXTURES/cap/cyclic_side.sppg"

run_test "capped cyclic_side.sppg --ng 2 → warning, exit 0" \
  expect_cap_warning "$FIXTURES/cap/cyclic_side.sppg" --ng 2

run_test "capped heuristic stage → warning, exit 0" \
  expect_cap_warning "$FIXTURES/cap/cyclic.sppg" --stage heuristic1

# The case the warning is for: the cap hides the only path below theta.
check_capped_empty() {
  local f="$FIXTURES/tiny.sppcc"
  expect_cap_warning "$f" --mono --theta 15 --no-completion-prune || return 1
  grep -q "paths=0" "$TMP/out" || return 1
  expect_no_cap_warning --mono --steps 1000,1000 --theta 15 "$f" || return 1
  grep -q "cost=10.000  paths=1" "$TMP/out"
}
run_test "capped, no path found where one exists → warning" check_capped_empty

# ── A relaxation without a finite optimum (#345) ──

# The cycle 1→2→1 costs -3 a lap and consumes nothing, so no cap is large
# enough; at --ng 1 both have 3 as their neighbour, not each other. Where arc
# 1→2 consumes some of the second resource, a side one here, that bounds the
# laps at 100, and the cap is only too small.
write_laps() {
  cat <<EOF
p sppg 1 5 6 2 1
t 0 4
k d d
domain general
w 0 0 10 0 100
w 1 0 10 0 100
w 2 0 10 0 100
w 3 0 10 0 100
w 4 0 10 0 100
a 0 1 1 1 0
a 1 2 -2 0 $1
a 2 1 -1 0 0
a 2 3 -3 1 0
a 1 3 -3 1 0
a 3 4 1 1 0
EOF
}
write_laps 0 >"$TMP/laps.sppg"
write_laps 1 >"$TMP/laps_bounded.sppg"
expect_unbounded() {
  "$SOLVER" --max-scc-labels 200 "$@" "$TMP/laps.sppg" >"$TMP/out" 2>"$TMP/err" || return 1
  [ "$(grep -c "warning" "$TMP/err")" -eq 2 ] &&
    grep -qF "laps.sppg: warning: the label cap" "$TMP/err" &&
    grep -qF "laps.sppg: warning: the relaxation looks unbounded" "$TMP/err" &&
    ! grep -q "cost=" "$TMP/err" &&
    ! grep -q "warning" "$TMP/out"
}
for ng in 0 1; do
  for mode in --mono --no-parallel-bidir --parallel; do
    run_test "free negative cycle --ng $ng $mode → looks unbounded" \
      expect_unbounded --ng "$ng" "$mode"
  done
done
check_laps_bounded() {
  "$SOLVER" --max-scc-labels 60 --mono "$TMP/laps_bounded.sppg" >"$TMP/out" 2>"$TMP/err" &&
    grep -q "warning: the label cap" "$TMP/err" && ! grep -q "unbounded" "$TMP/err" &&
    expect_no_cap_warning --mono "$TMP/laps_bounded.sppg"
}
run_test "negative cycle a resource bounds → only the cap's warning" check_laps_bounded
# What the warning says to try: from the sets of --ng 1 to 0→1→2→3→4.
check_laps_dynamic() {
  expect_no_cap_warning --max-scc-labels 200 --ng 1 --dynamic-ng "$TMP/laps.sppg" &&
    grep -q "cost=-3.000  paths=1" "$TMP/out"
}
run_test "free negative cycle --dynamic-ng → solved" check_laps_dynamic

# A failed write to stdout must not be lost: not by the flush at exit (#180),
# nor by the one before the warning. macOS has no /dev/full.
if [ -w /dev/full ]; then
  check_full_stdout() {
    local rc=0
    "$SOLVER" "$@" >/dev/full 2>"$TMP/err" || rc=$?
    [ "$rc" -eq 1 ] && grep -q "^error: stdout: " "$TMP/err"
  }
  check_full_stdout_conversion() {
    rm -rf "$TMP/conv"
    mkdir "$TMP/conv"
    check_full_stdout "$@"
  }
  # The flush before the warning fails, so the warning is not reached.
  check_full_stdout_capped() {
    check_full_stdout "$@" && ! grep -q "warning: the label cap" "$TMP/err"
  }
  run_test "capped, stdout full → exit 1" check_full_stdout_capped \
    --max-scc-labels 1 --steps 1000,1000 --theta 1e9 "$FIXTURES/cap/cyclic.sppg"
  run_test "stdout full → exit 1" check_full_stdout "$FIXTURES/tiny.sppcc"
  run_test "--csv, stdout full → exit 1" check_full_stdout --csv "$FIXTURES/tiny.sppcc"
  run_test "--stats --timing, stdout full → exit 1" \
    check_full_stdout --stats --timing "$FIXTURES/tiny.graph"
  run_test "--version, stdout full → exit 1" check_full_stdout --version
  run_test "--help, stdout full → exit 1" check_full_stdout --help
  run_test "--write-sppg, stdout full → exit 1" \
    check_full_stdout_conversion --write-sppg "$TMP/conv" "$FIXTURES/tiny.vrp"
  run_test "--write-ng, stdout full → exit 1" \
    check_full_stdout_conversion --write-ng "$TMP/conv" --ng 2 "$FIXTURES/tiny.vrp"

  # More than stdio's buffer holds, so a write fails before any flush: println
  # throws then, or the flush in main finds the stream's error flag set.
  mapfile -t MANY < <(for _ in {1..600}; do echo "$FIXTURES/tiny.sppcc"; done)
  run_test "stdout full before the last file → exit 1" \
    check_full_stdout --no-parallel --no-parallel-bidir --csv "${MANY[@]}"
else
  echo "SKIP: a failed write to stdout, no /dev/full here"
fi

# A capped CSV is the header and one row of as many fields, as uncapped.
check_capped_csv() {
  expect_cap_warning "$FIXTURES/cap/cyclic.sppg" --csv || return 1
  awk -F, 'NR == 1 { n = NF } NF != n { exit 1 } END { if (NR != 2 || n != 21) exit 1 }' "$TMP/out"
}
run_test "capped --csv → warning on stderr, same columns" check_capped_csv

# The benchmark scripts tell a capped solve by the warning (#177): their
# matcher must know the CLI's text, in the merged output they read.
# shellcheck source=../benchmarks/solver_output.sh
source "$(dirname "${BASH_SOURCE[0]}")/../benchmarks/solver_output.sh"
check_benchmark_matcher() {
  local f="$FIXTURES/cap/cyclic.sppg" out
  out=$("$SOLVER" --max-scc-labels 1 --steps 1000,1000 --theta 1e9 "$f" 2>&1) || return 1
  label_cap_hit "$out" || return 1
  out=$("$SOLVER" --steps 1000,1000 --theta 1e9 "$f" 2>&1) || return 1
  ! label_cap_hit "$out"
}
run_test "benchmark scripts' matcher knows a capped solve" check_benchmark_matcher

# Merged, each warning follows its own result and cuts no row.
check_merged_order() {
  local f="$FIXTURES/cap/cyclic.sppg"
  "$SOLVER" --max-scc-labels 1 --steps 1000,1000 --theta 1e9 --csv "$f" "$f" >"$TMP/out" 2>&1 || return 1
  awk -F, '/warning: the label cap/ { if (!row) exit 1; row = 0; n++; next }
    /^cyclic,sppg,/ { if (row || NF != 21) exit 1; row = 1 }
    END { if (n != 2 || row) exit 1 }' "$TMP/out"
}
run_test "capped, streams merged → each warning after its row" check_merged_order

# The grid on which a cap of 1 cuts (above), so this depends on the cap's value.
run_test "--max-scc-labels large enough → no warning" \
  expect_no_cap_warning --max-scc-labels 1000 --steps 1000,1000 --theta 1e9 "$FIXTURES/cap/cyclic.sppg"

for bad in 0 -1 x 1.5 99999999999; do
  run_test "--max-scc-labels $bad → exit 1" \
    expect_exit_and_output 1 "Invalid max-scc-labels" "$SOLVER" --max-scc-labels "$bad" "$FIXTURES/tiny.sppg"
done

# ── Memory limit (#230) ──

# A solve the memory cap cut: exit 0, one "memory limit" warning on stderr
# naming the file, no label-cap warning, nothing on stdout. 1 MiB is 256 of
# the 4 KB pool blocks of --no-grow-label-blocks, far fewer than
# B-n45-k6-54's exact ng-8 solve takes (18 MB in parallel bidir); with the
# default growing blocks (#250) it takes only about twice the cap, so these
# runs pin the 64-label blocks. The stress tests cap growing blocks too.
expect_memory_warning() {
  local file="$1" warnings
  shift
  "$SOLVER" --max-label-mib 1 --no-grow-label-blocks "$@" "$file" >"$TMP/out" 2>"$TMP/err" ||
    return 1
  warnings=$(grep -c "warning: the memory limit stopped the solve" "$TMP/err") || return 1
  [ "$warnings" -eq 1 ] &&
    grep -qF "$file: warning: the memory limit" "$TMP/err" &&
    grep -q "not exact" "$TMP/err" &&
    ! grep -q "label cap" "$TMP/err" &&
    ! grep -q "warning" "$TMP/out" &&
    grep -q "cost=" "$TMP/out"
}

for mode in --mono --no-parallel-bidir --parallel; do
  run_test "--max-label-mib 1 on $mode → memory limit warning, exit 0" \
    expect_memory_warning "$FIXTURES/spprclib/B-n45-k6-54.sppcc" --ng 8 "$mode"
done

run_test "--max-label-mib large enough → no warning" \
  expect_no_cap_warning --max-label-mib 100000 --ng 8 "$FIXTURES/spprclib/B-n45-k6-54.sppcc"

check_memory_matcher() {
  local out
  out=$("$SOLVER" --max-label-mib 1 --no-grow-label-blocks --ng 8 \
    "$FIXTURES/spprclib/B-n45-k6-54.sppcc" 2>&1) || return 1
  label_cap_hit "$out"
}
run_test "benchmark scripts' matcher knows a memory-limited solve" check_memory_matcher

for bad in 0 -1 x 1.5 99999999999; do
  run_test "--max-label-mib $bad → exit 1" \
    expect_exit_and_output 1 "Invalid max-label-mib" "$SOLVER" --max-label-mib "$bad" "$FIXTURES/tiny.sppg"
done

# ── Threads (#204) ──

# --stats names the executor and its thread count; every count solves the
# README's instance to the same optimum.
check_threads() {
  local want="$1" out
  shift
  out=$("$SOLVER" --stats --ng 8 "$@" "$FIXTURES/spprclib/B-n45-k6-54.sppcc" 2>&1) || return 1
  grep -q "bgspprc: executor=$want" <<<"$out" && grep -q "cost=-135225.000  paths=1" <<<"$out"
}
run_test "default → StdThread, optimal" check_threads "StdThread  threads=[0-9]*  bidir=parallel"
run_test "--threads 1 → Sequential, optimal" check_threads "Sequential  threads=1  bidir=sequential" --threads 1
run_test "--threads 2 → a pool of 2, optimal" check_threads "ThreadPool  threads=2  bidir=parallel" --threads 2
run_test "--threads 3 --mono → a pool of 3, optimal" check_threads "ThreadPool  threads=3  bidir=off" --threads 3 --mono
run_test "--threads 2 --no-parallel-bidir → optimal" \
  check_threads "ThreadPool  threads=2  bidir=sequential" --threads 2 --no-parallel-bidir

run_test "--threads 2 --no-parallel → exit 1" \
  expect_exit_and_output 1 "drop --no-parallel" "$SOLVER" --threads 2 --no-parallel "$FIXTURES/tiny.sppg"

for bad in 0 -1 x 1.5 99999999999; do
  run_test "--threads $bad → exit 1" \
    expect_exit_and_output 1 "Invalid threads" "$SOLVER" --threads "$bad" "$FIXTURES/tiny.sppg"
done

# ── Midpoint fraction (#209) ──

# A fixed midpoint either side of the middle, or the moving middle (0), solves
# the README's instance to the same optimum, parallel and sequential bidir alike.
for frac in 0.3 0.6 0; do
  run_test "--mid-frac $frac → optimal" \
    check_threads "ThreadPool  threads=2  bidir=parallel" --threads 2 --mid-frac "$frac"
  run_test "--mid-frac $frac --threads 1 → optimal" \
    check_threads "Sequential  threads=1  bidir=sequential" --threads 1 --mid-frac "$frac"
done

# The knob reaches the solve: sequential bidir at 0.6 labels more forward and
# fewer backward than at the moving middle.
nondom_fw_bw() {
  "$SOLVER" --stats --ng 8 --threads 1 "$@" "$FIXTURES/spprclib/B-n45-k6-54.sppcc" 2>&1 |
    grep -o -E 'n_non_dominated_(fw|bw)=[0-9]+' | cut -d= -f2 | tr '\n' ' '
}
check_mid_frac_moves_labels() {
  local fw0 bw0 fw1 bw1
  read -r fw0 bw0 <<<"$(nondom_fw_bw --mid-frac 0)"
  read -r fw1 bw1 <<<"$(nondom_fw_bw --mid-frac 0.6)"
  [ -n "$fw0" ] && [ -n "$fw1" ] && [ "$fw1" -gt "$fw0" ] && [ "$bw1" -lt "$bw0" ]
}
run_test "--mid-frac 0.6 → more fw labels, fewer bw" check_mid_frac_moves_labels

for bad in 1 -0.5 1.5 nan x 0.5x; do
  run_test "--mid-frac $bad → exit 1" \
    expect_exit_and_output 1 "Invalid mid-frac" "$SOLVER" --mid-frac "$bad" "$FIXTURES/tiny.sppg"
done
run_test "--mid-frac 0.6 with --mono → exit 1" \
  expect_exit_and_output 1 "drop --mono" "$SOLVER" --mono --mid-frac 0.6 "$FIXTURES/tiny.sppg"
# 0 is the old default, which --mono takes too (#219).
run_test "--mid-frac 0 --mono → optimal" \
  check_threads "ThreadPool  threads=2  bidir=off" --threads 2 --mono --mid-frac 0

# ── Balanced midpoint (#328) ──

# The same optimum on one thread, two and sequential bidir, from the same
# labels at the same midpoint.
check_balance_threads() {
  local ref="" args out
  for args in "--threads 1" "--threads 2" "--threads 2 --no-parallel-bidir"; do
    # shellcheck disable=SC2086  # several options in one string
    out=$("$SOLVER" --stats --ng 8 --balance-midpoint $args \
      "$FIXTURES/spprclib/B-n45-k6-54.sppcc" 2>/dev/null) || return 1
    grep -q "cost=-135225.000  paths=1" <<<"$out" || return 1
    out=$(grep -o -E '(midpoint|n_labels_created|n_dominance_checks|n_non_dominated)=[0-9.]+' <<<"$out")
    grep -q "midpoint=" <<<"$out" || return 1
    [[ -z $ref || $out == "$ref" ]] || return 1
    ref=$out
  done
}
run_test "--balance-midpoint → optimal, the same labels on any threads" check_balance_threads

# A pricing call whose forward labels explode under a fixed middle: 4.7M
# labels created there, 1.4M at the best fixed midpoint tried, 1.2M balanced.
check_balance_lopsided() {
  local out
  out=$("$SOLVER" --stats --threads 2 --balance-midpoint "$FIXTURES/midpoint/R209_25_snap436.graph" 2>/dev/null) ||
    return 1
  grep -q "cost=-725.778 " <<<"$out" && [[ $(stat_of n_labels_created <<<"$out") -lt 2000000 ]]
}
run_test "--balance-midpoint → no label explosion on R209_25" check_balance_lopsided

run_test "--balance-midpoint with --mono → exit 1" \
  expect_exit_and_output 1 "drop --mono" "$SOLVER" --mono --balance-midpoint "$FIXTURES/tiny.sppg"

# ── Joins across the midpoint (#357) ──

# The same optimum from fewer labels, one direction at a time and both at once.
# On by default (#347), but with an option it would leave without effect: not
# with --arrival-prune on two threads, where that does nothing itself.
check_cross_join() {
  local args f="$FIXTURES/spprclib/B-n45-k6-54.sppcc" off on unset other
  for args in "--threads 1" "--threads 2" "--threads 1 --mid-frac 0.6" "--threads 1 --max-paths 0"; do
    # shellcheck disable=SC2086  # several options in one string
    {
      off=$("$SOLVER" --stats --ng 8 $args --no-cross-join "$f" 2>/dev/null) || return 1
      on=$("$SOLVER" --stats --ng 8 $args --cross-join "$f" 2>/dev/null) || return 1
      unset=$("$SOLVER" --stats --ng 8 $args "$f" 2>/dev/null) || return 1
    }
    same_stat n_labels_created "$on" "$unset" || return 1
    grep -q "cost=-135225.000" <<<"$off" && grep -q "cost=-135225.000" <<<"$on" || return 1
    [[ $(stat_of n_labels_created <<<"$on") -lt $(stat_of n_labels_created <<<"$off") ]] || return 1
  done
  for other in --join-skip-extended --arrival-prune --join-dominance; do
    off=$("$SOLVER" --stats --ng 8 --threads 1 "$other" --no-cross-join "$f" 2>/dev/null) || return 1
    unset=$("$SOLVER" --stats --ng 8 --threads 1 "$other" "$f" 2>/dev/null) || return 1
    same_stat n_labels_created "$off" "$unset" || return 1
  done
  on=$("$SOLVER" --stats --ng 8 --threads 2 --cross-join "$f" 2>/dev/null) || return 1
  unset=$("$SOLVER" --stats --ng 8 --threads 2 --arrival-prune "$f" 2>/dev/null) || return 1
  same_stat n_labels_created "$on" "$unset"
}
run_test "--cross-join → the same optimum from fewer labels" check_cross_join
for other in --mono --join-dominance --balance-midpoint; do
  run_test "--cross-join with $other → exit 1" \
    expect_exit_and_output 1 "--cross-join joins across" "$SOLVER" --cross-join "$other" "$FIXTURES/tiny.sppg"
done

# The old bw stopping rule is gone (#224).
run_test "--bw-mid-offset → exit 1" \
  expect_exit_and_output 1 "Unknown option" "$SOLVER" --bw-mid-offset "$FIXTURES/tiny.sppg"

# ── Defaults (#219, #224): the library's, which the CLI passes on ──

# One sequential solve's stdout, deterministic but for the time: the result,
# the path and the --stats counts.
solve_out() {
  "$SOLVER" --stats --threads 1 "$@" 2>/dev/null | sed -E 's/ +[0-9.]+ms$//'
}
# Compare the solve of FILE with no flags but ARGS and the one with FLAGS too,
# both of which must print: compare_solves same|differs FILE "ARGS" FLAGS...
compare_solves() {
  local want="$1" file="$2" args="$3" a b
  shift 3
  # shellcheck disable=SC2086  # ARGS is a list of flags
  a=$(solve_out $args "$file") || return 1
  # shellcheck disable=SC2086
  b=$(solve_out $args "$@" "$file") || return 1
  [ -n "$a" ] && [ -n "$b" ] || return 1
  if [ "$want" = same ]; then [ "$a" = "$b" ]; else [ "$a" != "$b" ]; fi
}
check_same() { compare_solves same "$@"; }
check_differs() { compare_solves differs "$@"; }

# Every type takes the library's xi rule at xi = 100 (B-n45 and tiny.vrp tell
# it from --steps 10,1, B-n45 written as .sppg from --xi 25, and .graph's is
# checked with its --steps above),
# and every type's bidir the library's midpoint 0.5 (B-n45 and its .sppg
# tell it from --mid-frac 0.55; .graph takes the same make_solver_opts, and
# no fixture of it tells them apart). A single solve does not tell 0.5 from the moving
# middle (--mid-frac 0), which starts there.
B45="$FIXTURES/spprclib/B-n45-k6-54.sppcc"
B45G="$TMP/sppg/B-n45-k6-54.sppg"
mkdir -p "$TMP/sppg"
"$SOLVER" --write-sppg "$TMP/sppg" "$B45" >/dev/null 2>&1 || true
for f in "$B45" "$FIXTURES/tiny.vrp"; do
  run_test "${f##*/}: default = --xi 100 --mid-frac 0.5" \
    check_same "$f" "--ng 8" --xi 100 --mid-frac 0.5
  run_test "${f##*/}: --steps 10,1 ≠ default" check_differs "$f" "--ng 8" --steps 10,1
done
run_test "${B45G##*/}: default = --xi 100" check_same "$B45G" "--ng 8" --xi 100
run_test "${B45G##*/}: --xi 25 ≠ default" check_differs "$B45G" "--ng 8" --xi 25
for f in "$B45" "$B45G"; do
  run_test "${f##*/}: default = --mid-frac 0.5" check_same "$f" "--ng 8" --mid-frac 0.5
  run_test "${f##*/}: --mid-frac 0.55 ≠ default" check_differs "$f" "--ng 8" --mid-frac 0.55
done
# One step alone keeps the other at its old default; a step not above 0, or
# nan, counts as none.
run_test "--steps 10,0 = --steps 10,1" check_same "$B45" "--ng 8 --steps 10,1" --steps 10,0
for s in 0,0 -1,0 nan,nan; do
  run_test "--steps $s = default" check_same "$B45" "--ng 8" --steps "$s"
done

# The defaults find the cost the old ones do, on instances with a path: the
# CLI's up to v0.2.0 (--steps 10,1, the moving middle), the library's (the
# same at xi 25), and #219's (--xi 100 --mid-frac 0.55).
cost_of() {
  "$SOLVER" --threads 1 "$@" 2>/dev/null | grep -o -E 'cost=-[0-9.]+'
}
check_cost_unchanged() {
  local a old
  a=$(cost_of "$@") || return 1
  for old in "--steps 10,1 --mid-frac 0" "--xi 25 --mid-frac 0" "--xi 100 --mid-frac 0.55"; do
    # shellcheck disable=SC2086  # old is a list of flags
    [ "$a" = "$(cost_of $old "$@")" ] || return 1
  done
}
for f in B-n45-k6-54 B-n50-k8-40; do
  for ng in 0 8; do
    run_test "$f --ng $ng: cost as at the old defaults" \
      check_cost_unchanged --ng "$ng" "$FIXTURES/spprclib/$f.sppcc"
  done
done

# --fix and --eliminate (#264), each alone or both: act at the gap after the
# solve, then solve again; the second solve finds the first's best cost. A gap
# of -135000 is above B-n45's optimum, -135225, so the cut leaves the best path.
G45=(--ng 8 "$B45")
check_study() {  # the output in $1: the second solve agrees, no warning
  grep -q "gap=-135000  exact=yes" <<<"$1" || return 1
  grep -q "resolve: cost=-135225.000  paths=1 .*check=ok" <<<"$1" || return 1
  ! grep -q "warning" <<<"$1"
}
check_fix() {
  local out
  out=$("$SOLVER" --fix -135000 "$@" "${G45[@]}" 2>&1) || return 1
  check_study "$out" || return 1
  grep -q -E "fixed_buckets=[1-9][0-9]*/.*  jump_arcs=0 " <<<"$out" || return 1
  grep -q -E "  fix=[0-9.]+ms" <<<"$out" || return 1
  ! grep -q -E "elim=|eliminated_arcs=" <<<"$out"
}
run_test "--fix: fixes only, solves again to the same cost (#264)" check_fix
run_test "--fix --no-jump-arcs: the same, with no jump arcs either way (#264)" \
  check_fix --no-jump-arcs
eliminated() {  # bucket arcs the run eliminated
  "$SOLVER" "$@" "${G45[@]}" 2>&1 | sed -n 's/.*eliminated_arcs=\([0-9]*\)\/.*/\1/p'
}
check_eliminate() {
  local out
  out=$("$SOLVER" --eliminate -135000 "$@" "${G45[@]}" 2>&1) || return 1
  check_study "$out" || return 1
  grep -q -E "eliminated_arcs=[1-9][0-9]*/.*  jump_arcs=[1-9][0-9]* " <<<"$out" || return 1
  grep -q -E "  elim=[0-9.]+ms" <<<"$out" || return 1
  ! grep -q -E "fix=|fixed_buckets=" <<<"$out"
}
run_test "--eliminate: eliminates only, solves again to the same cost (#264)" check_eliminate
check_eliminate_label_based() {
  local out
  check_eliminate --eliminate-label-based || return 1
  out=$("$SOLVER" --eliminate -135000 --eliminate-label-based "${G45[@]}" 2>&1) || return 1
  grep -q "ms (label-based)" <<<"$out"
}
run_test "--eliminate-label-based: the same cost (#264)" check_eliminate_label_based
check_eliminate_no_jump_arcs() {
  local out with without
  out=$("$SOLVER" --eliminate -135000 --no-jump-arcs "${G45[@]}" 2>&1) || return 1
  check_study "$out" || return 1
  grep -q "  jump_arcs=0 " <<<"$out" || return 1
  # Elimination keeps the arcs the jump arcs would stand in for (#274).
  with=$(eliminated --eliminate -135000)
  without=$(eliminated --eliminate -135000 --no-jump-arcs)
  [ "$without" -gt 0 ] && [ "$without" -lt "$with" ]
}
run_test "--eliminate --no-jump-arcs: eliminates less, the same cost (#264)" \
  check_eliminate_no_jump_arcs
check_fix_eliminate() {
  local out
  out=$("$SOLVER" --fix -135000 --eliminate -135000 "$@" "${G45[@]}" 2>&1) || return 1
  check_study "$out" || return 1
  grep -q -E "  fix=[0-9.]+ms  elim=[0-9.]+ms" <<<"$out" || return 1
  grep -q -E "fixed_buckets=[1-9][0-9]*/" <<<"$out" || return 1
  grep -q -E "eliminated_arcs=[1-9][0-9]*/" <<<"$out"
}
run_test "--fix --eliminate: both, the same cost (#264)" check_fix_eliminate
run_test "--fix --eliminate --no-jump-arcs: both, the same cost (#264)" \
  check_fix_eliminate --no-jump-arcs
for step in --fix --eliminate; do
  run_test "$step --enumerate: every path below the gap (#264)" \
    expect_exit_and_output 0 "enumerate: paths=4  complete=yes" \
    "$SOLVER" "$step" 20 --theta 100 --enumerate --max-paths 0 "$FIXTURES/tiny.graph"
done
# A CSV column of the B-n45 row, by its header name.
csv_field() {
  awk -F, -v name="$1" '/^name,/ { for (i = 1; i <= NF; ++i) if ($i == name) c = i }
    /^B-n45-k6-54,/ { if (c) print $c; else print "no column" }' "$TMP/gap.csv"
}
check_study_csv() {  # $1: the columns that must be empty; the rest: options
  local empty=$1 name header row
  shift
  "$SOLVER" --csv "$@" "${G45[@]}" >"$TMP/gap.csv" 2>&1 || return 1
  header=$(grep "^name," "$TMP/gap.csv")
  row=$(grep "^B-n45-k6-54," "$TMP/gap.csv")
  [ "$(echo "$header" | tr ',' '\n' | wc -l)" = "$(echo "$row" | tr ',' '\n' | wc -l)" ] || return 1
  for name in solve_ms fix_ms gap_fixed_buckets gap_fixed_share gap_closed_fw_buckets \
    gap_closed_bw_buckets elim_ms gap_eliminated_arcs gap_eliminated_share \
    gap_bucket_arcs gap_jump_arcs gap_jump_share resolve_ms; do
    case " $empty " in
      *" $name "*) [ -z "$(csv_field "$name")" ] || return 1 ;;
      *) csv_field "$name" | grep -q -E "^[0-9.]+$" || return 1 ;;
    esac
  done
  [ "$(csv_field cost_check)" = ok ] && [ -z "$(csv_field enum_paths)" ]
}
run_test "--fix --csv: elimination's columns empty (#264)" \
  check_study_csv "elim_ms gap_eliminated_arcs gap_eliminated_share" --fix -135000
run_test "--eliminate --csv: fixing's columns empty (#264)" \
  check_study_csv \
  "fix_ms gap_fixed_buckets gap_fixed_share gap_closed_fw_buckets gap_closed_bw_buckets" \
  --eliminate -135000
run_test "--fix --eliminate --csv: every column (#264)" \
  check_study_csv "" --fix -135000 --eliminate -135000
run_test "no extra CSV columns without --fix or --eliminate (#264)" \
  expect_exit_and_output 0 "n_label_slots,solve_ms$" "$SOLVER" --ng 8 --csv "$B45"
# solve_ms (#280) times the solve alone, and ms the construction and the build
# too. On this fine grid the build takes over 10 ms and the construction under
# 0.1, so a solve_ms that holds the build is within 1 ms of ms.
check_solve_ms() {
  "$SOLVER" --ng 8 --csv --steps 0.2,1 "$B45" >"$TMP/gap.csv" 2>&1 || return 1
  awk -v solve="$(csv_field solve_ms)" -v all="$(csv_field ms)" \
    'BEGIN { exit !(solve ~ /^[0-9]+\.[0-9][0-9][0-9]$/ && solve > 0 && solve < all - 1) }'
}
run_test "--csv: solve_ms leaves out the build (#280)" check_solve_ms
run_test "--enumerate without --fix or --eliminate → exit 1" \
  expect_exit_and_output 1 "acts after --fix G or --eliminate G" "$SOLVER" --enumerate "$B45"
run_test "--eliminate-label-based without --eliminate → exit 1" \
  expect_exit_and_output 1 "how --eliminate G does" \
  "$SOLVER" --fix 1 --eliminate-label-based "$B45"
run_test "--fix and --eliminate at two gaps → exit 1" \
  expect_exit_and_output 1 "give both the same G" "$SOLVER" --fix 1 --eliminate 2 "$B45"
for step in --fix --eliminate; do
  run_test "$step --enumerate without --max-paths 0 → exit 1" \
    expect_exit_and_output 1 "give --max-paths 0" "$SOLVER" "$step" 1 --enumerate "$B45"
  run_test "$step at a heuristic stage → exit 1" \
    expect_exit_and_output 1 "drop --stage" "$SOLVER" "$step" 1 --stage heuristic1 "$B45"
  for g in nan inf x; do
    run_test "$step $g → exit 1" \
      expect_exit_and_output 1 "Invalid gap" "$SOLVER" "$step" "$g" "$B45"
  done
done

# ── Summary ──

echo ""
echo "Results: $PASS passed, $FAIL failed"
[ "$FAIL" -eq 0 ]
