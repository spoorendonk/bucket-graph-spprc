#!/usr/bin/env bash
# solver_output.sh — Read a bgspprc-solve run's output in the benchmark scripts.
# Source this file; do not execute directly.

# Usage: label_cap_hit "$output"   (the run's stdout and stderr, merged)
# True when the label cap or the memory limit (--max-label-mib, #230) cut the
# solve: it exits 0, but its cost and time are not those of an exact solve, so
# the scripts record it as CAPPED. Matches the warnings cli/main.cpp prints;
# tests/test_cli.sh holds them in step.
label_cap_hit() {
  [[ "$1" == *": warning: the label cap cut the solve"* ||
    "$1" == *": warning: the memory limit stopped the solve"* ]]
}

# Usage: solver_csv_fields "$output" NAME...
# The named columns of the first row `bgspprc-solve --csv` printed, joined by
# commas: empty for a column the solver does not have, nothing at all without
# a row. By name, so a binary from before a column still reads. The output may
# hold stderr's lines too: the row is the first line after the header with as
# many fields.
solver_csv_fields() {
  # $* below joins by IFS, and bash 3.2 (macOS) expands the here-string of an
  # `IFS=, read <<<"$(...)"` under read's own.
  local output="$1" IFS=' '
  shift
  awk -F, -v names="$*" '
    !cols && /^name,/ { cols = NF; for (i = 1; i <= NF; i++) at[$i] = i; next }
    cols && NF == cols {
      n = split(names, want, " ")
      for (i = 1; i <= n; i++) {
        printf "%s%s", (i > 1 ? "," : ""), (want[i] in at ? $(at[want[i]]) : "")
      }
      print ""
      exit
    }' <<<"$output"
}

# Says once, before the runs, that measure.py will record no peak memory on a
# Linux without GNU time, so a long run does not end without it unnoticed.
warn_without_gnu_time() {
  if [[ "$(uname -s)" == "Linux" && ! -x /usr/bin/time ]]; then
    echo "Warning: no /usr/bin/time, so peak_kib stays empty (install GNU time)" >&2
  fi
}
