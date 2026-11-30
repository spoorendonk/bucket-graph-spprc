#!/usr/bin/env bash
# solver_output.sh — Read a bgspprc-solve run's output in the benchmark scripts.
# Source this file; do not execute directly.

# Usage: label_cap_hit "$output"   (the run's stdout and stderr, merged)
# True when the label cap cut the solve: it exits 0, but its cost and time are
# not those of an exact solve, so the scripts record it as CAPPED. Matches the
# warning cli/main.cpp prints; tests/test_cli.sh holds the two in step.
label_cap_hit() {
  [[ "$1" == *": warning: the label cap cut the solve"* ]]
}
