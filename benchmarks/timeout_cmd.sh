#!/usr/bin/env bash
# timeout_cmd.sh — Find a timeout(1) for the benchmark scripts.
# Source this file; do not execute directly.
#
# Each solve runs under `timeout DURATIONs`, whose exit status 124 the scripts
# read as TIMEOUT. GNU coreutils has it, and so does a recent macOS
# (/usr/bin/timeout, FreeBSD's, same usage and status); an older macOS has
# none, and Homebrew's coreutils installs GNU's as `gtimeout`. Without either,
# every solve would exit 127 and be logged as an ERROR, which reads as a
# missing solver, so stop before the first one.

# Sets TIMEOUT_CMD to `timeout`, else `gtimeout`, or exits 1 naming the fix.
# Read by the scripts that source this, which shellcheck cannot see from here.
# shellcheck disable=SC2034
resolve_timeout_cmd() {
  if command -v timeout >/dev/null 2>&1; then
    TIMEOUT_CMD=timeout
  elif command -v gtimeout >/dev/null 2>&1; then
    TIMEOUT_CMD=gtimeout
  else
    echo "Error: neither timeout nor gtimeout is on PATH; every solve runs under one." >&2
    echo "On macOS: brew install coreutils (it installs gtimeout)" >&2
    exit 1
  fi
}
