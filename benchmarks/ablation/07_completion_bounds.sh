#!/usr/bin/env bash
# 07_completion_bounds.sh — Completion bound effectiveness ablation.
#
# Measures the impact of completion bounds by comparing solver performance
# with different theta (pricing threshold) values. Tighter theta values
# allow more aggressive arc elimination via completion bounds.
#
# Usage:
#   ./benchmarks/ablation/07_completion_bounds.sh [--timeout S] [PATH...]
#
# Output:
#   CSV to stdout: instance,set,theta,cost,paths,time_ms,fw_ms,bw_ms,concat_ms,n_fixed_buckets,n_eliminated_arcs,status
set -euo pipefail

SCRIPTDIR="$(cd "$(dirname "$0")" && pwd)"
# shellcheck source=common.sh
source "$SCRIPTDIR/common.sh"

TIMEOUT="${DEFAULT_TIMEOUT}"
PATHS=()
# Theta values from loose to tight
THETAS=("0" "-0.001" "-0.01" "-0.1" "-1" "-10")

while [[ $# -gt 0 ]]; do
  case "$1" in
    --timeout) TIMEOUT="$2"; shift 2 ;;
    -h|--help) sed -n '2,/^$/s/^# \{0,1\}//p' "${BASH_SOURCE[0]}"; exit 0 ;;
    *)         PATHS+=("$1"); shift ;;
  esac
done

check_solver

if [[ ${#PATHS[@]} -eq 0 ]]; then
  while IFS= read -r p; do PATHS+=("$p"); done < <(default_instance_paths)
fi

FILES=()
while IFS= read -r f; do
  [[ -n "$f" ]] && FILES+=("$f")
done < <(collect_files "${PATHS[@]}")

if [[ ${#FILES[@]} -eq 0 ]]; then
  echo "No instance files found." >&2
  exit 1
fi

echo "instance,set,theta,cost,paths,time_ms,fw_ms,bw_ms,concat_ms,n_fixed_buckets,n_eliminated_arcs,status"

for file in "${FILES[@]}"; do
  stem="$(instance_stem "$file")"
  iset="$(instance_set "$file")"

  for theta in "${THETAS[@]}"; do
    run_solver "$TIMEOUT" --theta "$theta" --stage exact -- "$file"
    parse_cost_time "$OUT" "$STATUS"
    parse_paths "$OUT"
    parse_timing "$OUT"
    parse_stats "$OUT"
    echo "${stem},${iset},${theta},${COST},${PATHS_COUNT},${TIME_MS},${FW_MS},${BW_MS},${CONCAT_MS},${N_FIXED_BUCKETS},${N_ELIMINATED_ARCS},${STATUS}"
  done
done
