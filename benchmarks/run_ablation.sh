#!/usr/bin/env bash
# run_ablation.sh — Master script for ablation studies.
#
# Runs all or selected ablation experiments and saves CSV results to
# benchmarks/ablation/results/.
#
# Usage:
#   ./benchmarks/run_ablation.sh [--timeout S] [--experiments N,N,...] [PATH...]
#
# Arguments:
#   --timeout S         Per-instance timeout in seconds (default: 120).
#   --experiments N,... Comma-separated list of experiment numbers to run
#                       (default: all, 1-10 but 3). Example: --experiments 1,4,5
#   PATH                Instance file or directory. Defaults to standard
#                       benchmark instances.
#
# Experiments:
#    1  Bucket step sensitivity (steps 5/10/15/20/30/50)
#    2  Bidirectional crossover point (mono vs bidir)
#    3  Retired (#297): it compared two identical runs, since only arc
#       elimination makes jump arcs; run_gap_study.py's elim jobs measure
#       them with and without
#    4  Label state scaling (ng-path sizes 0/4/8/12/16/24)
#    5  Stages, one solve each (heuristic1/heuristic2/exact)
#    6  Dominance tradeoffs (ng-path + mono/bidir cross)
#    7  Completion bound effectiveness (theta values)
#    8  Instance structure vs configuration (C/R/RC classes)
#    9  SIMD impact (with/without -march=native)
#   10  A+ refinement predictability (initial step sizes)
#
# Output:
#   benchmarks/ablation/results/NN_name.csv per experiment.
#
# Prerequisites:
#   cmake -B build && cmake --build build
#   benchmarks/fetch_instances.sh  (for default instances)
set -euo pipefail

SCRIPTDIR="$(cd "$(dirname "$0")" && pwd)"
ABLDIR="$SCRIPTDIR/ablation"
RESDIR="$ABLDIR/results"

TIMEOUT=120
EXPERIMENTS=""
PATHS=()

while [[ $# -gt 0 ]]; do
  case "$1" in
    --timeout)     TIMEOUT="$2"; shift 2 ;;
    --experiments) EXPERIMENTS="$2"; shift 2 ;;
    -h|--help)     sed -n '2,/^$/s/^# \{0,1\}//p' "${BASH_SOURCE[0]}"; exit 0 ;;
    *)             PATHS+=("$1"); shift ;;
  esac
done

# Once, before any experiment truncates its CSV: each would otherwise stop
# on a missing timeout only after its earlier results were emptied.
# shellcheck source=timeout_cmd.sh
source "$SCRIPTDIR/timeout_cmd.sh"
resolve_timeout_cmd

mkdir -p "$RESDIR"

# Build experiment list
ALL_EXPERIMENTS=(1 2 4 5 6 7 8 9 10)
if [[ -n "$EXPERIMENTS" ]]; then
  IFS=',' read -ra RUN_EXPERIMENTS <<< "$EXPERIMENTS"
else
  RUN_EXPERIMENTS=("${ALL_EXPERIMENTS[@]}")
fi

EXPERIMENT_SCRIPTS=(
  [1]="01_bucket_steps.sh"
  [2]="02_bidirectional.sh"
  [4]="04_label_state.sh"
  [5]="05_stage_progression.sh"
  [6]="06_dominance.sh"
  [7]="07_completion_bounds.sh"
  [8]="08_instance_structure.sh"
  [9]="09_simd.sh"
  [10]="10_refinement.sh"
)

EXPERIMENT_NAMES=(
  [1]="bucket_steps"
  [2]="bidirectional"
  [4]="label_state"
  [5]="stage_progression"
  [6]="dominance"
  [7]="completion_bounds"
  [8]="instance_structure"
  [9]="simd"
  [10]="refinement"
)

TOTAL=${#RUN_EXPERIMENTS[@]}
IDX=0
PASSED=0
FAILED=0

for exp in "${RUN_EXPERIMENTS[@]}"; do
  IDX=$((IDX + 1))
  if [[ -z "${EXPERIMENT_SCRIPTS[$exp]+set}" ]]; then
    if [[ "$exp" == 3 ]]; then
      echo "[$IDX/$TOTAL] Experiment 3 is retired (run_gap_study.py's elim jobs replace it, #265), skipping"
    else
      echo "[$IDX/$TOTAL] Experiment $exp: no such experiment, skipping"
    fi
    FAILED=$((FAILED + 1))
    continue
  fi
  script="${EXPERIMENT_SCRIPTS[$exp]}"
  name="${EXPERIMENT_NAMES[$exp]}"
  outfile="$RESDIR/$(printf '%02d' "$exp")_${name}.csv"

  if [[ ! -f "$ABLDIR/$script" ]]; then
    echo "[$IDX/$TOTAL] Experiment $exp: script $script not found, skipping"
    FAILED=$((FAILED + 1))
    continue
  fi

  echo "[$IDX/$TOTAL] Running experiment $exp: $name"

  # Build extra args: pass --timeout and any instance paths
  extra_args=(--timeout "$TIMEOUT")
  # ${A[@]+"${A[@]}"}: bash 3.2 (macOS) takes an empty "${A[@]}" as unbound
  # under set -u, and no PATH is the default.
  extra_args+=(${PATHS[@]+"${PATHS[@]}"})

  if bash "$ABLDIR/$script" "${extra_args[@]}" > "$outfile"; then
    rows=$(( $(wc -l < "$outfile") - 1 ))
    echo "  -> $outfile ($rows data rows)"
    PASSED=$((PASSED + 1))
  else
    echo "  -> FAILED (output in $outfile)"
    FAILED=$((FAILED + 1))
  fi
done

echo ""
echo "Ablation study complete: $PASSED passed, $FAILED failed out of $TOTAL experiments."
echo "Results in $RESDIR/"
