#!/usr/bin/env bash
# run_benchmarks.sh — Run bgspprc-solve on benchmark instances and produce CSV results.
#
# Runs bgspprc-solve --csv on instance files (.sppcc/.vrp/.graph), parses its
# row, and writes rows to benchmarks/bgspprc.csv (one row per instance+set+ng+mode
# combo, replaced on re-run).
#
# Usage:
#   ./benchmarks/run_benchmarks.sh [--ng K] [--mode M] [--timeout S] [PATH...]
#
# Arguments:
#   PATH           Instance file or directory of instances (.sppcc, .vrp,
#                  .graph, and the pricing .json a build with
#                  -DBGSPPRC_R1C_WORDS reads, not the .routes.json it writes).
#                  Default: benchmarks/instances/spprclib and
#                  benchmarks/instances/roberti.
#   --ng K         Pass --ng K to solver (ng-neighborhood size).
#   --mode M       Solver mode (default: para_bidir_vec). Two orthogonal axes:
#                    bidir axis: mono | bidir | para_bidir
#                    SIMD axis:  _base (SIMD off) | _vec (SIMD on)
#                  Data-parallelism is always on.
#
#                    mono_base        → bgspprc-solve-nosimd --mono
#                    mono_vec         → bgspprc-solve        --mono
#                    bidir_base       → bgspprc-solve-nosimd --no-parallel-bidir
#                    bidir_vec        → bgspprc-solve        --no-parallel-bidir
#                    para_bidir_base  → bgspprc-solve-nosimd (defaults)
#                    para_bidir_vec   → bgspprc-solve        (defaults)
#   --max-paths N  Pass --max-paths N to solver.
#   --threads N    Pass --threads N to solver (at most N threads), and record
#                  the rows under mode M-tN (e.g. para_bidir_vec-t2), apart
#                  from M's rows on every thread (default: one per CPU).
#   --theta T      Pass --theta T to solver, and record the rows under mode
#                  M-thetaT (M-tN-thetaT with --threads), in no timed table:
#                  compute_means.py rcspp-costs reads them.
#   --symmetric, --bucket-arcs, --file-step
#                  Pass the option to the solver, which takes it on a pricing
#                  .json only (#317, #288), and record the rows under the mode
#                  with -symmetric, -bucket-arcs, -file-step after the rest
#                  (#359, #292).
#   --first-resource time|capacity
#                  The resource a .graph file lists first (default: time), as
#                  the solver's option; give run_pathwyse.sh the same one.
#   --timeout S    Per-instance timeout in seconds (default: 120).
#
# Environment:
#   SOLVE          Path to SIMD-on solver    (default: ./build/bgspprc-solve).
#   SOLVE_NOSIMD   Path to SIMD-off solver   (default: ./build/bgspprc-solve-nosimd).
#   BGSPPRC_CSV    Output CSV (default: benchmarks/bgspprc.csv); the PathWyse
#                  1.1.0 rerun writes benchmarks/pathwyse-1.1.0/bgspprc.csv.
#   RUN_PREFIX     Command each solve runs under, word-split (default: none),
#                  e.g. RUN_PREFIX="xk lock --" to take a shared machine's
#                  lock per instance rather than for the whole run.
#
# Output:
#   benchmarks/bgspprc.csv — CSV with columns:
#     instance, set, ng, mode, cost, paths, time_s, timestamp, status,
#     solve_s, wall_s, peak_kib, first_resource
#   mode is M, or M-tN with --threads N, and -thetaT after it with --theta T,
#   then -symmetric, -bucket-arcs and -file-step with those options.
#   status is OK, TIMEOUT, ERROR(rc) (the solver exited with rc), UNPARSED
#   (it exited cleanly without a result row) or CAPPED (the label cap cut the
#   solve, so its result is not exact); cost, paths, time_s and solve_s are
#   empty unless it is OK. time_s is the solver's construction, build and solve
#   (its `ms`), solve_s the solve alone (its `solve_ms`, empty from a binary
#   without it). wall_s is the process's wall time and peak_kib its peak
#   resident memory (measure.py), whatever the status; peak_kib needs GNU time
#   as /usr/bin/time on Linux and is empty without it. first_resource is
#   --first-resource on a .graph row and empty on the others.
#   Existing rows for the same (instance, set, ng, mode) are replaced; other
#   rows preserved. A CSV from before a column gets it on the next run: status
#   is OK where a row has a cost and a time, else TIMEOUT, first_resource is
#   capacity on the sets ngK, which had it first then, and the others are
#   empty. A run on .graph files refuses a CSV with rows of the other order.
#   The CSV's name with .build.txt for .csv — the compiler and the compile and
#   link lines of the solver (build_record.py), a block per build that ran.
#   Published runs use the benchmark build (README.md, "Benchmark build").
#
# Parsed columns of bgspprc-solve --csv, by name: cost, n_paths, ms, solve_ms.
#
# The "set" column is inferred from the parent directory name.
# The "ng" column uses --ng K if given, else inferred from grandparent
# directory name matching ng[0-9]+ (e.g. rcspp/ng16/ → ng=16).
#
# Prerequisites:
#   bgspprc-solve must be built:
#     cmake -B build && cmake --build build
set -euo pipefail

# ── Usage ──
usage() {
  sed -n '2,/^$/s/^# \{0,1\}//p' "${BASH_SOURCE[0]}"
  exit "${1:-0}"
}

SCRIPTDIR="$(cd "$(dirname "$0")" && pwd)"
REPODIR="$(cd "$SCRIPTDIR/.." && pwd)"
SOLVE="${SOLVE:-$REPODIR/build/bgspprc-solve}"
SOLVE_NOSIMD="${SOLVE_NOSIMD:-$REPODIR/build/bgspprc-solve-nosimd}"
CSV="${BGSPPRC_CSV:-${SCRIPTDIR}/bgspprc.csv}"
read -r -a RUN_PREFIX_ARR <<<"${RUN_PREFIX:-}"

# ── Args ──
NG_FLAG=()
MAX_PATHS_FLAG=()
THREADS_FLAG=()
THREADS=""
THETA_FLAG=()
THETA=""
SYMMETRIC=""
BUCKET_ARCS=""
FILE_STEP=""
TIMEOUT=120
FIRST_RESOURCE="time"
MODE="para_bidir_vec"
PATHS=()

while [[ $# -gt 0 ]]; do
  case "$1" in
    --ng)        NG_FLAG=(--ng "$2"); shift 2 ;;
    --mode)      MODE="$2"; shift 2 ;;
    --max-paths) MAX_PATHS_FLAG=(--max-paths "$2"); shift 2 ;;
    --threads)   THREADS="$2"; THREADS_FLAG=(--threads "$2"); shift 2 ;;
    --theta)     THETA="$2"; THETA_FLAG=(--theta "$2"); shift 2 ;;
    --symmetric) SYMMETRIC=1; shift ;;
    --bucket-arcs) BUCKET_ARCS=1; shift ;;
    --file-step) FILE_STEP=1; shift ;;
    --first-resource) FIRST_RESOURCE="$2"; shift 2 ;;
    --timeout)   TIMEOUT="$2"; shift 2 ;;
    -h|--help)   usage ;;
    # Not a path to skip: the run would be of another configuration.
    -*)          echo "Unknown option: $1" >&2; exit 1 ;;
    *)           PATHS+=("$1"); shift ;;
  esac
done

# Map mode to (binary, flags). SIMD axis selects which binary; bidir axis
# selects the --mono / --no-parallel-bidir flag.
SOLVE_BIN="$SOLVE"
MODE_FLAGS=()
case "$MODE" in
  mono_base)       SOLVE_BIN="$SOLVE_NOSIMD"; MODE_FLAGS=(--mono) ;;
  mono_vec)        SOLVE_BIN="$SOLVE";        MODE_FLAGS=(--mono) ;;
  bidir_base)      SOLVE_BIN="$SOLVE_NOSIMD"; MODE_FLAGS=(--no-parallel-bidir) ;;
  bidir_vec)       SOLVE_BIN="$SOLVE";        MODE_FLAGS=(--no-parallel-bidir) ;;
  para_bidir_base) SOLVE_BIN="$SOLVE_NOSIMD"; MODE_FLAGS=() ;;
  para_bidir_vec)  SOLVE_BIN="$SOLVE";        MODE_FLAGS=() ;;
  *)
    echo "Invalid --mode: $MODE" >&2
    echo "Expected: mono_base | mono_vec | bidir_base | bidir_vec | para_bidir_base | para_bidir_vec" >&2
    exit 1
    ;;
esac

# The CSV's mode: M on every thread, M-tN under --threads N.
ROW_MODE="$MODE"
if [[ -n "$THREADS" ]]; then
  if [[ ! "$THREADS" =~ ^[1-9][0-9]*$ ]]; then
    echo "Invalid --threads: $THREADS (expected a positive integer)" >&2
    exit 1
  fi
  ROW_MODE="${MODE}-t${THREADS}"
fi
if [[ ${#THETA_FLAG[@]} -gt 0 ]]; then
  if [[ ! "$THETA" =~ ^-?[0-9]+(\.[0-9]+)?(e-?[0-9]+)?$ ]]; then
    echo "Invalid --theta: $THETA (expected a number such as 1e-3)" >&2
    exit 1
  fi
  ROW_MODE="${ROW_MODE}-theta${THETA}"
fi
# In this order whatever the order given, so one run is one mode.
PRICING_FLAG=()
if [[ -n "$SYMMETRIC" ]]; then
  PRICING_FLAG+=(--symmetric)
  ROW_MODE="${ROW_MODE}-symmetric"
fi
if [[ -n "$BUCKET_ARCS" ]]; then
  PRICING_FLAG+=(--bucket-arcs)
  ROW_MODE="${ROW_MODE}-bucket-arcs"
fi
if [[ -n "$FILE_STEP" ]]; then
  PRICING_FLAG+=(--file-step)
  ROW_MODE="${ROW_MODE}-file-step"
fi

if [[ ! -x "$SOLVE_BIN" ]]; then
  echo "Solver binary not found or not executable: $SOLVE_BIN" >&2
  echo "Build with: cmake --build build --target $(basename "$SOLVE_BIN")" >&2
  exit 1
fi

# shellcheck source=timeout_cmd.sh
source "$SCRIPTDIR/timeout_cmd.sh"
resolve_timeout_cmd
# shellcheck source=solver_output.sh
source "$SCRIPTDIR/solver_output.sh"
# shellcheck source=resource_order.sh
source "$SCRIPTDIR/resource_order.sh"
check_first_resource "$FIRST_RESOURCE"

# Default paths
if [[ ${#PATHS[@]} -eq 0 ]]; then
  PATHS=("$SCRIPTDIR/instances/spprclib" "$SCRIPTDIR/instances/roberti")
fi

# ── Collect instance files ──
collect_files() {
  local files=()
  for p in "$@"; do
    if [[ -f "$p" ]]; then
      files+=("$p")
    elif [[ -d "$p" ]]; then
      while IFS= read -r -d '' f; do
        files+=("$f")
      done < <(find "$p" -maxdepth 2 -type f \( -name '*.sppcc' -o -name '*.vrp' -o -name '*.graph' \
        -o \( -name '*.json' ! -name '*.routes.json' \) \) -print0 | sort -z)
    else
      echo "Warning: $p not found, skipping" >&2
    fi
  done
  printf '%s\n' ${files[@]+"${files[@]}"}
}

FILES=()
while IFS= read -r f; do
  [[ -n "$f" ]] && FILES+=("$f")
done < <(collect_files "${PATHS[@]}")

if [[ ${#FILES[@]} -eq 0 ]]; then
  echo "No instance files found." >&2
  exit 1
fi

# ── Ensure CSV header ──
# Before the status column (#157) a failed run was written like a timeout,
# with no cost and no time, so an old row without a time reads as a timeout.
LEGACY_HEADER="instance,set,ng,mode,cost,paths,time_s,timestamp"
# Before the solve-only time, the process wall time and the peak memory (#282).
STATUS_HEADER="$LEGACY_HEADER,status"
# Before the order of a .graph file's resources (#291).
MEASURED_HEADER="$STATUS_HEADER,solve_s,wall_s,peak_kib"
EXPECTED_HEADER="$MEASURED_HEADER,first_resource"
if [[ ! -f "$CSV" ]]; then
  mkdir -p "$(dirname "$CSV")"
  echo "$EXPECTED_HEADER" > "$CSV"
fi
if [[ "$(head -1 "$CSV")" == "$LEGACY_HEADER" ]]; then
  tmp="$(mktemp)"
  awk -F, -v header="$STATUS_HEADER" \
    'NR==1 {print header; next} NF==0 {next} {print $0 "," ($5 == "" || $7 == "" ? "TIMEOUT" : "OK")}' \
    "$CSV" > "$tmp"
  mv "$tmp" "$CSV"
  echo "Note: added the status column to $CSV (OK with a cost and a time, else TIMEOUT)" >&2
fi
case "$(head -1 "$CSV")" in
  "$EXPECTED_HEADER") ;;
  "$STATUS_HEADER")
    add_columns "$CSV" "$EXPECTED_HEADER" ",,,"
    echo "Note: added empty solve_s, wall_s and peak_kib to $CSV, and first_resource" >&2 ;;
  "$MEASURED_HEADER")
    add_columns "$CSV" "$EXPECTED_HEADER" ""
    echo "Note: added first_resource to $CSV" >&2 ;;
  *)
    echo "Error: $CSV has an outdated header." >&2
    echo "  expected: $EXPECTED_HEADER" >&2
    echo "  found:    $(head -1 "$CSV")" >&2
    echo "Remove the file and re-run to regenerate with the current schema." >&2
    exit 1 ;;
esac
refuse_other_order "$CSV" "$FIRST_RESOURCE" "${FILES[@]}"

# ── Infer set and ng from path ──
infer_set() {
  basename "$(dirname "$1")"
}

infer_ng() {
  # If --ng was passed, use that
  if [[ ${#NG_FLAG[@]} -gt 0 ]]; then
    echo "${NG_FLAG[1]}"
    return
  fi
  # Infer from parent or grandparent dir name matching ng[0-9]+
  local parent grandparent
  parent="$(basename "$(dirname "$1")")"
  grandparent="$(basename "$(dirname "$(dirname "$1")")")"
  if [[ "$parent" =~ ^ng([0-9]+)$ ]]; then
    echo "${BASH_REMATCH[1]}"
  elif [[ "$grandparent" =~ ^ng([0-9]+)$ ]]; then
    echo "${BASH_REMATCH[1]}"
  else
    echo ""
  fi
}

# ── Run ──
warn_without_gnu_time
# Any build may run here, the tests' -O2 one too: the record says which did.
python3 "$SCRIPTDIR/build_record.py" "${CSV%.csv}.build.txt" "$(dirname "$SOLVE_BIN")" \
  "$(basename "$SOLVE_BIN")" || true
MEASURED="$(mktemp)"
trap 'rm -f "$MEASURED"' EXIT
TIMESTAMP="$(date -u +%Y-%m-%dT%H:%M:%SZ)"
TOTAL=${#FILES[@]}
IDX=0

printf "%-30s  %8s  %5s  %8s  %s\n" "Instance" "Cost" "Paths" "Time(ms)" "Status"
printf '%.0s-' {1..75}; echo

for file in "${FILES[@]}"; do
  IDX=$((IDX + 1))
  stem="$(basename "$file")"
  stem="${stem%.*}"
  set_name="$(infer_set "$file")"
  ng_val="$(infer_ng "$file")"
  # Given to the solver even when it is the default: one from before the option
  # fails, and is not recorded with an order it did not run.
  order="" ORDER_FLAG=()
  if [[ "$file" == *.graph ]]; then
    order="$FIRST_RESOURCE"
    ORDER_FLAG=(--first-resource "$order")
  fi

  # Run solver with timeout. An empty array is spelled ${A[@]+"${A[@]}"}:
  # bash before 4.4 (macOS's 3.2) takes a bare "${A[@]}" of one as unbound
  # under `set -u`, which failed every solve.
  # measure.py goes inside RUN_PREFIX, so a wait for its lock is not timed,
  # and around the timeout, so a run it cuts off still has its peak memory.
  output=""
  status="OK"
  : > "$MEASURED"
  if output=$(${RUN_PREFIX_ARR[@]+"${RUN_PREFIX_ARR[@]}"} python3 "$SCRIPTDIR/measure.py" "$MEASURED" \
    "$TIMEOUT_CMD" "${TIMEOUT}s" "$SOLVE_BIN" \
    ${MODE_FLAGS[@]+"${MODE_FLAGS[@]}"} ${NG_FLAG[@]+"${NG_FLAG[@]}"} \
    ${MAX_PATHS_FLAG[@]+"${MAX_PATHS_FLAG[@]}"} ${THREADS_FLAG[@]+"${THREADS_FLAG[@]}"} \
    ${THETA_FLAG[@]+"${THETA_FLAG[@]}"} ${ORDER_FLAG[@]+"${ORDER_FLAG[@]}"} \
    ${PRICING_FLAG[@]+"${PRICING_FLAG[@]}"} \
    --csv "$file" 2>&1); then
    :
  else
    rc=$?
    if [[ $rc -eq 124 ]]; then
      status="TIMEOUT"
    else
      status="ERROR($rc)"
    fi
  fi

  cost="" paths="" time_ms="" solve_ms=""
  if [[ "$status" == "OK" ]]; then
    IFS=, read -r cost paths time_ms solve_ms \
      <<<"$(solver_csv_fields "$output" cost n_paths ms solve_ms)"
    # A clean exit without a cost and a time, empty output included, is no
    # result, never a timeout.
    if [[ ! "$cost" =~ ^[0-9.eE+-]+$ || ! "$time_ms" =~ ^[0-9.]+$ ]]; then
      status="UNPARSED"
      cost="" paths="" time_ms="" solve_ms=""
    fi
  fi
  # Nor is a solve the label cap cut a result: its cost can be too high, and
  # its time is not that of an exact solve.
  if [[ "$status" == "OK" ]] && label_cap_hit "$output"; then
    status="CAPPED"
    cost="" paths="" time_ms="" solve_ms=""
  fi

  # Seconds for the CSV, at the precision the solver printed.
  time_s="" solve_s=""
  if [[ -n "$time_ms" ]]; then
    time_s="$(awk -v ms="$time_ms" 'BEGIN{printf "%.4f", ms/1000}')"
  fi
  if [[ -n "$solve_ms" ]]; then
    solve_s="$(awk -v ms="$solve_ms" 'BEGIN{printf "%.6f", ms/1000}')"
  fi
  # Empty where measure.py never ran, as when RUN_PREFIX failed.
  wall_s="" peak_kib=""
  read -r wall_s peak_kib < "$MEASURED" || true

  # Progress output
  printf "%-30s  %8s  %5s  %8s  %s  [%d/%d]\n" \
    "$stem" "${cost:--}" "${paths:--}" "${time_ms:--}" "$status" "$IDX" "$TOTAL"

  # Deduplicate: remove existing rows for this instance+set+ng+mode
  if [[ -f "$CSV" ]]; then
    tmp="$(mktemp)"
    awk -F, -v inst="$stem" -v s="$set_name" -v n="$ng_val" -v m="$ROW_MODE" \
      'NR==1 || !($1==inst && $2==s && $3==n && $4==m)' "$CSV" > "$tmp"
    mv "$tmp" "$CSV"
  fi

  # Append result (even for failures, with empty fields and their status)
  echo "${stem},${set_name},${ng_val},${ROW_MODE},${cost},${paths},${time_s},${TIMESTAMP},${status},${solve_s},${wall_s},${peak_kib},${order}" >> "$CSV"
done

echo
echo "Results written to $CSV"
