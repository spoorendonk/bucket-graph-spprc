# Benchmarks

Benchmark suite for bgspprc: runs solver on standard SPPRC/CVRP/RCSPP instance sets,
verifies optimal costs, and compares runtimes against published results.

## Directory structure

```
benchmarks/
├── instances/             from rcspp-dataset (fetch_instances.sh)
│   ├── spprclib/          45 SPPRC instances (.sppcc)
│   │   ├── optimal.csv            reference costs (elementary)
│   │   ├── optimal-ng{8,16,24}.csv  reference costs with ng neighborhoods
│   │   ├── solutions/             a path per reference cost, <instance>.{elementary,ng<k>}.sol
│   │   └── *.sppcc               instance files
│   ├── roberti/           31 CVRP pricing instances (.vrp)
│   │   ├── optimal.csv            reference costs (elementary)
│   │   ├── optimal-ng{8,16,24}.csv  reference costs with ng neighborhoods
│   │   ├── solutions/
│   │   └── *.vrp
│   ├── rcspp/             56 Solomon RCSPP instances (.graph)
│   │   ├── ng8/           *.graph, optimal.csv, optimal-ng8.csv, solutions/
│   │   ├── ng16/          *.graph, optimal.csv, optimal-ng16.csv, solutions/
│   │   └── ng24/          *.graph, optimal.csv, optimal-ng24.csv, solutions/
│   └── prize_collecting/  96 prize-collecting RCESPP instances (fetch_prize_collecting.sh)
│       ├── PC_results.csv         the record's optima and tours
│       ├── pathwyse/              instance files, PathWyse's text format
│       └── sppg/                  each converted to .sppg
├── bgspprc.csv            unified bgspprc results (all sets, all ng values)
├── pathwyse.csv           unified Pathwyse 0.2.0 results (run_pathwyse.sh --pathwyse 0.2.0)
├── pathwyse-1.1.0/        PathWyse 1.1.0 rerun: bgspprc.csv + pathwyse.csv (written by the
│                          rerun below; the runs of #254 and, for bgspprc.csv, #378 are committed)
├── prize-collecting/      the prize-collecting run's merged rows, {main,long}/ARM.csv (#341)
├── pull_algo_runtimes.csv reference runtimes from Petersen & Spoorendonk 2025 (arXiv:2511.01397)
├── fetch_instances.sh     download all instance sets
├── fetch_prize_collecting.sh  download the prize-collecting record by its DOI, convert it
├── pathwyse_to_sppg.py    convert PathWyse text instances to .sppg; walk tours through them
├── prize_collecting_optima.csv  prize-collecting optima bgspprc proved beyond PC_results.csv
├── run_benchmarks.sh      run solver, produce bgspprc.csv
├── run_pathwyse.sh        run Pathwyse 1.1.0 (or 0.2.0), produce its pathwyse.csv
├── compute_means.py       results tables — joins the source CSVs in-memory (--rows, --check, --write)
├── merge_repetitions.py   merge a solver's repeated runs into one CSV of medians
├── run_comparison.py      the next published comparison, job by job (#254): drives the scripts above
├── run_pricing_comparison.py  the same for VRPSolver's pricing files (#278), kept outside the repository
├── run_prize_collecting.py  the timed run on the prize-collecting family (#341), PathWyse 1.1.0 beside it
├── run_mode_ablation.py   the ablation of labelling direction and SIMD (#378)
├── mode-ablation/         its merged rows, bgspprc.csv (run of 2026-12-30, #378)
├── symmetric/             medians.csv, symmetric mode against two directions (#388, below)
├── vrpsolver/             groups.csv, the results page's groups of VRPSolver's files
├── group_pricing.py       writes it from run_pricing_comparison.py's private rows
├── run_gap_study.py       the fixing and elimination studies at the root gap (#265, #279)
├── gap-study/             its merged rows, STUDY/ARM.csv and STUDY/gap0/ARM.csv, STUDY elim (#265) or fix (#279) (run of 2026-12-29, #378)
├── convert_to_pathwyse.py convert .sppcc/.vrp/.graph to Pathwyse format
├── compare_mono_bidir.sh  compare mono vs bidir mode
├── measure.py             run a command, record its wall time and peak memory (run_*.sh use it)
├── solver_output.sh       sourced by the scripts that run the solver: spots a capped solve, reads
│                          its CSV row
├── check_optimal.sh       verify results against reference optima
└── check_consistency.py   verify all 6 modes (bidir × SIMD) agree on cost
```

## Instance sources

The first three sets, their reference optima and a path for each (`.sol`
files, but for the values the dataset's `docs/paths.md` names) come from
[rcspp-dataset](https://github.com/spoorendonk/rcspp-dataset), at the tag
`fetch_instances.sh` pins (`REF`). The script records it in
`instances/.rcspp-dataset-ref` and downloads again when it differs. New
reference values go to the dataset, not into a copy here:
`gen_optimal_ng.py` reports where the consensus of `bgspprc.csv` differs from
its tables.

A reference value is the cost of the cheapest path that visits at least one
customer, whatever its sign. bgspprc at its default theta returns only paths
below 0 and reports cost 0 with no path, which the checks (`check_optimal.sh`,
`gen_optimal_ng.py`, `run_comparison.py`) take as agreeing with a value of 0 or
more: most rcspp values are 0.000, and roberti's F-n72-k4_a is 0.005 at ng 24.

| Set | Format | Content |
|-----|--------|---------|
| spprclib | `.sppcc` | SPPRC instances; elementary and ng optima |
| roberti | `.vrp` | Roberti CVRP pricing instances (capacity only); elementary and ng optima, on rounded distances |
| rcspp | `.graph` | Solomon RCSPP instances, one directory per ng size; elementary and ng optima |
| prize_collecting | PathWyse text → `.sppg` | Prize-collecting RCESPP instances of Basso, Minoli and Salani, from their own record ([below](#prize-collecting-instances)); elementary optima |

### Prize-collecting instances

The fourth set is not in rcspp-dataset. It comes from its own record, which
has its own DOI and licence, so nothing of it is committed here; cite it:

> Basso, Minoli and Salani, *Prize Collecting instances for the Resource
> Constrained Elementary Shortest Path Problem*, Zenodo, version 1.0,
> [doi:10.5281/zenodo.22097942](https://doi.org/10.5281/zenodo.22097942),
> CC BY 4.0.

It holds 96 instances on Loggi graphs, 50 or 100 nodes each, with no positive
arc cost, two capacities and a node limit, and time windows besides in
the `tw1` half. `PC_results.csv` gives the optimum and a tour of the 83 that
PathWyse solved within 10 minutes. `fetch_prize_collecting.sh` resolves the
DOI, checks each file's md5 against the record, unpacks it under
`instances/prize_collecting/` and converts it to `.sppg`:

```bash
benchmarks/fetch_prize_collecting.sh                    # PC_MAIN=binding by default
PC_MAIN=cap benchmarks/fetch_prize_collecting.sh        # converts again for another main resource
python3 benchmarks/pathwyse_to_sppg.py check \
  --results benchmarks/instances/prize_collecting/PC_results.csv \
  benchmarks/instances/prize_collecting/pathwyse        # every published tour reprices
```

`pathwyse_to_sppg.py` reads PathWyse's text format from its
[documentation](https://idea.idsia.ch/pathwyse/documentation/INSTANCE/) and
the files alone; its docstring has the reading rules (an undirected edge gives
two arcs, the origin is copied as the sink, `NODELIM` counts both ends, `CAP`
is taken on the arc into a node, `TW` waits). It refuses what the format allows
and the record does not use rather than guess at it. `check` walks every
published tour through the converted data under each choice of main resource:
all 83 are elementary and feasible, and cost their `objective` exactly.

The main resource is a choice the format does not make: `--main cap` takes the
first capacity, `nodelim` the node limit, `both` the two as two main resources,
capacity first, and the rest are side resources. `binding` takes the two as
well and puts first the one that allows fewer nodes on a path, judged by the
capacity over the mean demand: a bidirectional solve splits main resource 0
at its midpoint, and halving a capacity that does not bind leaves each
direction labelling nearly every feasible path. On this family that puts the
node limit first on the 24 `c40-nl8` instances and the capacity first on the
rest. The family's default, `PC_MAIN`'s, is `binding` since #334, `both`
before it (the converter's own stays `cap`). With `--ng 8 --dynamic-ng`, a
30 s cap per instance and no timing, `both` proved 78 of the 96 elementary
(31 `tw0`, one of them an instance whose optimum `PC_results.csv` lacks, and
47 `tw1`), `cap` 74 (28, 46) and `nodelim` 65 (27, 38). `both` proved every
instance `cap` did; `nodelim` alone proved two `c40-nl8-tw0` ones and none at
node limit 18 (#319). `binding` proved 80 (33, 47): every instance `both`
proved in a run under the same load, which counted 78 again, and the two
`c40-nl8-tw0` ones only `nodelim` had proved. Its last exact round was the
faster on all 22 instances it reorders that both runs proved (#334).

The instances need ng sets of more than 31 entries, so they run on the
two-word ng set build, `bgspprc-solve-ng2` (`-DBGSPPRC_NG_WORDS=2`), with
growing ng sets:

```bash
./build/bgspprc-solve-ng2 --ng 8 --dynamic-ng \
  benchmarks/instances/prize_collecting/sppg/Loggi-n401-k23.vrp-n50-c25-nl8-tw0.sppg
```

The ctest `pc_smoke_fixture` solves a small synthetic instance in the format
(`tests/fixtures/pathwyse/synthetic-pc-8`, not from the record) under each
choice; `pc_smoke_record` solves four of the record's at their `PC_results.csv`
objective, and is skipped without the record.

`prize_collecting_optima.csv` holds the optima bgspprc proved where
`PC_results.csv` has none, each with the commit and command that proved it:
an elementary best path from `--dynamic-ng` whose last solve was exact.
`pathwyse_s` is PathWyse 1.1.0's time (`PWBucket`, two threads) where it proves
the same cost: from the committed rows, or, for the two times above 600 s, from
solves of 2026-12-31 with a limit of 3000 s, beside other work. It is empty where
PathWyse did not finish.

## Quick start

```bash
# 1. Fetch instances (once)
./benchmarks/fetch_instances.sh

# 2. Build
cmake -B build
cmake --build build

# 3. Run all benchmarks across the 6-mode cross-product (bidir × SIMD), into a
#    CSV of their own (the committed one has another resource order on rcspp)
BGSPPRC_CSV=$PWD/rerun.csv ./benchmarks/regen_all_modes.sh

# 4. Verify
./benchmarks/check_optimal.sh --csv rerun.csv
```

### Benchmark build

Timings to publish from #283 on use the benchmark build, opt-in so that a
plain build, the tests and the gate stay at `-O2`. The CSVs committed before
it are not from it: bgspprc was at `-O2 -march=native` there, and PathWyse had
its own flags, without `-march=native`.

```bash
cmake -B build-bench -DBGSPPRC_BENCHMARK_BUILD=ON
cmake --build build-bench --target bgspprc-solve bgspprc-solve-nosimd
export SOLVE=$PWD/build-bench/bgspprc-solve SOLVE_NOSIMD=$PWD/build-bench/bgspprc-solve-nosimd
```

It compiles and links with `-O3 -march=native -DNDEBUG` and link-time
optimization, and configure fails where the compiler lacks one of them.
`run_pathwyse.sh` builds PathWyse 1.1.0 with the same flags and the same
compiler (the one in `$SOLVE`'s build directory, unless `CXX` is set), and
fails if link-time optimization is missing. The set was fixed before any
timing ([#283](https://github.com/spoorendonk/bucket-graph-spprc/issues/283)).
What still differs: PathWyse adds `-w -pthread -fno-semantic-interposition`,
is C++20 to bgspprc's C++23, and puts its code in a shared library (so
`-fPIC`), where bgspprc is one translation unit;
it computes on integer costs, bgspprc in floating point; and bgspprc's
`_vec` modes have explicit SIMD code, which `-march=native` gives its width,
while its `_base` modes and PathWyse have what the compiler vectorizes.

Both scripts write the compiler's version and the compile and link lines
beside their CSV (`bgspprc.csv` → `bgspprc.build.txt`, `build_record.py`), a
dated block per build that wrote rows, ending in `benchmark flags: yes` or
what the build lacks, or only `build not recorded` where the binary is not in
a CMake build directory with `compile_commands.json` (configure a stock
PathWyse with `-DCMAKE_EXPORT_COMPILE_COMMANDS=ON`). The lines are those the
build directory is configured with now, not read from the binary: after
configuring, build again and see it succeed before a timed run, or the record
describes a binary that was never made. `run_benchmarks.sh` runs any build,
and says on stderr when it is not the benchmark build.

## Scripts

| Script | Description | Input | Output |
|--------|-------------|-------|--------|
| `fetch_instances.sh` | Download all instance sets, their optima and optimal paths, from rcspp-dataset at a pinned ref | — | `instances/`, or `$INSTANCES_DIR` |
| `fetch_prize_collecting.sh` | Download the prize-collecting record by its DOI, check its md5s, convert it ([below](#prize-collecting-instances)) | `PC_MAIN` (`cap`, `nodelim`, `both`, `binding`) | `instances/prize_collecting/`, or `$INSTANCES_DIR/prize_collecting/` |
| `pathwyse_to_sppg.py` | `convert`: PathWyse text instances to `.sppg` (`--main cap\|nodelim\|both\|binding`); `check`: walk a results file's tours through the converted instances | PathWyse text files; `PC_results.csv` | `<name>.sppg`; pass/fail per tour |
| `run_benchmarks.sh` | Run solver on instances, deduplicate results | Instance files/dirs, `--ng K`, `--mode M`, `--threads N` (rows under mode `M-tN`), `--theta T` (rows under `M-thetaT`), `--first-resource R` ([below](#the-first-resource-of-graph-files)), `--timeout S` | `bgspprc.csv` |
| `check_optimal.sh` | Verify costs against reference optima | `bgspprc.csv`, `optimal*.csv` | Pass/fail table |
| `check_consistency.py` | Cross-mode sanity check: all 6 modes (bidir × SIMD) must agree on cost within tolerance | `bgspprc.csv`, `--eps EPS` | Summary + exit 1 on mismatch |
| `run_pathwyse.sh` | Run Pathwyse 1.1.0 (default) or 0.2.0, write rows to its CSV | Instance files/dirs, `--pathwyse V`, `--algo A`, `--parallel P`, `--ng K`, `--elementary`, `--first-resource R`, `--timeout S`, `--build patched\|flags\|released` (1.1.0) | `pathwyse-1.1.0/pathwyse.csv` (`pathwyse-elementary.csv` with `--elementary`) or `pathwyse.csv` |
| `compute_means.py` | Print the results tables (`overview`, the README's; `pathwyse11-summary`; `pathwyse11`; `symmetric`; `vrpsolver`; `pathwyse11-profile`; `rcspp`; `rcspp-costs`, the untimed cost check; the prize-collecting run's `prize-collecting --pc DIR/results`; the elimination and fixing studies' `gap-elim` and `gap-fix`; `mode-ablation`, labelling direction and SIMD; and the superseded `summary`, `pathwyse`, `modes`), or `--check` or `--write` the pages that show them and their claims; joins the CSVs in-memory (no intermediate CSV). `--rows` dumps the per-row joins; `--shift S` sets the shift (default 0.01 s, as on the pages; the elimination and fixing tables' and the ablation's stay at that) | `bgspprc.csv`, `pathwyse.csv`, `pull_algo_runtimes.csv`, `pathwyse-1.1.0/{bgspprc,pathwyse}.csv`, `gap-study/`, `mode-ablation/bgspprc.csv`, `prize-collecting/`, `symmetric/medians.csv`, `vrpsolver/groups.csv` | markdown tables (stdout) |
| `merge_repetitions.py` | Merge one solver's repetitions, a CSV each, into one: the median of each time, a row solved if most of its repetitions are | `--warmup CSV`, `--out CSV`, the repetitions' CSVs | a CSV with the same columns |
| `run_comparison.py` | The comparison with PathWyse 1.1.0 that replaces the committed one, its checks and side runs ([below](#the-repeated-run)) | `--out DIR`, a job, `status` or `report` | CSVs, builds and logs under `DIR` |
| `run_pricing_comparison.py` | The timed run on VRPSolver's pricing files (#278): checks, validation of every route, 20 blocks of five arms ([below](#the-pricing-run)) | `--data PKG`, `--out DIR`, a job, `status` or `report` | CSVs, builds and logs under `DIR`, files named by id |
| `run_prize_collecting.py` | The timed run on the prize-collecting family (#341), both solvers to a proven elementary optimum ([below](#the-prize-collecting-run)) | `--out DIR`, a job, `status` or `report` | CSVs, builds and logs under `DIR` |
| `run_mode_ablation.py` | The ablation of labelling direction and SIMD (#378), six arms at ng 8 and 24 ([below](#the-direction-and-simd-run)) | `--out DIR`, a job, `status` or `report` | CSVs, builds and logs under `DIR` |
| `convert_to_pathwyse.py` | Convert instances to Pathwyse format (`--wide-costs` for 1.1.0's int64 costs, `--first-resource R` for `.graph`); `--write-ng DIR --ng K` writes a `.graph` file's ng sets for 1.1.0 instead | `.sppcc`/`.vrp`/`.graph` files | `instances/pathwyse/` or `instances/pathwyse-1.1.0/` |
| `compare_mono_bidir.sh` | Side-by-side mono vs bidir comparison | Instance files/dirs | Terminal table |
| `root_bounds.py` | The rcspp instances' root gaps for the fixing and elimination study: UB from `solomon_optima.csv`, LB recovered from each instance's duals | `instances/rcspp/ng{8,24}`, `solomon_optima.csv` | `root_bounds.csv`, a gap summary (stderr) |

## How to reproduce

### Full benchmark run

```bash
# spprclib + roberti + rcspp at ng=8,24 across all 6 modes.
# regen_all_modes.sh wraps the nested loop below and is the recommended entry point.
# Both refuse to add rcspp rows to the committed bgspprc.csv, which has them with
# capacity first (below): give them a CSV of their own.
export BGSPPRC_CSV=$PWD/rerun.csv
./benchmarks/regen_all_modes.sh

# Expanded form, for reference:
for mode in mono_base mono_vec bidir_base bidir_vec para_bidir_base para_bidir_vec; do
  for ng in 8 24; do
    ./benchmarks/run_benchmarks.sh --mode $mode --ng $ng --timeout 120 benchmarks/instances/spprclib
    ./benchmarks/run_benchmarks.sh --mode $mode --ng $ng --timeout 120 benchmarks/instances/roberti
    ./benchmarks/run_benchmarks.sh --mode $mode --ng $ng --timeout 120 benchmarks/instances/rcspp/ng$ng
  done
done
```

Solver modes cross a bidir axis (`mono` / `bidir` / `para_bidir`) with a SIMD
axis (`_base` = SIMD disabled build, `_vec` = SIMD enabled); the default mode is
`para_bidir_vec`:

| `--mode`            | binary                  | bgspprc-solve flags                        |
|---------------------|-------------------------|--------------------------------------------|
| `mono_base`         | `bgspprc-solve-nosimd`  | `--mono`                                   |
| `mono_vec`          | `bgspprc-solve`         | `--mono`                                   |
| `bidir_base`        | `bgspprc-solve-nosimd`  | `--no-parallel-bidir` (sequential fw/bw)   |
| `bidir_vec`         | `bgspprc-solve`         | `--no-parallel-bidir`                      |
| `para_bidir_base`   | `bgspprc-solve-nosimd`  | default (bidir + parallel + parallel_bidir)|
| `para_bidir_vec`    | `bgspprc-solve`         | default                                    |

### The first resource of `.graph` files

A `.graph` file has two resources, time and capacity, and ranks neither. The
first is the one a bidirectional search splits on, so it changes the times, not
the costs. Since [#291](https://github.com/spoorendonk/bucket-graph-spprc/issues/291)
it is time for both solvers; before, and so in the rcspp rows of the committed
`bgspprc.csv` (not `pathwyse-1.1.0/bgspprc.csv`), it was capacity.

`--first-resource time|capacity` on `run_benchmarks.sh` and `run_pathwyse.sh`
chooses it (`bgspprc-solve` and `convert_to_pathwyse.py` have the same option):
give both the same one. Each row records it, in the column `first_resource`. A
run on `.graph` files stops before its first solve when the CSV has rows of the
other order, and `compute_means.py` refuses to compare rows of two.
`run_pathwyse.sh` also checks the order of each converted file it runs: give
two orders run at once a `PATHWYSE_CONVERTED_DIR` each.

### Verification

```bash
./benchmarks/check_optimal.sh
# PASS = cost ≤ optimal + 0.001
# FAIL = cost too high or no result (timeout, failed run, capped solve)
# SKIP = no reference optimal available

./benchmarks/check_consistency.py
# Groups rows by (instance, set, ng) and asserts that every mode in the
# 6-mode cross-product (bidir axis × SIMD axis) that solved the group reports
# the same cost; only rows with status OK count as solved. A mismatch
# indicates a correctness bug in one of the modes.
# Exit code 0 = all consistent, 1 = mismatch found.
```

### Paper comparison (rcspp only)

```bash
python3 benchmarks/compute_means.py rcspp
# Pure in-memory join over pathwyse-1.1.0/bgspprc.csv (mode=para_bidir_vec, rcspp
# sets) and pull_algo_runtimes.csv (all_s column, all optimizations enabled).
# Does NOT rerun the solver: --bg11 CSV reads another run's rows.
#
# Timeouts on either side are marked "TL" and substituted with 120s (the timeout
# budget) in the shifted geometric mean — a conservative bound since actual time
# is ≥ 120s for TL rows. Add --rows to dump the per-row join as CSV.
```

### Pathwyse comparison

`run_pathwyse.sh --pathwyse 0.2.0` runs Pathwyse 0.2.0 and appends rows to `pathwyse.csv`;
`compute_means.py pathwyse` joins it with `bgspprc.csv` in-memory and prints the
table (plus a bgspprc-vs-Pathwyse cost-agreement tally to stderr).

```bash
# Step 1: run Pathwyse on spprclib + roberti at ng 8/24
for ng in 8 24; do
  ./benchmarks/run_pathwyse.sh --pathwyse 0.2.0 --ng $ng --timeout 120 --append --skip-build \
    benchmarks/instances/spprclib benchmarks/instances/roberti
done

# Step 2: print the comparison table (inner-join on instance,ng; sppcc+vrp only)
python3 benchmarks/compute_means.py pathwyse        # add --rows for per-row costs
```

The [Results](https://spoorendonk.dk/bucket-graph-spprc/results.html) page
gives the cost agreement and why rcspp is left out.

#### Pathwyse patches for parity comparison

`run_pathwyse.sh` clones upstream Pathwyse and builds it as-is. For the LP
*cost* (not just runtime) to be an apples-to-apples comparison against
bgspprc's pure-ng relaxation, two upstream-Pathwyse changes are needed.
Patches for both are checked in under `benchmarks/patches/`:

| Patch | What it fixes | Where |
|---|---|---|
| `pathwyse-skip-terminals-in-buildng.patch` | `PWDefault::buildNG` ranks all outgoing-arc neighbors by reduced cost; on `.sppcc`/`.vrp` the sink return-arc can land in the top k-1 and burn an ng-slot on a terminal vertex (operationally inert). With it, Pathwyse's ng-set construction matches bgspprc's `compute_ng_neighbors` on `.sppcc`/`.vrp`. | `PW_default.cpp::buildNG` |
| `pathwyse-pure-ng.patch` | `PWDefault` hardcodes 2-cycle elimination (`v→u→v` forbidden) at extension and at bidirectional join. The Baldacci/Sadykov ng-relaxation does not include this — it's an extra tightening Pathwyse layers on top. With it removed, both solvers compute the same pure-ng LP. | `PW_default.cpp::extend`, `LM_default.cpp::isJoinFeasible` |

bgspprc itself does **not** include 2-cycle elimination — it implements the
paper's pure-ng relaxation. The patches make Pathwyse match.

`run_pathwyse.sh --pathwyse 0.2.0` applies both patches automatically as part of the
build step. The script clones upstream Pathwyse, checks out the
[0.2.0 release](https://github.com/idea-idsia/pathwyse/releases/tag/0.2.0), applies
both patches in `benchmarks/patches/`, and builds. No manual step needed:

```bash
./benchmarks/run_pathwyse.sh --pathwyse 0.2.0 --ng 8 ...   # patches applied during build
```

`--pathwyse 1.0`, the name this release went by here before, still works as a
deprecated alias for 0.2.0 and says so on stderr.

Bumping `PATHWYSE_REV` in `run_pathwyse.sh` to a newer upstream commit
requires regenerating the patches' line numbers (or re-running
`patch --merge` and committing the resolved hunks).

Without the patches, Pathwyse's relaxation is strictly tighter than
bgspprc's (pure ng + extra 2-cycle elimination). On instances where
2-cycle exploitation lowers the LP, bgspprc reports a *more negative*
reduced cost than unpatched Pathwyse; the values are equal where 2-cycles
don't help. With both patches, every spprclib and roberti row where both
solvers complete tags as `bg_leq` (cost agreement within tolerance) in the
`compute_means.py pathwyse` cost tally (`--rows` for the per-row tags). The
tolerance widens to `100/cost_scale` on
`.vrp` (cost_scale=1000 → 0.1) to absorb int32 round-trip wobble — the
underlying LP optima still match exactly modulo that scaling.

### PathWyse 1.1.0 comparison

`run_pathwyse.sh` builds the [1.1.0 release](https://github.com/idea-idsia/pathwyse/releases/tag/1.1.0)
(commit `15a7468`) by default, with the flags of the
[benchmark build](#benchmark-build) and one patch that only adds a timer
(below). Its search is unpatched: 1.1.0 makes both parity changes settings
rather than code.

| 0.2.0 patch | 1.1.0 setting |
|---|---|
| `pathwyse-pure-ng.patch` | `algo/two_cycle_elimination = 0` |
| `pathwyse-skip-terminals-in-buildng.patch` | `algo/default/ng/set_path`: PathWyse reads the ng sets from an n×n 0/1 CSV (row i = N(i)), written by `bgspprc-solve --write-ng DIR --ng K` (`.graph`: `convert_to_pathwyse.py --write-ng`, below), so both solvers use bgspprc's own sets, not two constructions that agree |

The rest follows the release's suggested settings for cyclic networks
(`docs/documentation/SUGGESTED_SETTINGS.md`: bidirectional search, bucket
join, `min_res_consumption` buckets) with DSSR off, so PathWyse stops at the
pure-ng relaxation bgspprc computes. 1.1.0 keeps costs in int64, so instances
are converted with `--wide-costs` (`.vrp` cost_scale 10⁶ instead of 10³) into
`instances/pathwyse-1.1.0/`. Both PathWyse algorithms run, each sequentially
(`--parallel 0`, the forward and backward searches in turn) and with the two
searches concurrent (`--parallel 1`); results go to `pathwyse-1.1.0/`.

```bash
# bgspprc, one thread line each: bidir_vec ↔ parallel 0, para_bidir_vec ↔ parallel 1
for mode in bidir_vec para_bidir_vec; do for ng in 8 24; do
  BGSPPRC_CSV=benchmarks/pathwyse-1.1.0/bgspprc.csv benchmarks/run_benchmarks.sh \
    --mode $mode --ng $ng benchmarks/instances/spprclib benchmarks/instances/roberti \
    benchmarks/instances/rcspp/ng$ng
done; done
# the equal-threads line (t2): para_bidir_vec on two threads ↔ parallel 1
for ng in 8 24; do
  BGSPPRC_CSV=benchmarks/pathwyse-1.1.0/bgspprc.csv benchmarks/run_benchmarks.sh \
    --mode para_bidir_vec --threads 2 --ng $ng \
    benchmarks/instances/spprclib benchmarks/instances/roberti benchmarks/instances/rcspp/ng$ng
done
# PathWyse 1.1.0: both algorithms, both parallel settings
for algo in PWDefault PWBucket; do for par in 0 1; do for ng in 8 24; do
  benchmarks/run_pathwyse.sh --algo $algo --parallel $par --ng $ng --skip-build \
    benchmarks/instances/spprclib benchmarks/instances/roberti benchmarks/instances/rcspp/ng$ng
done; done; done
python3 benchmarks/compute_means.py pathwyse11   # add --rows for per-row costs
```

`--elementary` (1.1.0 only) turns DSSR on (`algo/default/dssr = standard`)
over the ng relaxation of `--ng K`, so PathWyse ends on an elementary path and
an `OK` row is an elementary optimum, a reference value rather than a
comparison (#307). Its rows go to `pathwyse-1.1.0/pathwyse-elementary.csv`,
with the columns of `pathwyse.csv`; `ng` there is the relaxation DSSR starts
from, and `compute_means.py` reads none of them. The committed file is the
run of 2026-12-16 and 17 behind rcspp-dataset's elementary tables of the 168 rcspp
files (#307), its ng 8 and 24 rows: `PWBucket`, `--parallel 1`, each file under a 4 GB memory cap,
at 60 s, then at 600 s on the files that ran out of time, and at 5400 s on the
two 600 s did not prove, R204 and R208 at ng 24 (#311), so every row is `OK`.

On a shared machine, `RUN_PREFIX="xk lock --"` on either script takes the
machine lock per instance; each `run_pathwyse.sh` writes its settings and ng
sets into a run directory of its own, so concurrent invocations do not
collide, and writes the ng sets afresh with this checkout's `bgspprc-solve`.

A `.graph` file (rcspp, since
[#284](https://github.com/spoorendonk/bucket-graph-spprc/issues/284)) has ng
sets of its own, of the size on its `p` line, which `bgspprc-solve` uses at that
`--ng`; six of the 56 instances have none, and there it takes the cheapest
arcs. `convert_to_pathwyse.py --write-ng` writes the same sets for PathWyse,
with each vertex added to its own row: the files leave it out, and PathWyse
forgets a visit to a vertex that is not in its own set, a weaker relaxation
than bgspprc's. Run `rcspp/ngK` at `--ng K`; the tables take no other row of it.

The comparison expects equal costs, not just bgspprc ≤ PathWyse:
`compute_means.py pathwyse11` tallies `eq`/`ne` per algorithm on stderr.
Where no path costs less than 0, bgspprc returns none (cost 0, 0 paths) and
PathWyse its cheapest; any PathWyse cost that is not negative agrees then
(F-n72-k4_a at ng 8, and some of rcspp). The optimum is 0 but for rounding on
nearly all of rcspp, so equal costs there show little either: to compare
two costs, run `bgspprc-solve` with `--theta 1e-3`.
The table's `threads` column states each solver's threads per line: bgspprc's
default pool takes every CPU it may run on, 30 of the machine's 32 in the
committed run, and PathWyse's `parallel = 1` runs its two searches on two.

The two solvers' `time_s` cover different work. bgspprc's covers building the
solver (bucket graph included) and solving, after the instance and its ng sets
are read; PathWyse 1.1.0 prints only its `<algo> Time`, the search loop after
its own setup (which reads the ng sets).

`patches/pathwyse-1.1.0-setup-solve-time.patch`, which `run_pathwyse.sh`
applies, makes PathWyse print the matching time beside its own, as
`Setup and solve time`: from the instance in memory to the end of the solve,
setup and preprocessing included, less the read of the ng-set file. It goes to
the column `setup_solve_s`, which the tables read where the CSV has it, as the
committed one does. A PathWyse built without the patch (`--build flags` or
`released`) leaves the column empty.

The committed `pathwyse-1.1.0/` CSVs are two runs. `pathwyse.csv` is of
2026-12-24/25 on Linux 7.0.0-48
([#254](https://github.com/spoorendonk/bucket-graph-spprc/issues/254)) and was
not run again; `bgspprc.csv` is of 2026-12-29 on 7.0.0-56, at 7acaf7d
([#378](https://github.com/spoorendonk/bucket-graph-spprc/issues/378)). Both: spprclib, roberti and rcspp at ng 8 and 24, the `par` and
`t2` lines (PathWyse `--parallel 1` only), 120 s, medians of three repetitions,
GCC 15.2 with the benchmark flags for both solvers, on the AMD Ryzen 9 3950X.
The 0.2.0 comparison stays reproducible with `pathwyse.csv` and
`compute_means.py summary`.

#### The repeated run

`run_comparison.py` made those CSVs: the benchmark builds, a warm-up and three
repetitions, the two-thread arms pinned to two cores, and the side runs (builds compared, costs on rcspp,
and `rcspp-capacity`: 24 rcspp rows, fixed before any timing, with capacity
first instead of time, which `report` prints apart from the tables).
It is cut into jobs of under an hour; `status` lists them in order:

```bash
python3 benchmarks/run_comparison.py --out DIR status
xk lock -- python3 benchmarks/run_comparison.py --out DIR build
xk lock -- python3 benchmarks/run_comparison.py --out DIR checks   # fetches the instances again
xk lock -- python3 benchmarks/run_comparison.py --out DIR patch    # and so on down the list
python3 benchmarks/run_comparison.py --out DIR report
```

A job exits 0 when it is complete and 3 when it stopped at its 45 minutes: give
the same command again, and it goes on from the CSVs under `DIR`. Anything else
is an error it names. It wants a checkout with no uncommitted changes that
stays at the commit it built, an idle machine, and systemd for the memory limit
(`--memory none` goes without). `--cpus` names the two cores (default 4,5) and
refuses two threads of one. `smoke` tries all of it on 11 rows.

#### The pricing run

`run_pricing_comparison.py` runs the same machinery on VRPSolver's pricing
files ([#278](https://github.com/spoorendonk/bucket-graph-spprc/issues/278)),
which are not public: `--data PKG` names the package as shared, outside every
repository, and the script holds no file name, only rules. Its logs, its output
and its errors name a file by its id in `DIR/files.json`. The jobs are `build`,
`checks` (with `--digests`, the files' `shasum -a 256`), `validate-arcs`,
`validate-grid`, `validate-sym-grid` (every route through the package's
checker; any failure stops the plan) and `block-01` to `block-20`, which stop
at 15 h (`--over-stop` goes on); `--help` has the rest. A validation whose call
never reached the solver, as when `systemd-run` cannot connect, is tried again a
few times and then stops with an error that names the launch, with no verdict
recorded: give the same command again.

| Arm | Threads | Options |
|-----|---------|---------|
| `par` | all | |
| `t1` | one, pinned | `--threads 1` |
| `par-grid` | all | `--bucket-arcs --file-step` |
| `t1-grid` | one, pinned | `--threads 1 --bucket-arcs --file-step` |
| `t1-sym-grid` | one, pinned | `--threads 1 --symmetric --bucket-arcs --file-step` |
| `t1-arcs` | one, pinned | `--threads 1 --bucket-arcs` |

VRPSolver's reference times come from symmetric labelling, one direction joined
with its own mirror, so `t1-sym-grid` is the arm to set against them
([#359](https://github.com/spoorendonk/bucket-graph-spprc/issues/359)). Its
cost is checked against the reference; a difference from `t1-grid` is only
reported, since the two are different relaxations when the file's step does not
divide the capacity (`dev/formats.md`). Its group table is on
[the results page](../docs/results.md#vrpsolvers-pricing-problems), from
`vrpsolver/groups.csv` (`t1-sym-grid` of 2026-12-31 at 48fc4c4), which
`group_pricing.py` writes: the rows per file stay
private.

`t1-arcs` is not in the blocks. It has VRPSolver's arcs at our own bucket width,
so that `t1` over it is what fewer arcs save, without the change of grid that
`t1-grid` brings
([#385](https://github.com/spoorendonk/bucket-graph-spprc/issues/385)). Its jobs
need `build` and `checks` but none of the validations above: `validate-t1-arcs`
(its best cost is the reference), `arcs-01` to `arcs-03`, which stop at 1.5 h,
and `report-arcs`. They time `t1` again on every 10th file, so that a run whose
`t1` rows are from another day shows the drift between the two.

#### The symmetric run

`symmetric/medians.csv` has symmetric mode on one thread (`sym-t1`) and two
directions on one and two threads (`bidir-t1`, `bidir-t2`) on spprclib and
roberti at ng 8 and 24: seconds, peak MiB and labels created, medians of three
repetitions after a warm-up, arms back to back, 120 s a solve. The run is of
2026-12-31 at 48fc4c4
([#390](https://github.com/spoorendonk/bucket-graph-spprc/issues/390)), on the
AMD Ryzen 9 3950X with the benchmark build. `--symmetric` puts a file in
symmetric form before the timer starts; the best costs are the same on all 147
solves of the table. The labels are of untimed solves. An arm is

```bash
bgspprc-solve --ng K --mode bidir_vec --threads 1 --symmetric FILE   # sym-t1
bgspprc-solve --ng K --mode bidir_vec --threads 1 FILE               # bidir-t1
bgspprc-solve --ng K --mode para_bidir_vec --threads 2 FILE          # bidir-t2
```

#### The prize-collecting run

`run_prize_collecting.py` runs both solvers on the
[prize-collecting family](#prize-collecting-instances)
([#341](https://github.com/spoorendonk/bucket-graph-spprc/issues/341)). It is
not the comparison above: there both solve the same ng relaxation, here both
solve the elementary problem to a proof, each by its own method, so its rows
and tables are its own.

| Arm | Solver | Threads |
|-----|--------|---------|
| `t2` | bgspprc on two-word ng sets, `--ng 8 --dynamic-ng --dynamic-ng-cutoff --threads 2` | two, pinned |
| `par` | the same without `--threads` | all |
| `PWBucket` | PathWyse 1.1.0 on the record's files as published, DSSR, both directions at once | two, pinned |
| `sym-t1` | bgspprc as `t2`, with `--symmetric --threads 1`, on the 48 instances without time windows | one, pinned |

`PWBucket` takes the record's own `pathwyse.set` with four lines changed: no
time limit of its own (`timeout` decides, for both solvers), no data
collection, no solution file, and `algo/default/join/type = bucket_node`, which
PathWyse's `SUGGESTED_SETTINGS.md` gives for `PWBucket`, in place of
`ordered`: a rough comparison of the two joins is on
[#340](https://github.com/spoorendonk/bucket-graph-spprc/issues/340).

```bash
benchmarks/fetch_prize_collecting.sh
python3 benchmarks/run_prize_collecting.py --out DIR status
xk lock -- python3 benchmarks/run_prize_collecting.py --out DIR build
xk lock -- python3 benchmarks/run_prize_collecting.py --out DIR checks
xk lock -- python3 benchmarks/run_prize_collecting.py --out DIR warmup   # then main, then long
python3 benchmarks/run_prize_collecting.py --out DIR report
```

`sym-t1` is a run of its own, without `long`: give every job `--symmetric` and another `DIR`. An
instance with time windows is not solved, as its routes cannot be reversed.

`warmup` solves all 96 once at 120 s. `main` then runs three repetitions of
the rows it proved, for their median, and one more run of the others, which is
their result. `long` gives `t2` and `PWBucket` 600 s, once, on what each did
not prove in `main`: counts of proven instances, in no mean. The jobs stop and
resume as those of the repeated run do (a `long` job, whose last solve may start
at 45 min, ends within 56), and `warmup` and `main` together stop
at 8 h (`--over-8h` goes on). `smoke` solves the eight 50-node and eight
100-node instances of one graph at 30 s, untimed, and `report --smoke` prints
the tables on them. `report` exits 1 when a proven cost differs from
`PC_results.csv`, `prize_collecting_optima.csv` or another arm's, or a claimed
optimum's path does not have its cost or repetitions disagree, and lists the
optima that neither file has. Its rows are described
[below](#prize-collecting-rows).

The committed `prize-collecting/` is `DIR/results/` of three runs. `sym-t1` is of
2026-12-31 at 48fc4c4
([#393](https://github.com/spoorendonk/bucket-graph-spprc/issues/393)), pinned to
one core on 7.0.0-56. The other rows are older: bgspprc's
are of 2026-12-29 at 7acaf7d
([#378](https://github.com/spoorendonk/bucket-graph-spprc/issues/378)) on
two-word ng sets, PathWyse 1.1.0's, with the timer patch, of 2026-12-26/27 and
not run again. Both were built with GCC 15.2 and the benchmark flags, on the AMD
Ryzen 9 3950X at nice 10, `par` on 30 threads, `t2` and `PWBucket` pinned to two
cores. PathWyse's `warmup` and `main` ran on Linux 7.0.0-48, before a kernel update, and
everything else on 7.0.0-56; `long` gives counts only. `compute_means.py
prize-collecting --pc benchmarks/prize-collecting` prints its tables, which the
results page shows, and checks its costs.

#### The direction and SIMD run

`run_mode_ablation.py` runs the same machinery on six arms, three labelling
directions each with SIMD (`_vec`, `bgspprc-solve`) and without (`_base`,
`bgspprc-solve-nosimd`), on spprclib, roberti and rcspp at ng 8 and 24
([#378](https://github.com/spoorendonk/bucket-graph-spprc/issues/378)):

| Arm | Threads | Options |
|-----|---------|---------|
| `mono` | one, pinned | `--mono --threads 1` |
| `bidir` | one, pinned | `--no-parallel-bidir --threads 1` |
| `para_bidir` | all | |

`--no-parallel-bidir` alone labels the two directions in turn but keeps the
thread pool for the rest, so rows of `run_benchmarks.sh` without `--threads 1`
are another configuration. The jobs are `build`, `checks` and one per set and
ng, such as `roberti-ng24`; they stop at 13 h (`--over` goes on). A solve killed
at the memory limit or stopped at the label cap counts as unsolved. After each job every cost is compared
with the other arms' and the reference tables', and `report --against DIR2`
sets `para_bidir_vec` against the `par` rows of a `run_comparison.py` run.

The committed `mode-ablation/bgspprc.csv` is `DIR/results/modes/bgspprc.csv` of
2026-12-30 at 7acaf7d: GCC 15.2 and the benchmark flags, on the AMD Ryzen 9
3950X with Linux 7.0.0-56, at nice 10, the one-thread arms pinned to CPU 4 and
`para_bidir` on 30 threads. Its one-thread modes end in `-t1`. `compute_means.py
mode-ablation` prints its tables, which the results page shows.

### Fixing and elimination at the root gap (rcspp)

The rcspp instances are the root pricing problems of a Solomon VRPTW ng-route
column generation, taken at convergence, where branch-cut-and-price fixes
buckets and eliminates arcs at the gap θ = UB − LB (BG2021 eq. 16, z* = 0;
[#264](https://github.com/spoorendonk/bucket-graph-spprc/issues/264)).
`root_bounds.py` writes that gap per instance and ng to `root_bounds.csv`:

```bash
python3 benchmarks/root_bounds.py
# instance,ng,ub,lb,gap,gap_pct,theta
#   ub: the optimum in solomon_optima.csv, CVRPLIB's 56 100-customer VRPTW
#       optima (https://galgos.inf.puc-rio.br/cvrplib/en/vrptw/instances;
#       Solomon 1987, doi:10.1287/opre.35.2.254), distances truncated to one
#       decimal.
#   lb: the root LP value, the sum of the customers' duals, recovered from the
#       instance's reduced costs and arc times (no coordinates needed); every
#       arc is checked against them, and LB <= UB.
#   theta: 10 * gap, in the instances' cost units: what --fix and --eliminate
#       take.
```

| ng | instances | min | median | max | zero gap |
|---|---:|---:|---:|---:|---:|
| 8 | 56 | 0.00 | 1.36 | 7.46 | 16 |
| 24 | 52 | 0.00 | 1.11 | 4.15 | 17 |

(gap as % of UB; at ng 24, C204, R204 and RC204 were captured before
convergence and R208 timed out in every mode, so they are left out.)

`bgspprc-solve` studies the two steps apart: after the solve, `--fix G` fixes
buckets at G or `--eliminate G` eliminates bucket arcs at G, and it solves
again at the same costs. It reports the counts and shares fixed and eliminated,
the jump arcs added, the times, and `check=ok` when both solves find the same
best cost. A step not asked for does not run; with both, at the same G, it
fixes, then eliminates, then solves again once. The instances' optimum is a
reduced cost of 0, which the default theta (−1e-6) leaves out, so give
`--theta 1e-3` for both solves to return it:

```bash
R101=benchmarks/instances/rcspp/ng8/R101.graph
./build/bgspprc-solve --fix 65.5 --theta 1e-3 $R101
#   fixed_buckets=96/1200 (8.0%)  closed_fw=41  closed_bw=55  jump_arcs=0 (0.0%)
#   resolve: cost=0.000  paths=1 ... check=ok
./build/bgspprc-solve --eliminate 65.5 --theta 1e-3 $R101
#   eliminated_arcs=60198/72181 (83.4%)  jump_arcs=264 (0.4%)
#   resolve: cost=0.000  paths=1 ... check=ok
./build/bgspprc-solve --eliminate 65.5 --no-jump-arcs --theta 1e-3 $R101
#   eliminated_arcs=59934/72181 (83.0%)  jump_arcs=0 (0.0%)
#   resolve: cost=0.000  paths=1 ... check=ok
```

- **Shares**: fixed buckets of all buckets; eliminated arcs and jump arcs both
  of the bucket arcs before the elimination, so their difference is what the
  second solve's graph lost.
- **Jump arcs** come from elimination alone: a bucket is closed to labels only
  once every later bucket of its vertex (backward: every earlier one) is fixed
  too (#273), so there is none to jump to. `--no-jump-arcs` therefore changes
  nothing for `--fix` alone. With `--eliminate` it changes the elimination,
  which keeps the arcs the jump arcs would stand in for (#274), and so the
  second solve; the first solve never has jump arcs.
- **Times**: a solve that pruned below G proves nothing at G, so the solver
  labels again at G first (#116), as it does here at `--theta 1e-3`. That time
  is in the step's own, `fix` or `elim`, and with both in `fix`, the first
  (label-based elimination may then label once more, in `elim`).

`--csv` adds the study's columns to each row, those of a step that did not run
empty; `--eliminate-label-based` eliminates from the labels instead of the
completion bounds, and `--enumerate` (with `--max-paths 0`) lists the paths
below the gap.

`run_gap_study.py` runs the two studies on run_comparison.py's machinery:
[#279](https://github.com/spoorendonk/bucket-graph-spprc/issues/279)'s
fixing (`fix-ngK`) and
[#265](https://github.com/spoorendonk/bucket-graph-spprc/issues/265)'s
elimination, bound-based and label-based, with and without jump arcs
(`elim-ngK`), each at G = 1, 1/2 and 1/4 of every row's θ, on every thread
and on two (elimination on two at 1× only), with `--theta 1e-3`. A row of θ 0
runs at 1× only. The CLI runs
once per row (θ differs per row), measured as run_benchmarks.sh measures it,
and its whole `--csv` row is kept; the protocol is #254's (a warm-up and three
repetitions, 120 s, a 45 min job guard, a resume), and each study stops at
its planned hours until `--over`. `report` merges the repetitions, with the
medians of `fix_ms`, `elim_ms` and `resolve_ms`, into `DIR/results/` and
checks every run: an exact first solve, `cost_check=ok`, no rebuilt grid.
It then prints each study's tables, which `compute_means.py gap-fix --gap DIR`
and `gap-elim --gap DIR` print too (#298): per ng, gap, threads and arm, the
first solve's, the step's and the second solve's times (geometric mean,
shifted by 0.01 s and not) and their ratios, the shares of buckets fixed and
closed or of arcs eliminated and jump arcs added (median and range, overall
and per Solomon class), peak memory, and the rows whose second solve's cost
differs.

```bash
python3 benchmarks/run_gap_study.py --out DIR status
xk lock -- python3 benchmarks/run_gap_study.py --out DIR build
xk lock -- python3 benchmarks/run_gap_study.py --out DIR smoke   # untimed, every arm
xk lock -- python3 benchmarks/run_gap_study.py --out DIR checks
xk lock -- python3 benchmarks/run_gap_study.py --out DIR fix-ng8   # then elim-ng8, fix-ng24, ...
python3 benchmarks/run_gap_study.py --out DIR report   # θ = 0 rows apart, in results/STUDY/gap0/
```

The committed `gap-study/elim/` and `gap-study/fix/` are `DIR/results/elim/` and
`DIR/results/fix/` of the run of 2026-12-29
([#378](https://github.com/spoorendonk/bucket-graph-spprc/issues/378); the
studies are [#265](https://github.com/spoorendonk/bucket-graph-spprc/issues/265)
and [#279](https://github.com/spoorendonk/bucket-graph-spprc/issues/279)): bgspprc
at 7acaf7d with the benchmark flags, on the AMD Ryzen 9 3950X, `par` on 30
threads and `t2` pinned to two cores, medians of three repetitions. `report`
found every run of it, the warm-up included, exact and at equal costs; a merged
row keeps the verdict of one run. `compute_means.py gap-elim` and `gap-fix` print
the tables, which the results page shows, and `--gap DIR` those of another run. A
row has the columns of [`bgspprc.csv`](#bgspprccsv) and those of `--csv` with
`--eliminate` or `--fix`; `mode` is the arm: threads, for elimination its kind
and jump arcs, and the gap as a share of θ.

## Results

The tables, their setup and the metric are on the docs site's
[Results](https://spoorendonk.dk/bucket-graph-spprc/results.html) page
(`docs/results.md`), with the README's summary. `compute_means.py` prints
each from the committed CSVs, and `compute_means.py --check README.md
docs/results.md`, which ctest runs as `results_tables`, fails where a page
shows a table or claim other than the one it generates. The claims are the
ranges against PathWyse (time and peak memory), pull labelling and two
directions, and 30 threads against two, each between inline
`<!-- compute_means: NAME -->` … `<!-- compute_means: end -->` marks on one
line.
After a run that changes a CSV, `compute_means.py --write README.md
docs/results.md` rewrites every marked table and claim.

G-n262-k25-316 (spprclib) has no finite optimum in the ng relaxation when
`--ng K` ranks neighbours by reduced cost, the default and what these runs use
(#345: two customers of zero demand form a cycle of negative cost).
The tables leave it out at every ng where no solver solved it, with a footnote
that the script prints under the table; the CSVs and `--rows` keep it.

## CSV columns

### `bgspprc.csv`

| Column | Description |
|--------|-------------|
| `instance` | Instance name (filename without extension) |
| `set` | Instance set (`spprclib`, `roberti`, `ng8`, `ng24`) |
| `ng` | ng-neighborhood size used |
| `mode` | Solver mode (`mono_base`, `mono_vec`, `bidir_base`, `bidir_vec`, `para_bidir_base`, `para_bidir_vec`) |
| `cost` | Optimal cost found (empty unless `status` is `OK`) |
| `paths` | Number of optimal paths found |
| `time_s` | Seconds to construct the solver, build and solve, with the instance and its ng sets in memory (the solver's `ms`) |
| `timestamp` | UTC timestamp of the run |
| `status` | `OK`, `TIMEOUT`, `ERROR(rc)` (bgspprc-solve exited with rc; 127 is `timeout`'s code for a solver binary it could not find), `UNPARSED` (a clean exit without a result line) or `CAPPED` (the label cap, or `--max-label-mib`, cut the solve, so its result is not exact). Rows from before the column read `OK` with a cost and a time, else `TIMEOUT`: a failed run was written like a timeout then. An `OK` row from before `CAPPED` was recorded may be a capped solve |
| `solve_s` | Seconds of `Solver::solve()` alone (the solver's `solve_ms`); empty from a binary without it |
| `wall_s` | Wall time of the whole process in seconds, whatever the status: its start, reading the instance and `timeout` included, a wait in `RUN_PREFIX` not (`measure.py`) |
| `peak_kib` | Peak resident memory of the process in KiB, whatever the status, from GNU time (`/usr/bin/time -f %M`, Linux only; empty elsewhere) |
| `first_resource` | The resource a `.graph` file listed first, `time` or `capacity` ([above](#the-first-resource-of-graph-files)); empty on the other sets |

Rows from before `solve_s`, `wall_s` and `peak_kib` have them empty, and those
from before `first_resource` had capacity first; `run_benchmarks.sh` adds the
columns to a CSV without them, with `capacity` on the rcspp sets.

### `pathwyse.csv`

Durable record of Pathwyse runs, produced by `run_pathwyse.sh`. One row per
(instance, ng) per run; duplicates are the most-recent re-run (the builder
picks the last-seen row). Empty `cost`/`time_s` means Pathwyse timed out.

| Column | Description |
|--------|-------------|
| `instance` | Instance name (filename without extension) |
| `set` | Source directory: `spprclib`, `roberti`, `ng8`, `ng24` |
| `ng` | ng-neighborhood size used |
| `cost` | Pathwyse objective, rescaled from int32 via sidecar `cost_scale` |
| `time_s` | Pathwyse wall-clock time in seconds |
| `cost_scale` | Per-instance int32 scaling used by `convert_to_pathwyse.py` |
| `timestamp` | ISO-8601 UTC time the row was written |
| `first_resource` | As in `bgspprc.csv` |

### `pathwyse-1.1.0/pathwyse.csv`

The PathWyse 1.1.0 rerun, produced by `run_pathwyse.sh` (default
`--pathwyse 1.1.0`). One row per (instance, set, ng, algo, parallel): a rerun
of the same configuration replaces its row. The columns of `pathwyse.csv`,
plus:

| Column | Description |
|--------|-------------|
| `algo` | `PWDefault` or `PWBucket` |
| `status` | `OK`, `TIMEOUT`, `ERROR(rc)` (PathWyse exited with rc) or `UNPARSED`; `cost`/`time_s` are empty unless `OK`. `compute_means.py pathwyse11` scores `TIMEOUT`, a solver's own failure (a bgspprc solve its label cap cut, `CAPPED`, or a run killed by a signal, `ERROR(rc)` with rc > 128) as unsolved at 120 s, and leaves out, on stderr, any instance a run failed on otherwise (`UNPARSED`, `ERROR(127)` for a missing binary) |
| `parallel` | `algo/default/parallel`: 0 sequential, 1 forward and backward searches concurrent |
| `time_s` | PathWyse's own `<algo> Time`: its search loop (labeling and join), not reading the instance or `initAlgorithm` |
| `cost_scale` | Per-instance integer scaling (`--wide-costs`: 1 on `.sppcc`, 10⁶ on `.vrp`) |
| `wall_s`, `peak_kib` | As in `bgspprc.csv`; PathWyse's wall time includes reading the ng sets |
| `setup_solve_s` | The timer patch's `Setup and solve time`, the counterpart of bgspprc's `time_s`: from the instance read to the end of the solve, less the read of the ng sets. Empty in rows from before it and from an unpatched PathWyse |

`pathwyse-1.1.0/bgspprc.csv` has the columns of `bgspprc.csv`, for modes
`bidir_vec` (line `seq`), `para_bidir_vec` (`par`) and `para_bidir_vec-t2`
(`t2`, `--threads 2`); the committed run has `par` and `t2` only.

### Prize-collecting rows

`run_prize_collecting.py` writes a CSV per arm, for each repetition and, merged,
under `DIR/results/{main,long}/`:

| Column | Description |
|--------|-------------|
| `instance`, `limit_s`, `timestamp` | The instance, the time limit in seconds, the end of the run (UTC) |
| `status` | `OK` only for a proven elementary optimum: the solver ended normally and says so, and its path, walked through the instance, is elementary, feasible and has its cost. Otherwise `TIMEOUT`; `MEMORY` (killed at the memory limit); `CAPPED` (bgspprc's label or memory cap cut a round, whatever path it has); `CYCLIC` (bgspprc stopped with a cycle on its best path, a lower bound); `BOUND` (PathWyse's `Super optimal`, the same); `NO_PATH` (bgspprc found none); `WRONG` (a claimed optimum, in any repetition, whose path fails the walk or that another repetition beats: `report` exits 1); `ERROR(rc)`, killed by another signal |
| `cost` | The optimum; empty unless `OK`, as are the two times |
| `time_s` | Setup and solve with the instance in memory. bgspprc: the CLI's `ms`, the grid and every `--dynamic-ng` round, but not the choice of the first ng sets, which only `wall_s` has. PathWyse: the timer patch's `Setup and solve time`, every DSSR iteration |
| `solve_s` | bgspprc's `solve_ms`, every round and the heuristic solve before them; PathWyse's `PWBucket Time` |
| `wall_s`, `peak_kib` | As in `bgspprc.csv`; the wall time includes reading the instance, and is there for a timeout too |
| `rounds` | bgspprc's solves, the first and one per growth of the ng sets, the heuristic one aside |
| `tour` | The path, in the file's ids, the last node the depot's copy |

### Per-row joins (`compute_means.py --rows`)

The head-to-head comparisons are joined in-memory from the source CSVs above —
there is no committed comparison file. To inspect the per-row data (the former
`comparison_rcspp.csv` / `comparison_pathwyse.csv` content), dump it on demand:

```bash
python3 benchmarks/compute_means.py rcspp --rows
# instance,ng,bgspprc_s,paper_all_s,ratio
#   bgspprc para_bidir_vec (rcspp sets) ⋈ pull_algo_runtimes.csv all_s; TL = >120s.

python3 benchmarks/compute_means.py pathwyse --rows
# instance,ng,bgspprc_s,pathwyse_s,bgspprc_cost,pathwyse_cost,bg_leq,ratio
#   bgspprc para_bidir_vec (spprclib+roberti) ⋈ pathwyse.csv. The bg_leq column tags
#   cost agreement within tolerance max(1e-3, 100/cost_scale): bg_leq (bg ≤ pw),
#   bg_gt (bg > pw), bg_zero (bgspprc cost ≈ 0, no improving path).
```
