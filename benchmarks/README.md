# Benchmarks

Benchmark suite for bgspprc: runs solver on standard SPPRC/CVRP/RCSPP instance sets,
verifies optimal costs, and compares runtimes against published results.

## Directory structure

```
benchmarks/
├── instances/
│   ├── spprclib/          45 SPPRC instances (.sppcc), from cptp repo
│   │   ├── optimal.csv            reference costs (no ng)
│   │   ├── optimal-ng{8,16,24}.csv  reference costs with ng neighborhoods
│   │   └── *.sppcc               instance files
│   ├── roberti/           31 CVRP pricing instances (.vrp), from cptp repo
│   │   ├── optimal.csv
│   │   ├── optimal-ng{8,16,24}.csv
│   │   └── *.vrp
│   └── rcspp/             56 Solomon RCSPP instances (.graph), from rcspp_dataset
│       ├── ng8/           *.graph (optimal = 0 for all)
│       ├── ng16/
│       └── ng24/
├── bgspprc.csv            unified bgspprc results (all sets, all ng values)
├── pathwyse.csv           unified Pathwyse 1.0 results (run_pathwyse.sh --pathwyse 1.0)
├── pathwyse-1.1.0/        PathWyse 1.1.0 rerun: bgspprc.csv + pathwyse.csv (written by the
│                          rerun below, not committed)
├── pull_algo_runtimes.csv reference runtimes from Petersen & Spoorendonk 2025 (arXiv:2511.01397)
├── fetch_instances.sh     download all instance sets
├── run_benchmarks.sh      run solver, produce bgspprc.csv
├── run_pathwyse.sh        run Pathwyse 1.1.0 (or 1.0), produce its pathwyse.csv
├── compute_means.py       README tables — joins the source CSVs in-memory (--rows for per-row)
├── convert_to_pathwyse.py convert .sppcc/.vrp/.graph to Pathwyse format
├── compare_mono_bidir.sh  compare mono vs bidir mode
├── solver_output.sh       sourced by the scripts that run the solver: spots a capped solve
├── check_optimal.sh       verify results against reference optima
└── check_consistency.py   verify all 6 modes (bidir × SIMD) agree on cost
```

## Instance sources

| Set | Format | Source |
|-----|--------|--------|
| spprclib | `.sppcc` | [cptp](https://github.com/spoorendonk/cptp) — SPPRC instances |
| roberti | `.vrp` | [cptp](https://github.com/spoorendonk/cptp) — Roberti CVRP pricing instances (capacity only) |
| rcspp | `.graph` | [rcspp_dataset](https://github.com/spoorendonk/rcspp_dataset) — Solomon RCSPP instances |

## Quick start

```bash
# 1. Fetch instances (once)
./benchmarks/fetch_instances.sh

# 2. Build
cmake -B build
cmake --build build

# 3. Run all benchmarks across the 6-mode cross-product (bidir × SIMD)
./benchmarks/regen_all_modes.sh

# 4. Verify
./benchmarks/check_optimal.sh
```

## Scripts

| Script | Description | Input | Output |
|--------|-------------|-------|--------|
| `fetch_instances.sh` | Download all instance sets | — | `instances/` |
| `run_benchmarks.sh` | Run solver on instances, deduplicate results | Instance files/dirs, `--ng K`, `--mode M`, `--timeout S` | `bgspprc.csv` |
| `check_optimal.sh` | Verify costs against reference optima | `bgspprc.csv`, `optimal*.csv` | Pass/fail table |
| `check_consistency.py` | Cross-mode sanity check: all 6 modes (bidir × SIMD) must agree on cost within tolerance | `bgspprc.csv`, `--eps EPS` | Summary + exit 1 on mismatch |
| `run_pathwyse.sh` | Run Pathwyse 1.1.0 (default) or 1.0, write rows to its CSV | Instance files/dirs, `--pathwyse V`, `--algo A`, `--parallel P`, `--ng K`, `--timeout S` | `pathwyse-1.1.0/pathwyse.csv` or `pathwyse.csv` |
| `compute_means.py` | Print the README comparison/ablation tables; joins `bgspprc.csv` + `pathwyse.csv` + `pull_algo_runtimes.csv` in-memory (no intermediate CSV). `--rows` dumps the per-row joins | `bgspprc.csv`, `pathwyse.csv`, `pull_algo_runtimes.csv` | markdown tables (stdout) |
| `convert_to_pathwyse.py` | Convert instances to Pathwyse format (`--wide-costs` for 1.1.0's int64 costs) | `.sppcc`/`.vrp`/`.graph` files | `instances/pathwyse/` or `instances/pathwyse-1.1.0/` |
| `compare_mono_bidir.sh` | Side-by-side mono vs bidir comparison | Instance files/dirs | Terminal table |

## How to reproduce

### Full benchmark run

```bash
# spprclib + roberti + rcspp at ng=8,16,24 across all 6 modes.
# regen_all_modes.sh wraps the nested loop below and is the recommended entry point.
./benchmarks/regen_all_modes.sh

# Expanded form, for reference:
for mode in mono_base mono_vec bidir_base bidir_vec para_bidir_base para_bidir_vec; do
  for ng in 8 16 24; do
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
# Pure in-memory join over bgspprc.csv (mode=para_bidir_vec, rcspp sets) and
# pull_algo_runtimes.csv (all_s column, all optimizations enabled). Does NOT
# rerun the solver — refresh bgspprc.csv first via run_benchmarks.sh if needed.
#
# Timeouts on either side are marked "TL" and substituted with 120s (the timeout
# budget) in the shifted geometric mean — a conservative bound since actual time
# is ≥ 120s for TL rows. Add --rows to dump the per-row join as CSV.
```

### Pathwyse comparison

`run_pathwyse.sh --pathwyse 1.0` runs Pathwyse 1.0 and appends rows to `pathwyse.csv`;
`compute_means.py pathwyse` joins it with `bgspprc.csv` in-memory and prints the
table (plus a bgspprc-vs-Pathwyse cost-agreement tally to stderr).

```bash
# Step 1: run Pathwyse on spprclib + roberti at ng 8/16/24
for ng in 8 16 24; do
  ./benchmarks/run_pathwyse.sh --pathwyse 1.0 --ng $ng --timeout 120 --append --skip-build \
    benchmarks/instances/spprclib benchmarks/instances/roberti
done

# Step 2: print the comparison table (inner-join on instance,ng; sppcc+vrp only)
python3 benchmarks/compute_means.py pathwyse        # add --rows for per-row costs
```

See `## Results → Pathwyse comparison` below for the cost-inequality and
rcspp-exclusion rationale.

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

`run_pathwyse.sh --pathwyse 1.0` applies both patches automatically as part of the
build step. The script clones upstream Pathwyse, checks out pinned commit
[`d53c01b`](https://github.com/pathwyse/pathwyse/commit/d53c01b), applies
both patches in `benchmarks/patches/`, and builds. No manual step needed:

```bash
./benchmarks/run_pathwyse.sh --pathwyse 1.0 --ng 8 ...   # patches applied during build
```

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

`run_pathwyse.sh` builds the [1.1.0 release](https://github.com/pathwyse/pathwyse/releases/tag/1.1.0)
(commit `15a7468`) by default, **unpatched**: 1.1.0 makes both parity changes
settings rather than code.

| 1.0 patch | 1.1.0 setting |
|---|---|
| `pathwyse-pure-ng.patch` | `algo/two_cycle_elimination = 0` |
| `pathwyse-skip-terminals-in-buildng.patch` | `algo/default/ng/set_path`: PathWyse reads the ng sets from an n×n 0/1 CSV (row i = N(i)), written by `bgspprc-solve --write-ng DIR --ng K`, so both solvers use bgspprc's own sets, not two constructions that agree |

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
for mode in bidir_vec para_bidir_vec; do for ng in 8 16 24; do
  BGSPPRC_CSV=benchmarks/pathwyse-1.1.0/bgspprc.csv benchmarks/run_benchmarks.sh \
    --mode $mode --ng $ng benchmarks/instances/spprclib benchmarks/instances/roberti
done; done
# PathWyse 1.1.0: both algorithms, both parallel settings
for algo in PWDefault PWBucket; do for par in 0 1; do for ng in 8 16 24; do
  benchmarks/run_pathwyse.sh --algo $algo --parallel $par --ng $ng --skip-build \
    benchmarks/instances/spprclib benchmarks/instances/roberti
done; done; done
python3 benchmarks/compute_means.py pathwyse11   # add --rows for per-row costs
```

On a shared machine, `RUN_PREFIX="xk lock --"` on either script takes the
machine lock per instance; each `run_pathwyse.sh` writes its settings and ng
sets into a run directory of its own, so concurrent invocations do not
collide, and writes the ng sets afresh with this checkout's `bgspprc-solve`.
The comparison expects equal costs, not just bgspprc ≤ PathWyse:
`compute_means.py pathwyse11` tallies `eq`/`ne` per algorithm on stderr.

The two solvers time slightly different work. bgspprc's `time_s` covers
building the solver (bucket graph included) and solving, after the instance
and its ng sets are read; PathWyse 1.1.0 prints only its `<algo> Time`, the
search loop after its own setup (which reads the ng sets). bgspprc's
interval is the wider one, so the ratios lean, if anything, in PathWyse's
favour.

## Results

All numbers below are produced by `compute_means.py` from the committed source
CSVs (`bgspprc.csv`, `pathwyse.csv`, `pull_algo_runtimes.csv`). Each table is
followed by a one-liner that reproduces it. Columns:

- **`sgm (s)`** — shifted geometric mean,
  `exp(mean(log(t + s))) − s`, with **shift `s` = 1 s**. The 1 s shift
  preserves resolution in the sub-second / few-seconds regime where most
  instances live; bigger shifts (the 10 s convention used in MILP
  benchmarks like Mittelmann's
  [lpfeas](https://plato.asu.edu/ftp/lpfeas.html)) over-compress those
  differences here.
- **`mean (s)`** — arithmetic mean of times.
- **`solved`** — count of instances that finished within the 120 s
  timeout (timeouts substitute as 120 s in both `sgm` and `mean`). A failed
  run (`status` `ERROR(rc)` or `UNPARSED`) is not a timeout, and a solve the
  label cap cut (`CAPPED`) is not exact: the instance is left out of the table
  and named on stderr (in the mode ablation, out of every mode of its set and
  ng).

### Pathwyse comparison (sppcc + vrp)

bgspprc `para_bidir_vec` vs patched Pathwyse, both in pure-ng mode (Baldacci
2011 / Sadykov-Uchoa-Pessoa 2021 §4 — no 2-cycle elimination, no DSSR).
bgspprc implements pure ng directly; Pathwyse needs the two patches in
`benchmarks/patches/` (see "Pathwyse patches for parity comparison" above).
bgspprc's default ng-metric for `.sppcc`/`.vrp` is **cost** (matches
Pathwyse `buildNG`). Optimal reduced cost is identical modulo cost-scale
rounding; `compute_means.py pathwyse --rows` dumps the per-row cost values for
spot-checking, and the run prints a `bg_leq/bg_gt/bg_zero` tally to stderr.

| set      | ng | solver   | sgm (s) | mean (s) | solved |
|----------|---:|----------|--------:|---------:|-------:|
| spprclib |  8 | bgspprc  |   0.917 |    7.238 |  44/45 |
| spprclib |  8 | pathwyse |   1.522 |   12.133 |  42/45 |
| spprclib | 16 | bgspprc  |   2.048 |   15.801 |  40/45 |
| spprclib | 16 | pathwyse |   4.284 |   24.290 |  38/45 |
| spprclib | 24 | bgspprc  |   5.838 |   26.725 |  38/45 |
| spprclib | 24 | pathwyse |  10.590 |   42.512 |  31/45 |
| roberti  |  8 | bgspprc  |   0.551 |    0.911 |  31/31 |
| roberti  |  8 | pathwyse |   2.330 |    9.999 |  30/31 |
| roberti  | 16 | bgspprc  |   3.176 |   15.003 |  28/31 |
| roberti  | 16 | pathwyse |   8.796 |   28.152 |  28/31 |
| roberti  | 24 | bgspprc  |  14.813 |   44.346 |  23/31 |
| roberti  | 24 | pathwyse |  26.824 |   62.019 |  19/31 |

bgspprc is **1.3×–2.4× faster** than Pathwyse by sgm across the six
(set, ng) cells; ratio = `(pathwyse_sgm + 1) / (bgspprc_sgm + 1)` per
row. Per-cell speedup factors (rounded):

| set      | ng=8 | ng=16 | ng=24 |
|----------|-----:|------:|------:|
| spprclib | 1.32× | 1.73× | 1.69× |
| roberti  | 2.15× | 2.35× | 1.76× |

Reproduce: `python3 benchmarks/compute_means.py pathwyse`

### Paper comparison (rcspp)

bgspprc `para_bidir_vec` vs Petersen & Spoorendonk 2025 (arXiv:2511.01397)
`all_s` column. Shared 120 s timeout — `TL` rows substitute as 120 s.
56 Solomon instances per ng. (Same shift convention as the Pathwyse
table above.)

| ng | solver   | sgm (s) | mean (s) | solved |
|---:|----------|--------:|---------:|-------:|
|  8 | bgspprc  |   1.884 |    5.640 |  56/56 |
|  8 | paper    |   0.203 |    0.406 |  56/56 |
| 16 | bgspprc  |   2.200 |    8.783 |  56/56 |
| 16 | paper    |   0.526 |    3.010 |  56/56 |
| 24 | bgspprc  |   2.588 |   15.433 |  52/56 |
| 24 | paper    |   0.873 |    9.123 |  53/56 |

bgspprc is **1.9×–2.4× slower** than the paper on rcspp at sgm — same
formula, both sides share the 120 s timeout budget. The gap narrows with
ng (2.40× at ng=8 → 2.10× at ng=16 → 1.92× at ng=24), suggesting
bgspprc's overhead is fixed-per-instance rather than proportional to
search-tree size.

Reproduce: `python3 benchmarks/compute_means.py rcspp`

### bgspprc mode/SIMD ablation (rcspp)

bgspprc-only across `(ng, mode)` on the rcspp `.graph` set: mono vs
bidir vs para_bidir, with SIMD on (`_vec`) or off (`_base`). The
default CLI build maps to `para_bidir_vec` (used in the paper
comparison above).

| set   | ng | mode             | sgm (s) | mean (s) | solved |
|-------|---:|------------------|--------:|---------:|-------:|
| rcspp |  8 | mono_base        |   1.100 |    2.627 |  37/37 |
| rcspp |  8 | mono_vec         |   1.090 |    2.584 |  37/37 |
| rcspp |  8 | bidir_base       |   2.015 |    7.497 |  37/37 |
| rcspp |  8 | bidir_vec        |   2.071 |    7.654 |  37/37 |
| rcspp |  8 | para_bidir_base  |   1.695 |    5.918 |  37/37 |
| rcspp |  8 | para_bidir_vec   |   1.617 |    5.387 |  37/37 |
| rcspp | 16 | mono_base        |   1.578 |    4.979 |  56/56 |
| rcspp | 16 | mono_vec         |   1.598 |    5.134 |  56/56 |
| rcspp | 16 | bidir_base       |   2.824 |   12.800 |  55/56 |
| rcspp | 16 | bidir_vec        |   2.855 |   12.952 |  55/56 |
| rcspp | 16 | para_bidir_base  |   2.222 |    8.913 |  56/56 |
| rcspp | 16 | para_bidir_vec   |   2.200 |    8.783 |  56/56 |
| rcspp | 24 | mono_base        |   1.940 |   11.005 |  54/56 |
| rcspp | 24 | mono_vec         |   1.974 |   11.567 |  54/56 |
| rcspp | 24 | bidir_base       |   3.156 |   17.821 |  51/56 |
| rcspp | 24 | bidir_vec        |   3.222 |   18.443 |  51/56 |
| rcspp | 24 | para_bidir_base  |   2.532 |   14.792 |  52/56 |
| rcspp | 24 | para_bidir_vec   |   2.588 |   15.433 |  52/56 |

The ng=8 rows cover 37 of the 56 instances: C1, C2, R1 and R201–R208. The
2026-05-07 `para_bidir_base` ng=8 sweep has no result for the last 19 in
sorted order (R209–R211 and the whole RC family), and the runner of the
time wrote a failed run like a timeout. They were failed runs, not
timeouts (#159): the sweep started at 11:41:30Z and was committed 17.6 min
later, while 19 timeouts alone take 38 min, and the April run of the same
mode it replaced solved all 19, none slower than 43.5 s. That sweep's
commit (05064d7) reports the build removing the solver binaries while it
ran, which `timeout` reports as exit 127. So `bgspprc.csv` records them as
`ERROR(127)` (inferred: the runner of the time recorded no code), and the table leaves those 19 instances out of every ng=8
mode, keeping the modes on the same instances. The ng=8 `para_bidir_vec`
row here is therefore not the paper comparison's, which has all 56.

On rcspp, mono leads at every ng, with para_bidir_vec 0.5–0.7 s of sgm
behind it and plain bidir further back. Read the ng=8 rows against each
other only: they leave out the RC family, so they are no point on a trend
with ng=16 and ng=24. By sgm,
SIMD (`_vec`) and scalar (`_base`) are within 5% of each other in every
rcspp row — these instances are dominated by graph traversal, not the
dominance inner loop.

Reproduce: `python3 benchmarks/compute_means.py modes` (full 54-row
table including spprclib + roberti).


## CSV columns

### `bgspprc.csv`

| Column | Description |
|--------|-------------|
| `instance` | Instance name (filename without extension) |
| `set` | Instance set (`spprclib`, `roberti`, `ng8`, `ng16`, `ng24`) |
| `ng` | ng-neighborhood size used |
| `mode` | Solver mode (`mono_base`, `mono_vec`, `bidir_base`, `bidir_vec`, `para_bidir_base`, `para_bidir_vec`) |
| `cost` | Optimal cost found (empty unless `status` is `OK`) |
| `paths` | Number of optimal paths found |
| `time_s` | Wall-clock time in seconds |
| `timestamp` | UTC timestamp of the run |
| `status` | `OK`, `TIMEOUT`, `ERROR(rc)` (bgspprc-solve exited with rc; 127 is `timeout`'s code for a solver binary it could not find), `UNPARSED` (a clean exit without a result line) or `CAPPED` (the label cap cut the solve, so its result is not exact). Rows from before the column read `OK` with a cost and a time, else `TIMEOUT`: a failed run was written like a timeout then. An `OK` row from before `CAPPED` (#177) may be a capped solve |

### `pathwyse.csv`

Durable record of Pathwyse runs, produced by `run_pathwyse.sh`. One row per
(instance, ng) per run; duplicates are the most-recent re-run (the builder
picks the last-seen row). Empty `cost`/`time_s` means Pathwyse timed out.

| Column | Description |
|--------|-------------|
| `instance` | Instance name (filename without extension) |
| `set` | Source directory: `spprclib`, `roberti`, `ng8`, `ng16`, `ng24` |
| `ng` | ng-neighborhood size used |
| `cost` | Pathwyse objective, rescaled from int32 via sidecar `cost_scale` |
| `time_s` | Pathwyse wall-clock time in seconds |
| `cost_scale` | Per-instance int32 scaling used by `convert_to_pathwyse.py` |
| `timestamp` | ISO-8601 UTC time the row was written |

### `pathwyse-1.1.0/pathwyse.csv`

The PathWyse 1.1.0 rerun, produced by `run_pathwyse.sh` (default
`--pathwyse 1.1.0`). One row per (instance, set, ng, algo, parallel): a rerun
of the same configuration replaces its row. The columns of `pathwyse.csv`,
plus:

| Column | Description |
|--------|-------------|
| `algo` | `PWDefault` or `PWBucket` |
| `status` | `OK`, `TIMEOUT`, `ERROR(rc)` (PathWyse exited with rc) or `UNPARSED`; `cost`/`time_s` are empty unless `OK`. `compute_means.py pathwyse11` scores `TIMEOUT` as unsolved at 120 s and leaves out, on stderr, any instance a PathWyse or bgspprc run failed on or a bgspprc solve was capped on |
| `parallel` | `algo/default/parallel`: 0 sequential, 1 forward and backward searches concurrent |
| `time_s` | PathWyse's own `<algo> Time`: its search loop (labeling and join), not reading the instance or `initAlgorithm` |
| `cost_scale` | Per-instance integer scaling (`--wide-costs`: 1 on `.sppcc`, 10⁶ on `.vrp`) |

`pathwyse-1.1.0/bgspprc.csv` has the columns of `bgspprc.csv`, for modes
`bidir_vec` and `para_bidir_vec`.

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
