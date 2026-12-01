# Results

Every table on this page and in the README is what
`benchmarks/compute_means.py` makes of the committed CSVs
(`benchmarks/bgspprc.csv`, `benchmarks/pathwyse.csv`,
`benchmarks/pull_algo_runtimes.csv`); the gate regenerates them and fails
where a page shows something else.

## Setup and metric

- **Instances**: 45 spprclib (`.sppcc`) and 31 Roberti CVRP pricing (`.vrp`)
  instances from [cptp](https://github.com/spoorendonk/cptp), and 56 Solomon
  RCSPP instances (`.graph`) from
  [rcspp_dataset](https://github.com/spoorendonk/rcspp_dataset), each at
  ng = 8, 16 and 24; [Instance formats](formats.md) describes the files.
- **bgspprc**: the benchmark CSVs released with v0.2.0, run with
  `benchmarks/run_benchmarks.sh`, 120 s per instance. The comparisons use the
  default build, `para_bidir_vec`: bidirectional, forward and backward on two
  threads, parallel compaction and SIMD dominance.
- **sgm (s)**: the shifted geometric mean of the times,
  `exp(mean(log(t + s))) − s`, with shift s = 1 s, which keeps the
  sub-second range most instances solve in apart; `mean (s)` is the
  arithmetic mean. A timeout counts as 120 s in both. `solved` counts the
  instances finished within the 120 s.
- **ratio**: (other sgm + 1) / (bgspprc sgm + 1); above 1, bgspprc is ahead.
- A failed run, or a solve the label cap cut (not exact), is no result: the
  instance is left out of the table, and `compute_means.py` names it on stderr.

## PathWyse

bgspprc against PathWyse (Salani, Basso and Giuffrida, 2024), upstream commit
`d53c01b` with two patches that make it compute the same pure ng-relaxation
(Baldacci et al. 2011; Sadykov et al. 2021, §4), on the `.sppcc` and `.vrp`
sets. The `.graph` set is left out, as the two build its ng sets by different
metrics:

<!-- compute_means: pathwyse -->
| set      | ng | solver   | sgm (s) | mean (s) | solved |
|----------|---:|----------|--------:|---------:|-------:|
| spprclib |  8 | bgspprc  |   0.917 |    7.238 |  44/45  |
| spprclib |  8 | pathwyse |   1.522 |   12.133 |  42/45  |
| spprclib | 16 | bgspprc  |   2.048 |   15.801 |  40/45  |
| spprclib | 16 | pathwyse |   4.284 |   24.290 |  38/45  |
| spprclib | 24 | bgspprc  |   5.838 |   26.725 |  38/45  |
| spprclib | 24 | pathwyse |  10.590 |   42.512 |  31/45  |
| roberti  |  8 | bgspprc  |   0.551 |    0.911 |  31/31  |
| roberti  |  8 | pathwyse |   2.330 |    9.999 |  30/31  |
| roberti  | 16 | bgspprc  |   3.176 |   15.003 |  28/31  |
| roberti  | 16 | pathwyse |   8.796 |   28.152 |  28/31  |
| roberti  | 24 | bgspprc  |  14.813 |   44.346 |  23/31  |
| roberti  | 24 | pathwyse |  26.824 |   62.019 |  19/31  |
<!-- compute_means: end -->

bgspprc is 1.3×–2.35× faster by sgm in every (set, ng) cell and solves at
least as many instances in each. On every instance both solve, bgspprc's
optimal reduced cost is at most PathWyse's, within PathWyse's integer cost
scaling (`compute_means.py pathwyse --rows` lists both per instance). The README shows the same comparison per cell, with
the ratio:

<!-- compute_means: summary -->
| set      | ng | bgspprc sgm (s) | PathWyse sgm (s) | ratio | solved (bgspprc / PathWyse) |
|----------|---:|----------------:|-----------------:|------:|----------------------------:|
| spprclib |  8 |           0.917 |            1.522 | 1.32× |               44 / 42 of 45 |
| spprclib | 16 |           2.048 |            4.284 | 1.73× |               40 / 38 of 45 |
| spprclib | 24 |           5.838 |           10.590 | 1.69× |               38 / 31 of 45 |
| roberti  |  8 |           0.551 |            2.330 | 2.15× |               31 / 30 of 31 |
| roberti  | 16 |           3.176 |            8.796 | 2.35× |               28 / 28 of 31 |
| roberti  | 24 |          14.813 |           26.824 | 1.76× |               23 / 19 of 31 |
<!-- compute_means: end -->

The patches are under `benchmarks/patches/`, and `run_pathwyse.sh --pathwyse
1.0` applies them when it builds PathWyse:

| Patch | What it changes |
|---|---|
| `pathwyse-skip-terminals-in-buildng.patch` | `PWDefault::buildNG` ranks every outgoing neighbor by reduced cost, so on `.sppcc` and `.vrp` the arc back to the sink can take an ng slot. With the patch PathWyse builds the same ng sets as bgspprc. |
| `pathwyse-pure-ng.patch` | PathWyse forbids 2-cycles (`v→u→v`) in extension and in the bidirectional join, a tightening on top of the ng-relaxation. Without it both solvers compute the same bound. |

Unpatched, PathWyse's relaxation is tighter than bgspprc's where 2-cycles
lower the bound, and bgspprc then reports a more negative reduced cost.

PathWyse 1.1.0 makes both changes settings (`algo/two_cycle_elimination = 0`,
and ng sets read from `bgspprc-solve --write-ng`). `run_pathwyse.sh` builds
that release by default and `compute_means.py pathwyse11` compares it, per
PathWyse algorithm and thread setting; those runs are not in the committed
CSVs.

## Parallel pull labelling

bgspprc against the parallel pull labelling algorithm of Petersen and
Spoorendonk (2025), the `all_s` times of that paper, on the 56 Solomon RCSPP
instances with the same 120 s limit:

<!-- compute_means: rcspp -->
| ng | solver   | sgm (s) | mean (s) | solved |
|---:|----------|--------:|---------:|-------:|
|  8 | bgspprc  |   1.884 |    5.640 |  56/56  |
|  8 | paper    |   0.203 |    0.406 |  56/56  |
| 16 | bgspprc  |   2.200 |    8.783 |  56/56  |
| 16 | paper    |   0.526 |    3.010 |  56/56  |
| 24 | bgspprc  |   2.588 |   15.433 |  52/56  |
| 24 | paper    |   0.873 |    9.123 |  53/56  |
<!-- compute_means: end -->

bgspprc is 1.9×–2.4× slower here (2.40× at ng = 8, 2.10× at 16, 1.92× at
24). The gap narrows as ng grows, which points at a fixed cost per instance
rather than one that grows with the search.

## Modes and SIMD

bgspprc alone, per labeling mode: mono, bidirectional (`bidir`, forward and
backward in turn) and parallel bidirectional (`para_bidir`), each with SIMD
dominance (`_vec`) or without (`_base`, the `bgspprc-solve-nosimd` build):

<!-- compute_means: modes -->
| set       | ng | mode             | sgm (s) | mean (s) | solved |
|-----------|---:|------------------|--------:|---------:|-------:|
| spprclib  |  8 | mono_base        |   0.390 |    3.026 |  44/45  |
| spprclib  |  8 | mono_vec         |   0.429 |    3.094 |  44/45  |
| spprclib  |  8 | bidir_base       |   0.922 |    7.170 |  44/45  |
| spprclib  |  8 | bidir_vec        |   0.941 |    7.309 |  44/45  |
| spprclib  |  8 | para_bidir_base  |   0.905 |    7.169 |  44/45  |
| spprclib  |  8 | para_bidir_vec   |   0.917 |    7.238 |  44/45  |
| spprclib  | 16 | mono_base        |   2.354 |    7.058 |  44/45  |
| spprclib  | 16 | mono_vec         |   3.336 |    9.628 |  44/45  |
| spprclib  | 16 | bidir_base       |   1.997 |   15.773 |  40/45  |
| spprclib  | 16 | bidir_vec        |   2.224 |   16.100 |  40/45  |
| spprclib  | 16 | para_bidir_base  |   1.875 |   15.586 |  40/45  |
| spprclib  | 16 | para_bidir_vec   |   2.048 |   15.801 |  40/45  |
| spprclib  | 24 | mono_base        |  16.323 |   46.133 |  34/45  |
| spprclib  | 24 | mono_vec         |  22.270 |   55.078 |  30/45  |
| spprclib  | 24 | bidir_base       |   5.286 |   25.308 |  38/45  |
| spprclib  | 24 | bidir_vec        |   6.533 |   27.552 |  38/45  |
| spprclib  | 24 | para_bidir_base  |   4.869 |   24.788 |  38/45  |
| spprclib  | 24 | para_bidir_vec   |   5.838 |   26.725 |  38/45  |
| roberti   |  8 | mono_base        |   0.880 |    1.470 |  31/31  |
| roberti   |  8 | mono_vec         |   1.022 |    1.774 |  31/31  |
| roberti   |  8 | bidir_base       |   0.636 |    1.133 |  31/31  |
| roberti   |  8 | bidir_vec        |   0.697 |    1.246 |  31/31  |
| roberti   |  8 | para_bidir_base  |   0.511 |    0.851 |  31/31  |
| roberti   |  8 | para_bidir_vec   |   0.551 |    0.911 |  31/31  |
| roberti   | 16 | mono_base        |   7.750 |   28.426 |  27/31  |
| roberti   | 16 | mono_vec         |  10.484 |   32.769 |  25/31  |
| roberti   | 16 | bidir_base       |   3.239 |   15.128 |  28/31  |
| roberti   | 16 | bidir_vec        |   3.981 |   16.270 |  28/31  |
| roberti   | 16 | para_bidir_base  |   2.649 |   14.165 |  28/31  |
| roberti   | 16 | para_bidir_vec   |   3.176 |   15.003 |  28/31  |
| roberti   | 24 | mono_base        |  43.841 |   70.594 |  17/31  |
| roberti   | 24 | mono_vec         |  57.345 |   79.861 |  15/31  |
| roberti   | 24 | bidir_base       |  14.247 |   42.547 |  24/31  |
| roberti   | 24 | bidir_vec        |  19.242 |   48.893 |  23/31  |
| roberti   | 24 | para_bidir_base  |  11.300 |   38.679 |  25/31  |
| roberti   | 24 | para_bidir_vec   |  14.813 |   44.346 |  23/31  |
| rcspp     |  8 | mono_base        |   1.100 |    2.627 |  37/37  |
| rcspp     |  8 | mono_vec         |   1.090 |    2.584 |  37/37  |
| rcspp     |  8 | bidir_base       |   2.015 |    7.497 |  37/37  |
| rcspp     |  8 | bidir_vec        |   2.071 |    7.654 |  37/37  |
| rcspp     |  8 | para_bidir_base  |   1.695 |    5.918 |  37/37  |
| rcspp     |  8 | para_bidir_vec   |   1.617 |    5.387 |  37/37  |
| rcspp     | 16 | mono_base        |   1.578 |    4.979 |  56/56  |
| rcspp     | 16 | mono_vec         |   1.598 |    5.134 |  56/56  |
| rcspp     | 16 | bidir_base       |   2.824 |   12.800 |  55/56  |
| rcspp     | 16 | bidir_vec        |   2.855 |   12.952 |  55/56  |
| rcspp     | 16 | para_bidir_base  |   2.222 |    8.913 |  56/56  |
| rcspp     | 16 | para_bidir_vec   |   2.200 |    8.783 |  56/56  |
| rcspp     | 24 | mono_base        |   1.940 |   11.005 |  54/56  |
| rcspp     | 24 | mono_vec         |   1.974 |   11.567 |  54/56  |
| rcspp     | 24 | bidir_base       |   3.156 |   17.821 |  51/56  |
| rcspp     | 24 | bidir_vec        |   3.222 |   18.443 |  51/56  |
| rcspp     | 24 | para_bidir_base  |   2.532 |   14.792 |  52/56  |
| rcspp     | 24 | para_bidir_vec   |   2.588 |   15.433 |  52/56  |
<!-- compute_means: end -->

Direction matters most, and which way depends on how deep the search goes:
mono leads on rcspp at every ng and on spprclib at ng = 8, and bidirectional
labeling on the deeper searches, up to 3.1× (spprclib, ng = 24). Running
forward and backward on two threads adds 1.01×–1.28× over `bidir`. SIMD
dominance gains at most 3% on these instances, which have no rank-1 cuts, and
loses up to 26% (0.74×–1.03×): the scalar scan over cost-sorted labels stops
early.

## Known issues

- The rcspp ng = 8 rows of the mode table cover 37 of the 56 instances (C1,
  C2, R1 and R201–R208). The `para_bidir_base` run has no result for the
  other 19 (R209–R211 and the RC family); `bgspprc.csv` records them as
  failed runs (`ERROR(127)`), and the table leaves those instances out of
  every ng = 8 mode, so the modes are compared on the same instances. The
  ng = 8 `para_bidir_vec` row is therefore not the one in the pull-labelling
  table, which has all 56, and the ng = 8 rows are no point on a trend with
  ng = 16 and 24.

## Reproduce

Each table from the committed CSVs, without running a solver:

```bash
python3 benchmarks/compute_means.py summary    # the README's table
python3 benchmarks/compute_means.py pathwyse   # add --rows for per-instance rows
python3 benchmarks/compute_means.py rcspp
python3 benchmarks/compute_means.py modes
python3 benchmarks/compute_means.py --check README.md docs/results.md
```

The runs behind them (hours; `benchmarks/README.md` has every script and
option):

```bash
benchmarks/fetch_instances.sh             # once
benchmarks/regen_all_modes.sh             # bgspprc, every mode, set and ng
for ng in 8 16 24; do
  benchmarks/run_pathwyse.sh --pathwyse 1.0 --ng "$ng" --timeout 120 --append \
    benchmarks/instances/spprclib benchmarks/instances/roberti
done
```
