# Results

bgspprc against PathWyse, VRPSolver and parallel pull labelling, and its own
modes against each other.

- **Times** are in seconds, setup and solve, as geometric means shifted by 0.01 s
  (sgm); geo is without the shift. A solve that is not done in 120 s counts as
  120 s, unless the section says otherwise.
- **Ratios** are the other solver's or mode's time over bgspprc's, 0.01 s added to
  both: above 1, bgspprc is faster. A table gives their geometric mean over the
  instances, and q1–q3 is their interquartile range.

## Overview

<!-- compute_means: overview -->
| instances             | problem           | against             | bgspprc (s) | other (s) | ratio | solved, bgspprc | solved, other |
|-----------------------|-------------------|---------------------|------------:|----------:|------:|----------------:|--------------:|
| spprclib (44)         | ng 8              | PathWyse, PWBucket  |       0.032 |     0.036 |  1.09 |           44/44 |         44/44 |
| spprclib (44)         | ng 24             | PathWyse, PWBucket  |       0.107 |     0.848 |  7.36 |           44/44 |         41/44 |
| roberti (31)          | ng 8              | PathWyse, PWBucket  |       0.075 |     0.171 |  2.14 |           31/31 |         31/31 |
| roberti (31)          | ng 24             | PathWyse, PWDefault |       0.664 |     7.361 | 10.94 |           28/31 |         25/31 |
| rcspp (56)            | ng 8              | PathWyse, PWDefault |       0.040 |     0.063 |  1.45 |           56/56 |         56/56 |
| rcspp (56)            | ng 24             | PathWyse, PWDefault |       0.073 |     0.140 |  1.81 |           56/56 |         52/56 |
| prize-collecting (96) | elementary        | PathWyse, PWBucket  |       0.224 |     0.537 |  2.33 |           88/96 |         86/96 |
| VRPSolver (311)       | ng 8, rank-1 cuts | VRPSolver           |       1.042 |     0.947 |  0.91 |         311/311 |       311/311 |
<!-- compute_means: end -->

PathWyse is the faster of its two algorithms on each row, and both solvers have
two threads there. On prize-collecting only its `PWBucket` ran, and the times are
over the instances that both prove. VRPSolver's times are from another machine.

## PathWyse

[Salani et al. (2024)](https://doi.org/10.1080/10556788.2023.2296978), version
1.1.0, with both solvers on two threads, the same ng-relaxation and the same ng
sets: 45 spprclib and 31 Roberti instances of CVRP pricing, and 56 Solomon RCSPP
instances with time windows.

- bgspprc is <!-- compute_means: pathwyse11-claim -->1.09×–27.67× faster than PathWyse 1.1.0 in every cell and solves at least as many instances in each<!-- compute_means: end -->.
- It <!-- compute_means: pathwyse11-memory-claim -->uses 1.19×–2.25× the peak memory of PathWyse 1.1.0 in every cell<!-- compute_means: end -->.
- Its 30 threads are <!-- compute_means: pathwyse11-threads-claim -->1.05×–1.16× slower than two at every set and ng<!-- compute_means: end -->.

<!-- compute_means: pathwyse11-summary -->
| set      | ng | bgspprc sgm / geo (s) | PWDefault sgm / geo (s) | PWBucket sgm / geo (s) | vs PWDefault (q1–q3) | vs PWBucket (q1–q3) | solved (bgspprc / PWDefault / PWBucket) | peak memory, geo (MiB, bgspprc / PWDefault / PWBucket) |
|----------|---:|----------------------:|------------------------:|-----------------------:|---------------------:|--------------------:|----------------------------------------:|------------------------------------------------------------:|
| spprclib |  8 | **0.032** / **0.028** |           0.082 / 0.066 |          0.036 / 0.029 |    2.18× (1.15–2.75) |   1.09× (0.91–1.19) |          **44** / **44** / **44** of 44 |                                           17.5 / 11.5 / 9.0 |
| spprclib | 24 | **0.107** / **0.089** |           1.419 / 1.332 |          0.848 / 0.787 |  12.27× (6.43–28.97) |  7.36× (4.42–14.89) |                  **44** / 39 / 41 of 44 |                                          29.9 / 25.1 / 20.4 |
| roberti  |  8 | **0.075** / **0.069** |           0.196 / 0.180 |          0.171 / 0.157 |    2.43× (1.38–3.01) |   2.14× (1.42–2.39) |          **31** / **31** / **31** of 31 |                                          27.0 / 13.5 / 12.0 |
| roberti  | 24 | **0.664** / **0.603** |           7.361 / 7.298 |        18.635 / 18.516 |  10.94× (7.57–20.42) | 27.67× (16.90–70.00) |                  **28** / 25 / 16 of 31 |                                          88.0 / 46.9 / 41.8 |
| rcspp    |  8 | **0.040** / **0.033** |           0.063 / 0.046 |          0.076 / 0.060 |    1.45× (0.93–1.87) |   1.71× (1.07–2.38) |          **56** / **56** / **56** of 56 |                                            13.7 / 9.9 / 9.7 |
| rcspp    | 24 | **0.073** / **0.056** |           0.140 / 0.099 |          0.183 / 0.139 |    1.81× (0.96–2.59) |   2.32× (1.12–3.90) |                  **56** / 52 / 52 of 56 |                                          17.2 / 12.7 / 12.1 |

G-n262-k25-316 is left out at ng 8 and 24: with the ng sets of these runs, ranked by
reduced cost, its ng-relaxation has no finite optimum for any solver to find. A cycle of
negative cost uses no capacity, and a path may repeat it without end.
<!-- compute_means: end -->

## Prize-collecting instances

96 instances of [Basso et al. (2026)](https://doi.org/10.5281/zenodo.22097942),
with 50 or 100 nodes, solved to a proven elementary optimum. bgspprc grows its ng
sets until the best path is elementary; PathWyse uses decremental state space
relaxation.

- With two threads each, <!-- compute_means: prize-collecting-claim -->bgspprc proves 88 of the 96 optima in 120 s and PathWyse 86; with 600 s, 91 and 88. On the 86 that both prove in 120 s, the mean times are 0.224 s and 0.537 s<!-- compute_means: end -->.
- Over those, bgspprc is <!-- compute_means: prize-collecting-class-claim -->faster without time windows, with time windows, at node limit 8, at capacity 25, at capacity 40, at size 50, at size 100; not faster at node limit 18<!-- compute_means: end -->.
- New optima: <!-- compute_means: prize-collecting-new-claim -->bgspprc proves 8 optima that the published results leave open. PathWyse 1.1.0 confirms 7 of the 8 at the same cost, in up to 39 minutes<!-- compute_means: end -->.

`t2` is bgspprc on two threads, `par` on 30.

<!-- compute_means: prize-collecting-counts -->
| arm      | proven in 120 s | no windows | windows | proven in 600 s | no windows | windows | the others at 120 s |
|----------|----------------:|-----------:|--------:|----------------:|-----------:|--------:|--------------------:|
| t2       |           88/96 |      40/48 |   48/48 |           91/96 |      43/48 |   48/48 |           8 TIMEOUT |
| par      |           88/96 |      40/48 |   48/48 |                 |            |         |           8 TIMEOUT |
| PWBucket |           86/96 |      38/48 |   48/48 |           88/96 |      40/48 |   48/48 |          10 TIMEOUT |
<!-- compute_means: end -->

By class, over the instances that both prove in 120 s:

<!-- compute_means: prize-collecting-by-class -->
| class        |     | instances | t2 proven | par proven | PWBucket proven | both | t2 sgm | PWBucket sgm |
|--------------|-----|----------:|----------:|-----------:|----------------:|-----:|-------:|-------------:|
| time windows | no  |        48 |        40 |         40 |              38 |   38 |  0.333 |        1.389 |
| time windows | yes |        48 |        48 |         48 |              48 |   48 |  0.164 |        0.250 |
| node limit   | 8   |        48 |        48 |         48 |              48 |   48 |  0.064 |        0.410 |
| node limit   | 18  |        48 |        40 |         40 |              38 |   38 |  0.996 |        0.751 |
| capacity     | 25  |        48 |        48 |         48 |              47 |   47 |  0.171 |        0.194 |
| capacity     | 40  |        48 |        40 |         40 |              39 |   39 |  0.309 |        1.784 |
| size         | 50  |        48 |        45 |         45 |              45 |   45 |  0.144 |        0.245 |
| size         | 100 |        48 |        43 |         43 |              41 |   41 |  0.361 |        1.252 |
<!-- compute_means: end -->

Without time windows a path and its reverse are alike, so there
[symmetric mode](internals.md#symmetric-mode) can run too. `sym-t1` is bgspprc in
it on one thread, beside the two solvers on two. It proves nearly as many, and
takes a little longer than bgspprc does on two threads:

<!-- compute_means: prize-collecting-symmetric -->
| class      |     | instances | t2 proven | sym-t1 proven | PWBucket proven | all prove | t2 sgm | sym-t1 sgm | PWBucket sgm |
|------------|-----|----------:|----------:|--------------:|----------------:|----------:|-------:|-----------:|-------------:|
| all        |     |        48 |        40 |            37 |              38 |        37 |  0.293 |      0.372 |        1.231 |
| node limit | 8   |        24 |        24 |            24 |              24 |        24 |  0.095 |      0.110 |        0.977 |
| node limit | 18  |        24 |        16 |            13 |              14 |        13 |  2.148 |      3.249 |        1.886 |
| capacity   | 25  |        24 |        24 |            23 |              23 |        23 |  0.332 |      0.536 |        0.535 |
| capacity   | 40  |        24 |        16 |            14 |              15 |        14 |  0.238 |      0.203 |        4.791 |
| size       | 50  |        24 |        21 |            20 |              21 |        20 |  0.208 |      0.248 |        0.597 |
| size       | 100 |        24 |        19 |            17 |              17 |        17 |  0.436 |      0.597 |        2.872 |
<!-- compute_means: end -->

## VRPSolver's pricing problems

311 exact pricing problems from the root nodes of 11 CVRP instances of
[Uchoa et al. (2017)](https://doi.org/10.1016/j.ejor.2016.08.012), solved by
VRPSolver ([Sadykov et al. (2021)](https://doi.org/10.1287/trsc.2020.0985),
[Sadykov et al. (2026)](https://inria.hal.science/hal-05486295v2)),
with up to almost 900 limited-memory rank-1 cuts. Both label symmetrically on one
thread, on the same buckets, bucket arcs and ng sets.

- bgspprc finds VRPSolver's optimum on every file.
- By geometric mean bgspprc takes about a tenth longer, and as long as VRPSolver
  with its setup left out. It does better the more cuts there are, and worse
  without any.
- VRPSolver's times came with the files, from another machine, and nothing is
  scaled: the ratios do not show which code is faster.

<!-- compute_means: vrpsolver -->
| cuts (memory, number) | files | bgspprc sgm (s) | VRPSolver sgm (s) |    ratio (q1–q3) | ratio, solve alone | peak MiB, median / max |
|-----------------------|------:|----------------:|------------------:|-----------------:|-------------------:|-----------------------:|
| all                   |   311 |           1.042 |             0.947 | 0.91 (0.74–1.18) |               0.99 |               72 / 319 |
| no cuts               |    66 |           0.627 |             0.378 | 0.61 (0.55–0.68) |               0.66 |                31 / 73 |
| vertex, 1–200         |    58 |           0.996 |             0.939 | 0.94 (0.78–1.16) |               1.05 |              112 / 216 |
| vertex, 201–400       |    35 |           2.143 |             2.626 | 1.22 (1.06–1.37) |               1.29 |              128 / 238 |
| vertex, over 400      |    20 |           1.659 |             2.410 | 1.45 (1.39–1.56) |               1.49 |               87 / 203 |
| arc, 1–200            |    29 |           0.566 |             0.437 | 0.78 (0.74–0.81) |               0.88 |               84 / 219 |
| arc, 201–400          |    48 |           0.903 |             0.826 | 0.91 (0.83–1.02) |               1.02 |               71 / 263 |
| arc, over 400         |    55 |           1.675 |             1.785 | 1.07 (0.90–1.21) |               1.12 |              123 / 319 |
<!-- compute_means: end -->

Each file is in one group, by the memory type of its cuts and their number.
VRPSolver's times are its labelling alone, so the column "solve alone" leaves
bgspprc's setup out.

## Symmetric labelling

On CVRP pricing a path and its reverse cost the same, so
[symmetric mode](internals.md#symmetric-mode) labels in one direction only.

- On one thread it is <!-- compute_means: symmetric-claim -->1.38×–1.62× faster than two directions, and faster on all 147 solves<!-- compute_means: end -->.
- Two directions on two threads take about as long as symmetric mode on one, and
  need more memory.

<!-- compute_means: symmetric -->
| set      | ng | solved | symmetric, one thread (s) | two directions, one thread (s) | two directions, two threads (s) | ratio, one thread (q1–q3) | ratio, two threads (q1–q3) | memory ratio, one / two threads |
|----------|---:|-------:|--------------------------:|-------------------------------:|--------------------------------:|--------------------------:|---------------------------:|--------------------------------:|
| spprclib |  8 |  44/44 |                     0.030 |                          0.055 |                           0.033 |          1.61 (1.52–1.67) |           1.07 (1.03–1.07) |                     1.31 / 1.29 |
| spprclib | 24 |  44/44 |                     0.092 |                          0.156 |                           0.108 |          1.62 (1.48–1.81) |           1.15 (1.04–1.21) |                     1.44 / 1.47 |
| roberti  |  8 |  31/31 |                     0.075 |                          0.119 |                           0.075 |          1.52 (1.41–1.65) |           1.00 (1.00–1.04) |                     1.39 / 1.40 |
| roberti  | 24 |  28/31 |                     0.352 |                          0.488 |                           0.389 |          1.38 (1.24–1.48) |           1.10 (1.03–1.17) |                     1.44 / 1.64 |
<!-- compute_means: end -->

Times are over the instances solved in 120 s. Ratios are the time, or the peak
memory, over symmetric mode's.

## Parallel pull labelling

The 56 Solomon RCSPP instances, bgspprc on 30 threads, against the times that
[Petersen and Spoorendonk (2025)](https://arxiv.org/abs/2511.01397) published for
32 threads of the same machine.

- bgspprc is <!-- compute_means: pull-claim -->1.32×–1.67× faster than parallel pull labelling at every ng<!-- compute_means: end -->.

<!-- compute_means: rcspp -->
| ng | solver   |    sgm (s) |    geo (s) |   mean (s) |    solved |
|---:|----------|-----------:|-----------:|-----------:|----------:|
|  8 | bgspprc  |  **0.045** |  **0.038** |  **0.101** | **56/56** |
|  8 | paper    |      0.063 |      0.053 |      0.406 | **56/56** |
| 24 | bgspprc  |  **0.078** |  **0.061** |  **0.921** | **56/56** |
| 24 | paper    |      0.136 |      0.108 |      9.123 |     53/56 |
<!-- compute_means: end -->

## Labelling direction and SIMD

Forward labels only (`mono`), both directions in turn (`bidir`), and both at once
on 30 threads (`para_bidir`, the default), each with and without SIMD.

- **Direction**: <!-- compute_means: mode-ablation-claim -->the default has the smallest sgm of the six on 6 of the 6 cells (set, ng); with SIMD, the ratio to it is 1.21–2.41 for `mono` and 1.19–1.42 for `bidir`<!-- compute_means: end -->.
- **SIMD**: <!-- compute_means: mode-ablation-simd-claim -->scalar / SIMD is 1.03–1.23 for `mono`, 1.00–1.16 for `bidir` and 1.01–1.18 for `para_bidir`<!-- compute_means: end -->.

spprclib:

<!-- compute_means: mode-ablation-spprclib -->
| ng | direction  | threads | scalar sgm (s) | SIMD sgm (s) | scalar / SIMD | scalar solved | SIMD solved | SIMD mem geo (MiB) |
|----|------------|--------:|---------------:|-------------:|--------------:|--------------:|------------:|-------------------:|
| 8  | mono       |       1 |          0.053 |        0.051 |          1.03 |         44/44 |       44/44 |               15.7 |
| 8  | bidir      |       1 |          0.056 |        0.056 |          1.00 |         44/44 |       44/44 |               17.9 |
| 8  | para_bidir |      30 |          0.041 |    **0.040** |          1.01 |         44/44 |       44/44 |               17.0 |
| 24 | mono       |       1 |          0.365 |        0.310 |          1.17 |         44/44 |       44/44 |               38.1 |
| 24 | bidir      |       1 |          0.170 |        0.156 |          1.08 |         44/44 |       44/44 |               29.4 |
| 24 | para_bidir |      30 |          0.132 |    **0.123** |          1.07 |         44/44 |       44/44 |               29.3 |

G-n262-k25-316 is left out at ng 8 and 24: with the ng sets of these runs, ranked by
reduced cost, its ng-relaxation has no finite optimum for any solver to find. A cycle of
negative cost uses no capacity, and a path may repeat it without end.
<!-- compute_means: end -->

Roberti:

<!-- compute_means: mode-ablation-roberti -->
| ng | direction  | threads | scalar sgm (s) | SIMD sgm (s) | scalar / SIMD | scalar solved | SIMD solved | SIMD mem geo (MiB) |
|----|------------|--------:|---------------:|-------------:|--------------:|--------------:|------------:|-------------------:|
| 8  | mono       |       1 |          0.116 |        0.110 |          1.05 |         31/31 |       31/31 |               23.3 |
| 8  | bidir      |       1 |          0.123 |        0.121 |          1.02 |         31/31 |       31/31 |               26.8 |
| 8  | para_bidir |      30 |          0.089 |    **0.082** |          1.07 |         31/31 |       31/31 |               26.2 |
| 24 | mono       |       1 |          1.470 |        1.191 |          1.23 |         28/31 |       28/31 |               63.7 |
| 24 | bidir      |       1 |          0.974 |        0.836 |          1.16 |         28/31 |       28/31 |               56.9 |
| 24 | para_bidir |      30 |          0.834 |    **0.703** |          1.18 |         28/31 |       28/31 |               63.8 |
<!-- compute_means: end -->

Solomon RCSPP:

<!-- compute_means: mode-ablation-rcspp -->
| ng | direction  | threads | scalar sgm (s) | SIMD sgm (s) | scalar / SIMD | scalar solved | SIMD solved | SIMD mem geo (MiB) |
|----|------------|--------:|---------------:|-------------:|--------------:|--------------:|------------:|-------------------:|
| 8  | mono       |       1 |          0.085 |        0.078 |          1.08 |         56/56 |       56/56 |               13.7 |
| 8  | bidir      |       1 |          0.069 |        0.066 |          1.05 |         56/56 |       56/56 |               14.1 |
| 8  | para_bidir |      30 |          0.048 |    **0.045** |          1.06 |         56/56 |       56/56 |               13.6 |
| 24 | mono       |       1 |          0.168 |        0.149 |          1.12 |         54/56 |       54/56 |               16.5 |
| 24 | bidir      |       1 |          0.121 |        0.108 |          1.11 |         56/56 |       56/56 |               16.2 |
| 24 | para_bidir |      30 |          0.091 |    **0.080** |          1.13 |         56/56 |       56/56 |               15.6 |
<!-- compute_means: end -->

## Arc elimination and bucket fixing

Do they pay for themselves over one more solve at the same costs? On the Solomon
RCSPP instances, at the root gap of the column generation they come from:

- **Elimination** with a root gap: <!-- compute_means: gap-elim-shares-claim -->bound-based elimination removes a median of 1.2–4.9 % of the bucket arcs with jump arcs and 0.8–2.0 % without, label-based 21.9–26.3 % and 8.3–10.8 %<!-- compute_means: end -->. By time, <!-- compute_means: gap-elim-verdict-claim -->elimination pays for itself on none of 32 combinations of ng, gap and arm, by either mean<!-- compute_means: end -->.
- **Fixing** with a root gap: <!-- compute_means: gap-fix-shares-claim -->a median of 0.0–2.4 % of the buckets is fixed, 0.0–0.0 % closed to forward and 0.0–2.3 % to backward labels; no bucket is fixed on 222 of the 222 rows (instance, ng, gap, threads) with wide time windows (the classes ending in 2) and on 0 of the 228 rows with tight ones<!-- compute_means: end -->. By time, <!-- compute_means: gap-fix-verdict-claim -->fixing pays for itself on none of 12 combinations of ng, gap and arm, by either mean<!-- compute_means: end -->.

They are meant for the many pricing calls that follow in a branch-cut-and-price,
which this does not measure.

## Known issues

- v0.3.0: none known beyond rounding, which can hide a negative cycle that gains
  almost nothing per lap.
- v0.2.0 can miss or misprice paths: use v0.3.0.

Details: [CHANGELOG](https://github.com/spoorendonk/bucket-graph-spprc/blob/main/CHANGELOG.md).

## Setup

- **Machine**: AMD Ryzen 9 3950X, 16 cores, 128 GB. GCC 15.2, `-O3 -march=native
  -flto`. Medians of three runs after a warm-up.
- **Instances**: [rcspp-dataset](https://github.com/spoorendonk/rcspp-dataset).
  VRPSolver's files are not public; they are available on request.
- **Engine**: commit 48fc4c4 for the section on symmetric labelling, `sym-t1` and
  VRPSolver's problems, 7acaf7d for everything else. Symmetric mode averages an arc
  and its arc back before the timer starts.

Every table is built from the committed CSVs, VRPSolver's from one of group
means. This checks them:

```bash
python3 benchmarks/compute_means.py --check README.md docs/results.md
```

How to rerun the benchmarks:
[benchmarks/README.md](https://github.com/spoorendonk/bucket-graph-spprc/blob/main/benchmarks/README.md).
