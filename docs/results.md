# Results

- **Instances**: 45 spprclib (`.sppcc`), 31 Roberti (`.vrp`) and 56 Solomon
  RCSPP (`.graph`), from
  [rcspp-dataset](https://github.com/spoorendonk/rcspp-dataset), less any that
  a note under a table names; 120 s per solve.
- **Machine**: a 16-core desktop (AMD Ryzen 9 3950X, 32 threads, 128 GB).
  Two-thread runs are pinned to two cores; bgspprc's default, every thread it
  may use, is 30 here.
- **Code**: bgspprc v0.3.0 at its CLI defaults and PathWyse 1.1.0, both built
  with GCC 15.2 and `-O3 -march=native -flto`.
- **Time**: setup plus solve with the instance in memory, for both solvers: the
  median of three runs after a warm-up.
- **Metric**: sgm, the geometric mean of the times shifted by 0.01 s; geo, the
  same without a shift; mean, the arithmetic mean. A solve that times out is
  unsolved and counts as 120 s. In the PathWyse table so does one that stops at
  the label cap or crashes; the pull labelling table leaves its instance out and
  says so. mem geo and mem max are the geometric mean and the maximum of the
  process's peak memory, the largest of its runs.
- **Ratio**: PathWyse over bgspprc, the geometric mean of the per-instance
  (PathWyse time + 0.01) / (bgspprc time + 0.01), above 1 where bgspprc is
  faster; q1–q3 is the interquartile range over the instances. Between thread
  counts, and against pull labelling, it is (slower sgm + 0.01) / (faster sgm +
  0.01).

## Known issues

- v0.3.0: none known beyond rounding: a negative cycle can still be missed if it gains, per lap, under 32 ulps of the path cost (dominance) or under 2 |SCC| machine epsilons of the costs involved, at most 1e-9 (completion bounds); see the [CHANGELOG](https://github.com/spoorendonk/bucket-graph-spprc/blob/main/CHANGELOG.md).
- v0.2.0 can miss or misprice paths, for example by pricing at the base costs once its bucket arcs are rebuilt, and lacks the rank-1 cut API this site documents: use v0.3.0. Its issues and workarounds: [CHANGELOG](https://github.com/spoorendonk/bucket-graph-spprc/blob/main/CHANGELOG.md#known-issues-in-020).

## PathWyse

[PathWyse 1.1.0](https://github.com/idea-idsia/pathwyse/releases/tag/1.1.0)
(Salani, Basso and Giuffrida), both its algorithms, PWDefault and PWBucket, each
with its forward and backward searches on two threads (`parallel = 1`). It
solves the same pure ng-relaxation as bgspprc (2-cycle elimination and DSSR
off), on bgspprc's ng sets, and carries one patch, which only adds a timer. The
line `t2` is bgspprc on two threads, as on the README, and `par` on 30; both
are compared with the same PathWyse runs. The setup in full:
[benchmarks/README.md](https://github.com/spoorendonk/bucket-graph-spprc/blob/main/benchmarks/README.md#pathwyse-110-comparison).

- **Speed**: on two threads, bgspprc is <!-- compute_means: pathwyse11-claim -->faster than PathWyse 1.1.0 in 11 of 12 cells and slower in 1 (ratios 0.80×–16.03×; PWBucket is faster on spprclib at ng 8), and solves at least as many instances in each<!-- compute_means: end -->.
- **Memory**: on two threads, bgspprc <!-- compute_means: pathwyse11-memory-claim -->uses 1.64×–4.19× the peak memory of PathWyse 1.1.0 in every cell<!-- compute_means: end -->, by geometric mean.
- **Threads**: bgspprc's 30 threads are <!-- compute_means: pathwyse11-threads-claim -->1.04×–1.11× slower than two at every set and ng<!-- compute_means: end -->.
- **Costs**: on spprclib and Roberti, <!-- compute_means: pathwyse11-agreement -->bgspprc and PathWyse agree in all 542 comparisons (instance, ng, line, algorithm) where both found an optimum<!-- compute_means: end -->; <!-- compute_means: pathwyse11-agreement-rcspp -->of the 432 comparisons (instance, ng, line, algorithm) on rcspp that both solved, 344 have equal costs, 88 confirm that no path has a negative cost, and 0 disagree<!-- compute_means: end -->. Where no path has a negative cost bgspprc returns none and PathWyse its cheapest, which counts as agreeing. On nearly all of rcspp the optimum is 0 but for rounding, so equal costs there show little.

<!-- compute_means: pathwyse11 -->
| set      | ng | line | solver    | threads | sgm (s) | geo (s) | solved | ratio | q1–q3       | mem geo (MiB) | mem max (MiB) |
|----------|---:|------|-----------|--------:|--------:|--------:|-------:|------:|-------------|--------------:|--------------:|
| spprclib |  8 | par  | bgspprc   |      30 |   0.053 |   0.050 |  44/44  |       |             |          28.0 |         159.9 |
| spprclib |  8 | par  | PWDefault |       2 |   0.082 |   0.066 |  44/44  |  1.45 | 0.75–1.72   |          11.5 |         123.8 |
| spprclib |  8 | par  | PWBucket  |       2 |   0.036 |   0.029 |  44/44  |  0.72 | 0.60–0.79   |           9.0 |          25.6 |
| spprclib |  8 | t2   | bgspprc   |       2 |   0.047 |   0.043 |  44/44  |       |             |          29.3 |         161.2 |
| spprclib |  8 | t2   | PWDefault |       2 |   0.082 |   0.066 |  44/44  |  1.61 | 0.82–1.92   |          11.5 |         123.8 |
| spprclib |  8 | t2   | PWBucket  |       2 |   0.036 |   0.029 |  44/44  |  0.80 | 0.67–0.87   |           9.0 |          25.6 |
| spprclib | 24 | par  | bgspprc   |      30 |   0.181 |   0.163 |  44/44  |       |             |          39.8 |         300.4 |
| spprclib | 24 | par  | PWDefault |       2 |   1.419 |   1.332 |  39/44  |  7.46 | 3.45–17.60  |          25.1 |         200.3 |
| spprclib | 24 | par  | PWBucket  |       2 |   0.848 |   0.787 |  41/44  |  4.48 | 2.88–8.28   |          20.4 |         221.4 |
| spprclib | 24 | t2   | bgspprc   |       2 |   0.167 |   0.149 |  44/44  |       |             |          41.2 |         302.7 |
| spprclib | 24 | t2   | PWDefault |       2 |   1.419 |   1.332 |  39/44  |  8.07 | 3.84–19.09  |          25.1 |         200.3 |
| spprclib | 24 | t2   | PWBucket  |       2 |   0.848 |   0.787 |  41/44  |  4.85 | 3.22–9.19   |          20.4 |         221.4 |
| roberti  |  8 | par  | bgspprc   |      30 |   0.128 |   0.123 |  31/31  |       |             |          48.8 |         155.2 |
| roberti  |  8 | par  | PWDefault |       2 |   0.196 |   0.180 |  31/31  |  1.49 | 0.87–1.83   |          13.5 |         127.6 |
| roberti  |  8 | par  | PWBucket  |       2 |   0.171 |   0.157 |  31/31  |  1.31 | 0.84–1.51   |          12.0 |          63.9 |
| roberti  |  8 | t2   | bgspprc   |       2 |   0.119 |   0.114 |  31/31  |       |             |          50.3 |         156.5 |
| roberti  |  8 | t2   | PWDefault |       2 |   0.196 |   0.180 |  31/31  |  1.60 | 0.91–1.99   |          13.5 |         127.6 |
| roberti  |  8 | t2   | PWBucket  |       2 |   0.171 |   0.157 |  31/31  |  1.41 | 0.87–1.62   |          12.0 |          63.9 |
| roberti  | 24 | par  | bgspprc   |      30 |   1.223 |   1.168 |  28/31  |       |             |         104.4 |         862.4 |
| roberti  | 24 | par  | PWDefault |       2 |   7.361 |   7.298 |  25/31  |  5.98 | 4.36–9.70   |          46.9 |         210.8 |
| roberti  | 24 | par  | PWBucket  |       2 |  18.635 |  18.516 |  16/31  | 15.12 | 8.59–33.70  |          41.8 |         126.7 |
| roberti  | 24 | t2   | bgspprc   |       2 |   1.153 |   1.098 |  28/31  |       |             |         106.3 |         862.3 |
| roberti  | 24 | t2   | PWDefault |       2 |   7.361 |   7.298 |  25/31  |  6.34 | 4.51–11.16  |          46.9 |         210.8 |
| roberti  | 24 | t2   | PWBucket  |       2 |  18.635 |  18.516 |  16/31  | 16.03 | 9.49–37.34  |          41.8 |         126.7 |
| rcspp    |  8 | par  | bgspprc   |      30 |   0.058 |   0.050 |  56/56  |       |             |          17.9 |          52.8 |
| rcspp    |  8 | par  | PWDefault |       2 |   0.063 |   0.046 |  56/56  |  1.08 | 0.73–1.41   |           9.9 |          62.4 |
| rcspp    |  8 | par  | PWBucket  |       2 |   0.076 |   0.060 |  56/56  |  1.27 | 0.87–1.88   |           9.7 |          38.7 |
| rcspp    |  8 | t2   | bgspprc   |       2 |   0.054 |   0.045 |  56/56  |       |             |          19.2 |          54.6 |
| rcspp    |  8 | t2   | PWDefault |       2 |   0.063 |   0.046 |  56/56  |  1.15 | 0.78–1.51   |           9.9 |          62.4 |
| rcspp    |  8 | t2   | PWBucket  |       2 |   0.076 |   0.060 |  56/56  |  1.36 | 0.92–1.88   |           9.7 |          38.7 |
| rcspp    | 24 | par  | bgspprc   |      30 |   0.112 |   0.091 |  56/56  |       |             |          20.6 |         165.4 |
| rcspp    | 24 | par  | PWDefault |       2 |   0.140 |   0.099 |  52/56  |  1.23 | 0.76–1.89   |          12.7 |         186.4 |
| rcspp    | 24 | par  | PWBucket  |       2 |   0.183 |   0.139 |  52/56  |  1.58 | 0.90–2.48   |          12.1 |         106.1 |
| rcspp    | 24 | t2   | bgspprc   |       2 |   0.108 |   0.086 |  56/56  |       |             |          22.0 |         167.9 |
| rcspp    | 24 | t2   | PWDefault |       2 |   0.140 |   0.099 |  52/56  |  1.28 | 0.78–1.95   |          12.7 |         186.4 |
| rcspp    | 24 | t2   | PWBucket  |       2 |   0.183 |   0.139 |  52/56  |  1.64 | 0.94–2.67   |          12.1 |         106.1 |

G-n262-k25-316 is left out at ng 8 and 24: with the ng sets of these runs, ranked by
reduced cost, its ng-relaxation has no finite optimum for any solver to find. A cycle of
negative cost uses no capacity, and a path may repeat it without end.
<!-- compute_means: end -->

Twelve nodes of G-n262-k25-316 have zero demand, and two of them, 254 and 258,
form a cycle of reduced cost -3001 that uses no capacity. The ng sets rank
neighbours by reduced cost, and at ng 8 and 24 neither node is in the other's,
so each lap makes a path cheaper. The elementary problem has an optimum, and so
has the relaxation with sets ranked by distance (`--ng-metric distance`), which
bgspprc solves at ng 8 and 24.

## Parallel pull labelling

The 56 Solomon RCSPP instances, bgspprc on 30 threads. The `paper` rows are
quoted, not rerun: the `all_s` times (parallel, bidirectional and vectorised
pull labelling) of
[Petersen and Spoorendonk (2025)](https://arxiv.org/abs/2511.01397), §6, on the
same machine with 32 threads, but with another build and their own timer. That
difference is in every pair, so the table gives no per-instance ratios. A quoted
time above 120 s counts as unsolved, at 120 s.

<!-- compute_means: coverage -->
<!-- compute_means: end -->

<!-- compute_means: rcspp -->
| ng | solver   |    sgm (s) |    geo (s) |   mean (s) |    solved |
|---:|----------|-----------:|-----------:|-----------:|----------:|
|  8 | bgspprc  |  **0.058** |  **0.050** |  **0.144** | **56/56** |
|  8 | paper    |      0.063 |      0.053 |      0.406 | **56/56** |
| 16 | bgspprc  |  **0.085** |  **0.070** |  **0.753** | **56/56** |
| 16 | paper    |      0.106 |      0.086 |      3.010 | **56/56** |
| 24 | bgspprc  |  **0.112** |  **0.091** |  **2.817** | **56/56** |
| 24 | paper    |      0.136 |      0.108 |      9.123 |     53/56 |
<!-- compute_means: end -->

## Reproduce

```bash
# PathWyse 1.1.0 table, as on the README, and in full
python3 benchmarks/compute_means.py pathwyse11-summary
python3 benchmarks/compute_means.py pathwyse11
# PathWyse and bgspprc times and costs per instance, as CSV
python3 benchmarks/compute_means.py pathwyse11 --rows
# Parallel pull labelling table
python3 benchmarks/compute_means.py rcspp
# Check every marked table and claim on the README and this page
python3 benchmarks/compute_means.py --check README.md docs/results.md
# Rewrite them from the CSVs after a rerun
python3 benchmarks/compute_means.py --write README.md docs/results.md
# Fetch the benchmark instances (once)
benchmarks/fetch_instances.sh
# Rerun both comparisons, job by job (hours): status lists the jobs
python3 benchmarks/run_comparison.py --out DIR status
```
