# Results

- **Instances**: 45 spprclib (`.sppcc`), 31 Roberti (`.vrp`) and 56
  Solomon RCSPP (`.graph`), from
  [rcspp-dataset](https://github.com/spoorendonk/rcspp-dataset); 120 s
  per instance. The PathWyse table runs spprclib and Roberti at ng = 8 and
  24, less any instance that a note under it names, the pull labelling
  table rcspp at ng = 8, 16 and 24. Every Roberti row
  here predates [#303](https://github.com/spoorendonk/bucket-graph-spprc/issues/303):
  it is on unrounded distances, where the files' `EUC_2D` and bgspprc now
  round them to the nearest integer.
- **Machine**: a 16-core desktop (AMD Ryzen 9 3950X, 32 threads, 128 GB).
- **Code**: the PathWyse table is bgspprc at
  [c629c6d](https://github.com/spoorendonk/bucket-graph-spprc/commit/c629c6d),
  run 2026-12-08 at its CLI defaults (ξ = 100, the midpoint fixed in the
  middle, a symmetric backward stopping rule), against PathWyse 1.1.0. The
  pull labelling table is v0.2.0's CSV, at v0.2.0's CLI defaults (per-vertex
  steps for `.graph`, now `--auto-steps`, and a moving midpoint), the default
  build (`para_bidir_vec`) on a 32-thread pool.
- **Metric**: sgm, the shifted geometric mean of the times, shift 1 s, a
  timeout counted as 120 s; mean, their arithmetic mean; a lead is
  (slower sgm + 1) / (faster sgm + 1). In the PathWyse table a label-capped
  or crashed solve counts as unsolved; elsewhere it, and in every table a
  failed run of the harness, is left out, of every solver on that instance.
  Bold marks the best sgm and solved
  count in each row of the README's PathWyse table, and the best sgm, mean
  and solved count per ng of the pull labelling table; all of them on a tie.
- **PathWyse pairs**: ratio = the sgm of the per-instance ratios
  (PathWyse time + 1) / (bgspprc time + 1), which equals
  (PathWyse sgm + 1) / (bgspprc sgm + 1), above 1 where bgspprc is faster;
  q1–q3 is the interquartile range of those per-instance ratios. Each cell
  ran once, unpinned: the two-thread runs leave most cores idle, so boost
  clocks favour them over the 32-thread line.

## Known issues

- v0.3.0: none known beyond rounding: a negative cycle can still be missed if it gains, per lap, under 32 ulps of the path cost (dominance, #247) or under 2 |SCC| machine epsilons of the costs involved, at most 1e-9 (completion bounds, #245; see the [CHANGELOG](https://github.com/spoorendonk/bucket-graph-spprc/blob/main/CHANGELOG.md)).
- v0.2.0 can miss or misprice paths, for example by pricing at the base costs once its bucket arcs are rebuilt, and lacks the rank-1 cut API this site documents: use v0.3.0. Its issues and workarounds: [CHANGELOG](https://github.com/spoorendonk/bucket-graph-spprc/blob/main/CHANGELOG.md#known-issues-in-020).

## PathWyse

[PathWyse 1.1.0](https://github.com/idea-idsia/pathwyse/releases/tag/1.1.0)
(Salani, Basso and Giuffrida), unpatched, both its algorithms: PWDefault and
PWBucket, each with `parallel = 1`, its forward and backward searches on two
threads. Configured to the same pure ng-relaxation as bgspprc (2-cycle
elimination and DSSR off) and reading bgspprc's own ng sets; `.graph` left
out; ng = 8 and 24. Two bgspprc lines are compared with the same PathWyse
runs: `par`, `para_bidir_vec` on every hardware thread (32), and `t2`, the
same on two threads, which the README shows. The setup in full:
[benchmarks/README.md](https://github.com/spoorendonk/bucket-graph-spprc/blob/main/benchmarks/README.md#pathwyse-110-comparison).

On cost, <!-- compute_means: pathwyse11-agreement -->bgspprc and PathWyse agree in all 560 comparisons (instance, ng, line, algorithm) where both found an optimum<!-- compute_means: end -->;
where no route has a negative cost bgspprc returns none, and PathWyse its
cheapest, which counts as agreeing. A solver's own failure counts
as unsolved at 120 s, like a timeout. A failure of the harness (a missing
binary, an unparsed log) would leave the instance out for every solver, named
on stderr.

The table leaves out the spprclib instance G-n262-k25-316 at each ng where no
solver solved it, because its ng-relaxation with these sets has no finite
optimum. Twelve of its nodes
have zero demand: they are depots that the CVRP file G-n262-k25 lists among
the customers. Two of them, 254 and 258, are close together, and the cycle
254 → 258 → 254 has reduced cost -3001 and uses no capacity. The sets rank
neighbours by reduced cost, not distance, and at ng 8 and 24 neither of the two
is in the other's, so a path may repeat the cycle without end, and each lap
makes it cheaper. The elementary problem, which visits each at most once, does
have an optimum. So has the ng-relaxation with sets ranked by distance
(`--ng-metric distance`), and bgspprc finds that relaxation's optimum at ng 8
and 24 with its default label cap. In the runs of 2026-12-08 bgspprc's label cap cut its
solve, PWBucket crashed (SIGFPE) and PWDefault timed out; whether the cycle is
what stopped PathWyse was not checked. The CSVs keep the rows.

<!-- compute_means: pathwyse11 -->
| set      | ng | line | solver    | threads | sgm (s) | solved | ratio | q1–q3       |
|----------|---:|------|-----------|--------:|--------:|-------:|------:|-------------|
| spprclib |  8 | par  | bgspprc   |     all |   0.104 |  44/44  |       |             |
| spprclib |  8 | par  | PWDefault |       2 |   0.357 |  44/44  |  1.23 | 0.99–1.06   |
| spprclib |  8 | par  | PWBucket  |       2 |   0.127 |  44/44  |  1.02 | 0.99–1.00   |
| spprclib |  8 | t2   | bgspprc   |       2 |   0.123 |  44/44  |       |             |
| spprclib |  8 | t2   | PWDefault |       2 |   0.357 |  44/44  |  1.21 | 0.98–1.04   |
| spprclib |  8 | t2   | PWBucket  |       2 |   0.127 |  44/44  |  1.00 | 0.98–0.99   |
| spprclib | 24 | par  | bgspprc   |     all |   0.558 |  44/44  |       |             |
| spprclib | 24 | par  | PWDefault |       2 |   3.250 |  39/44  |  2.73 | 1.13–6.86   |
| spprclib | 24 | par  | PWBucket  |       2 |   1.954 |  43/44  |  1.90 | 1.16–2.61   |
| spprclib | 24 | t2   | bgspprc   |       2 |   0.582 |  44/44  |       |             |
| spprclib | 24 | t2   | PWDefault |       2 |   3.250 |  39/44  |  2.69 | 1.12–6.68   |
| spprclib | 24 | t2   | PWBucket  |       2 |   1.954 |  43/44  |  1.87 | 1.12–2.43   |
| roberti  |  8 | par  | bgspprc   |     all |   0.206 |  31/31  |       |             |
| roberti  |  8 | par  | PWDefault |       2 |   0.521 |  31/31  |  1.26 | 0.99–1.27   |
| roberti  |  8 | par  | PWBucket  |       2 |   0.396 |  31/31  |  1.16 | 0.99–1.22   |
| roberti  |  8 | t2   | bgspprc   |       2 |   0.245 |  31/31  |       |             |
| roberti  |  8 | t2   | PWDefault |       2 |   0.521 |  31/31  |  1.22 | 0.98–1.22   |
| roberti  |  8 | t2   | PWBucket  |       2 |   0.396 |  31/31  |  1.12 | 0.98–1.15   |
| roberti  | 24 | par  | bgspprc   |     all |   2.553 |  28/31  |       |             |
| roberti  | 24 | par  | PWDefault |       2 |   9.078 |  26/31  |  2.84 | 1.40–6.18   |
| roberti  | 24 | par  | PWBucket  |       2 |  18.905 |  22/31  |  5.60 | 1.93–15.61  |
| roberti  | 24 | t2   | bgspprc   |       2 |   2.589 |  28/31  |       |             |
| roberti  | 24 | t2   | PWDefault |       2 |   9.078 |  26/31  |  2.81 | 1.38–6.36   |
| roberti  | 24 | t2   | PWBucket  |       2 |  18.905 |  22/31  |  5.55 | 1.90–15.13  |

G-n262-k25-316 is left out at ng 8 and 24: with the ng sets of these runs, ranked by
reduced cost, its ng-relaxation has no finite optimum for any solver to find. A cycle of
negative cost uses no capacity, and a path may repeat it without end.
<!-- compute_means: end -->

These numbers replace the PathWyse 0.2.0 comparison against bgspprc v0.2.0
(both on one machine, PathWyse on one thread), which `compute_means.py
summary` still prints from `benchmarks/pathwyse.csv`.

## Parallel pull labelling

The 56 Solomon RCSPP instances, 120 s. The `paper` rows are quoted: they
summarize the per-instance `all_s` times (parallel, bidirectional and
vectorised pull labelling) published by
[Petersen and Spoorendonk (2025)](https://arxiv.org/abs/2511.01397), §6, on
the same machine with 32 threads and a 120 s limit, but from other code, a
build and a date of their own; not rerun here. Unlike the PathWyse table,
this one has no per-instance ratios or their spread: that difference between
the setups is in every pair, and a spread over the instances does not cover
it. The `bgspprc` rows were measured on the CLI's old `.graph` grid, up to
thousands of buckets per vertex, and with capacity as the first resource, the
one the bidirectional search splits on; it now takes the library's ξ = 100
([#289](https://github.com/spoorendonk/bucket-graph-spprc/issues/289)), time
first ([#291](https://github.com/spoorendonk/bucket-graph-spprc/issues/291)) and
eager dominance
([#294](https://github.com/spoorendonk/bucket-graph-spprc/issues/294)), which
these rows do not show.

<!-- compute_means: coverage -->
<!-- compute_means: end -->

<!-- compute_means: rcspp -->
| ng | solver   |    sgm (s) |   mean (s) |    solved |
|---:|----------|-----------:|-----------:|----------:|
|  8 | bgspprc  |      1.884 |      5.640 | **56/56** |
|  8 | paper    |  **0.203** |  **0.406** | **56/56** |
| 16 | bgspprc  |      2.200 |      8.783 | **56/56** |
| 16 | paper    |  **0.526** |  **3.010** | **56/56** |
| 24 | bgspprc  |      2.588 |     15.433 |     52/56 |
| 24 | paper    |  **0.873** |  **9.123** | **53/56** |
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
# Rerun bgspprc, every mode, set and ng (hours), into a CSV of its own: the
# committed one has its rcspp rows with capacity first, and the two do not mix
BGSPPRC_CSV=$PWD/rerun.csv benchmarks/regen_all_modes.sh
```

The PathWyse 1.1.0 rerun (bgspprc's two lines, then both PathWyse
algorithms) is in
[benchmarks/README.md](https://github.com/spoorendonk/bucket-graph-spprc/blob/main/benchmarks/README.md#pathwyse-110-comparison).
