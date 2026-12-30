# Results

- **Instances**: 45 spprclib (`.sppcc`), 31 Roberti (`.vrp`) and 56 Solomon
  RCSPP (`.graph`), from
  [rcspp-dataset](https://github.com/spoorendonk/rcspp-dataset), less any that
  a note under a table names; 120 s per solve.
- **Machine**: a 16-core desktop (AMD Ryzen 9 3950X, 32 threads, 128 GB).
  Two-thread runs are pinned to two cores; bgspprc's default, every thread it
  may use, is 30 here.
- **Code**: bgspprc v0.3.0 at its CLI defaults and PathWyse 1.1.0, both built
  with GCC 15.2 and `-O3 -march=native -flto`. Every bgspprc row was measured at
  commit [7acaf7d](https://github.com/spoorendonk/bucket-graph-spprc/commit/7acaf7d),
  on 2026-12-29 and 30. The build has no rank-1 cuts (`BGSPPRC_R1C_WORDS` empty)
  except for [VRPSolver's pricing problems](#vrpsolvers-pricing-problems), and
  the local remap for the ng sets (`BGSPPRC_NG_WORDS=0`, the default) except for
  the prize-collecting instances, which take global sets of two words (`=2`).
- **Kernels**: bgspprc ran on Linux 7.0.0-56. PathWyse has not changed and was
  not run again: its rows are those of 2026-12-24 to 27, on Linux 7.0.0-48 but
  for the 600 s runs of the prize-collecting instances, on 7.0.0-56. An unchanged
  bgspprc was 1.5 % to 3.3 % faster on the later kernel (geometric means over 16
  and 21 instances,
  [#378](https://github.com/spoorendonk/bucket-graph-spprc/issues/378#issuecomment-8171068775)),
  so the ratios may favour bgspprc by about that much.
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
  0.01); of a labelling direction to the default, (its sgm + 0.01) / (the
  default's sgm + 0.01).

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

- **Speed**: on two threads, bgspprc is <!-- compute_means: pathwyse11-claim -->1.09×–27.67× faster than PathWyse 1.1.0 in every cell and solves at least as many instances in each<!-- compute_means: end -->.
- **Memory**: on two threads, bgspprc <!-- compute_means: pathwyse11-memory-claim -->uses 1.19×–2.25× the peak memory of PathWyse 1.1.0 in every cell<!-- compute_means: end -->, by geometric mean.
- **Threads**: bgspprc's 30 threads are <!-- compute_means: pathwyse11-threads-claim -->1.05×–1.16× slower than two at every set and ng<!-- compute_means: end -->.
- **Costs**: on spprclib and Roberti, <!-- compute_means: pathwyse11-agreement -->bgspprc and PathWyse agree in all 542 comparisons (instance, ng, line, algorithm) where both found an optimum<!-- compute_means: end -->; <!-- compute_means: pathwyse11-agreement-rcspp -->of the 432 comparisons (instance, ng, line, algorithm) on rcspp that both solved, 344 have equal costs, 88 confirm that no path has a negative cost, and 0 disagree<!-- compute_means: end -->. Where no path has a negative cost bgspprc returns none and PathWyse its cheapest, which counts as agreeing. On nearly all of rcspp the optimum is 0 but for rounding, so equal costs there show little.

<!-- compute_means: pathwyse11 -->
| set      | ng | line | solver    | threads | sgm (s) | geo (s) | solved | ratio | q1–q3       | mem geo (MiB) | mem max (MiB) |
|----------|---:|------|-----------|--------:|--------:|--------:|-------:|------:|-------------|--------------:|--------------:|
| spprclib |  8 | par  | bgspprc   |      30 |   0.039 |   0.035 |  44/44  |       |             |          16.9 |          64.8 |
| spprclib |  8 | par  | PWDefault |       2 |   0.082 |   0.066 |  44/44  |  1.88 | 1.03–2.42   |          11.5 |         123.8 |
| spprclib |  8 | par  | PWBucket  |       2 |   0.036 |   0.029 |  44/44  |  0.94 | 0.76–1.05   |           9.0 |          25.6 |
| spprclib |  8 | t2   | bgspprc   |       2 |   0.032 |   0.028 |  44/44  |       |             |          17.5 |          67.0 |
| spprclib |  8 | t2   | PWDefault |       2 |   0.082 |   0.066 |  44/44  |  2.18 | 1.15–2.75   |          11.5 |         123.8 |
| spprclib |  8 | t2   | PWBucket  |       2 |   0.036 |   0.029 |  44/44  |  1.09 | 0.91–1.19   |           9.0 |          25.6 |
| spprclib | 24 | par  | bgspprc   |      30 |   0.120 |   0.103 |  44/44  |       |             |          29.4 |         325.7 |
| spprclib | 24 | par  | PWDefault |       2 |   1.419 |   1.332 |  39/44  | 11.03 | 5.71–27.98  |          25.1 |         200.3 |
| spprclib | 24 | par  | PWBucket  |       2 |   0.848 |   0.787 |  41/44  |  6.62 | 3.82–12.93  |          20.4 |         221.4 |
| spprclib | 24 | t2   | bgspprc   |       2 |   0.107 |   0.089 |  44/44  |       |             |          29.9 |         326.5 |
| spprclib | 24 | t2   | PWDefault |       2 |   1.419 |   1.332 |  39/44  | 12.27 | 6.43–28.97  |          25.1 |         200.3 |
| spprclib | 24 | t2   | PWBucket  |       2 |   0.848 |   0.787 |  41/44  |  7.36 | 4.42–14.89  |          20.4 |         221.4 |
| roberti  |  8 | par  | bgspprc   |      30 |   0.083 |   0.078 |  31/31  |       |             |          26.4 |          72.1 |
| roberti  |  8 | par  | PWDefault |       2 |   0.196 |   0.180 |  31/31  |  2.21 | 1.25–2.84   |          13.5 |         127.6 |
| roberti  |  8 | par  | PWBucket  |       2 |   0.171 |   0.157 |  31/31  |  1.94 | 1.27–2.31   |          12.0 |          63.9 |
| roberti  |  8 | t2   | bgspprc   |       2 |   0.075 |   0.069 |  31/31  |       |             |          27.0 |          73.7 |
| roberti  |  8 | t2   | PWDefault |       2 |   0.196 |   0.180 |  31/31  |  2.43 | 1.38–3.01   |          13.5 |         127.6 |
| roberti  |  8 | t2   | PWBucket  |       2 |   0.171 |   0.157 |  31/31  |  2.14 | 1.42–2.39   |          12.0 |          63.9 |
| roberti  | 24 | par  | bgspprc   |      30 |   0.709 |   0.657 |  28/31  |       |             |          87.3 |        1680.5 |
| roberti  | 24 | par  | PWDefault |       2 |   7.361 |   7.298 |  25/31  | 10.25 | 7.02–18.56  |          46.9 |         210.8 |
| roberti  | 24 | par  | PWBucket  |       2 |  18.635 |  18.516 |  16/31  | 25.92 | 15.79–65.91 |          41.8 |         126.7 |
| roberti  | 24 | t2   | bgspprc   |       2 |   0.664 |   0.603 |  28/31  |       |             |          88.0 |        1638.2 |
| roberti  | 24 | t2   | PWDefault |       2 |   7.361 |   7.298 |  25/31  | 10.94 | 7.57–20.42  |          46.9 |         210.8 |
| roberti  | 24 | t2   | PWBucket  |       2 |  18.635 |  18.516 |  16/31  | 27.67 | 16.90–70.00 |          41.8 |         126.7 |
| rcspp    |  8 | par  | bgspprc   |      30 |   0.045 |   0.038 |  56/56  |       |             |          13.6 |          43.7 |
| rcspp    |  8 | par  | PWDefault |       2 |   0.063 |   0.046 |  56/56  |  1.33 | 0.80–1.77   |           9.9 |          62.4 |
| rcspp    |  8 | par  | PWBucket  |       2 |   0.076 |   0.060 |  56/56  |  1.56 | 0.97–2.21   |           9.7 |          38.7 |
| rcspp    |  8 | t2   | bgspprc   |       2 |   0.040 |   0.033 |  56/56  |       |             |          13.7 |          43.3 |
| rcspp    |  8 | t2   | PWDefault |       2 |   0.063 |   0.046 |  56/56  |  1.45 | 0.93–1.87   |           9.9 |          62.4 |
| rcspp    |  8 | t2   | PWBucket  |       2 |   0.076 |   0.060 |  56/56  |  1.71 | 1.07–2.38   |           9.7 |          38.7 |
| rcspp    | 24 | par  | bgspprc   |      30 |   0.078 |   0.061 |  56/56  |       |             |          17.0 |         200.9 |
| rcspp    | 24 | par  | PWDefault |       2 |   0.140 |   0.099 |  52/56  |  1.72 | 0.90–2.53   |          12.7 |         186.4 |
| rcspp    | 24 | par  | PWBucket  |       2 |   0.183 |   0.139 |  52/56  |  2.20 | 1.07–3.37   |          12.1 |         106.1 |
| rcspp    | 24 | t2   | bgspprc   |       2 |   0.073 |   0.056 |  56/56  |       |             |          17.2 |         199.0 |
| rcspp    | 24 | t2   | PWDefault |       2 |   0.140 |   0.099 |  52/56  |  1.81 | 0.96–2.59   |          12.7 |         186.4 |
| rcspp    | 24 | t2   | PWBucket  |       2 |   0.183 |   0.139 |  52/56  |  2.32 | 1.12–3.90   |          12.1 |         106.1 |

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

## Prize-collecting instances

The 96 instances of Basso, Minoli and Salani
([doi:10.5281/zenodo.22097942](https://doi.org/10.5281/zenodo.22097942),
CC BY 4.0): graphs of 50 or 100 nodes with no positive arc cost, a capacity,
a limit on the nodes of a path and, in half of them, time windows. Unlike in the
section above, both solvers prove optima of the elementary problem, each by its
own method:

- **bgspprc** grows its ng sets until the best path is elementary: `--ng 8
  --dynamic-ng --dynamic-ng-cutoff` on two-word ng sets. Of the capacity and the
  node limit, the one that allows fewer nodes on a path is the first main
  resource. `t2` is on two threads, `par` on 30.
- **PathWyse 1.1.0** runs PWBucket with DSSR on two threads, with the settings
  published with the instances but for the join: `bucket_node` in place of
  `ordered`, as it was faster on all 12 instances of a
  [rough comparison](https://github.com/spoorendonk/bucket-graph-spprc/issues/340),
  one run each on a shared machine.

An instance the warm-up did not prove in 120 s runs once more, not three times.
What `t2` and `PWBucket` leave unproven then gets one run of 600 s, which counts
in no mean. Here sgm is shifted by 0.1 s, and the means of the times are only over
the instances that both prove.

PathWyse's runs at 120 s are on an earlier kernel than its runs at 600 s and than
all of bgspprc's (see the top of this page). All times and memory peaks are from
the runs at 120 s.

- **Proofs and speed**: on two threads each, <!-- compute_means: prize-collecting-claim -->bgspprc proves 88 of the 96 optima in 120 s and PathWyse 86; with 600 s, 91 and 88. On the 86 that both prove in 120 s, the mean times (geometric, shifted by 0.1 s) are 0.314 s and 0.708 s<!-- compute_means: end -->.
- **No second solver**: three of bgspprc's optima at 600 s are proven by us and not confirmed by a second solver, neither in PathWyse's runs here nor in the record: `Loggi-n1001-k31.vrp-n50-c40-nl18-tw0` (-68346), `Loggi-n601-k19.vrp-n100-c40-nl18-tw0` (-82997) and `Loggi-n601-k42.vrp-n50-c40-nl18-tw0` (-71123). Their paths, in [prize_collecting_optima.csv](https://github.com/spoorendonk/bucket-graph-spprc/blob/main/benchmarks/prize_collecting_optima.csv), are checked to be feasible and of that cost, which does not show that they are optimal.
- **By class**, over the instances that both prove in 120 s, `t2` against `PWBucket` by sgm is <!-- compute_means: prize-collecting-class-claim -->faster without time windows, with time windows, at node limit 8, at capacity 25, at capacity 40, at size 50, at size 100; not faster at node limit 18<!-- compute_means: end -->.

<!-- compute_means: prize-collecting -->
Proven elementary optima:

| arm      | proven in 120 s | no windows | windows | proven in 600 s | no windows | windows | the others at 120 s |
|----------|----------------:|-----------:|--------:|----------------:|-----------:|--------:|--------------------:|
| t2       |           88/96 |      40/48 |   48/48 |           91/96 |      43/48 |   48/48 |           8 TIMEOUT |
| par      |           88/96 |      40/48 |   48/48 |                 |            |         |           8 TIMEOUT |
| PWBucket |           86/96 |      38/48 |   48/48 |           88/96 |      40/48 |   48/48 |          10 TIMEOUT |

Times in seconds, geometric means shifted by 0.1 s and not:

| arm | rows both prove | time            | arm sgm 0.1 s | PWBucket | ratio | arm geo | PWBucket | ratio |
|-----|-----------------|-----------------|--------------:|---------:|------:|--------:|---------:|------:|
| t2  | 86              | setup and solve |         0.314 |    0.708 |  2.26 |   0.208 |    0.496 |  2.38 |
| t2  | 86              | wall            |         0.336 |    0.734 |  2.18 |   0.240 |    0.544 |  2.27 |
| par | 86              | setup and solve |         0.346 |    0.708 |  2.04 |   0.249 |    0.496 |  1.99 |
| par | 86              | wall            |         0.372 |    0.734 |  1.97 |   0.284 |    0.544 |  1.92 |

Instances proven within a factor of the faster arm's time:

| arms          | arm      | ≤ 1× | ≤ 2× | ≤ 5× | ≤ 10× | ≤ 100× | proven |
|---------------|----------|-----:|-----:|-----:|------:|-------:|-------:|
| t2, PWBucket  | t2       |  54% |  74% |  91% |   92% |    92% |    92% |
| t2, PWBucket  | PWBucket |  38% |  44% |  57% |   70% |    88% |    90% |
| par, PWBucket | par      |  54% |  71% |  90% |   92% |    92% |    92% |
| par, PWBucket | PWBucket |  38% |  48% |  62% |   72% |    89% |    90% |

Peak memory:

| arm      | geo MiB, 86 rows all prove | max of them | max of all |
|----------|---------------------------:|------------:|-----------:|
| t2       |                         28 |         167 |        415 |
| par      |                         36 |         393 |       1133 |
| PWBucket |                         19 |         130 |        195 |

By class, times shifted by 0.1 s:

| class        |     | instances | t2 proven | par proven | PWBucket proven | both | t2 sgm | PWBucket sgm |
|--------------|-----|----------:|----------:|-----------:|----------------:|-----:|-------:|-------------:|
| time windows | no  |        48 |        40 |         40 |              38 |   38 |  0.442 |        1.604 |
| time windows | yes |        48 |        48 |         48 |              48 |   48 |  0.234 |        0.348 |
| node limit   | 8   |        48 |        48 |         48 |              48 |   48 |  0.072 |        0.535 |
| node limit   | 18  |        48 |        40 |         40 |              38 |   38 |  1.149 |        0.995 |
| capacity     | 25  |        48 |        48 |         48 |              47 |   47 |  0.226 |        0.271 |
| capacity     | 40  |        48 |        40 |         40 |              39 |   39 |  0.451 |        1.966 |
| size         | 50  |        48 |        45 |         45 |              45 |   45 |  0.218 |        0.359 |
| size         | 100 |        48 |        43 |         43 |              41 |   41 |  0.452 |        1.404 |
<!-- compute_means: end -->

## VRPSolver's pricing problems

311 pricing problems from root-node runs of VRPSolver
([Pessoa et al. 2020](https://doi.org/10.1007/s10107-020-01523-z)) on 11 CVRP
instances of the X set
([Uchoa et al. 2017](https://doi.org/10.1016/j.ejor.2016.08.012)), with 119 to 297
customers: exact pricing calls only, 66 of them without cuts and 245 with up to
almost 900 of its limited-memory rank-1 cuts. VRPSolver prices by the bucket graph
labelling of Sadykov, Uchoa and Pessoa
([2021](https://doi.org/10.1287/trsc.2020.0985)), developed further in the
meta-solver of Sadykov et al.
([2026](https://inria.hal.science/hal-05486295v2)); the full references are on the
[method page](internals.md#references).

- **Same problem**: ng-route relaxation with the files' own neighbourhoods of 8,
  and only the bucket arcs that VRPSolver still had after its reduced cost
  fixing, on its bucket grid (`--threads 1 --symmetric --bucket-arcs
  --file-step`). A bucket that one of those arcs meets in part keeps it whole,
  and the join is not filtered by them; both only enlarge bgspprc's problem.
- **Same optimum**: bgspprc solves all 311 within 120 s, each to VRPSolver's best
  reduced cost.
- **Different machines, nothing scaled**: VRPSolver's times came with the files,
  taken by its authors on one core of an Intel Core i7-12800H. bgspprc ran
  pinned to one core of the AMD Ryzen 9 3950X, in a build with cut states of one
  to five words (`BGSPPRC_R1C_WORDS="1;2;3;4;5"`).
- **Different spans**: VRPSolver's time is its labelling call alone, bgspprc's is
  setup plus solve. The column "solve alone" leaves bgspprc's setup out.
- **Ratio**: unlike in the other sections, bgspprc's time over VRPSolver's, per
  file and without a shift: above 1 where bgspprc takes longer.

By geometric mean the two are about level. As the machines differ, no ratio here
shows that either code is faster, those with many cuts included. The files come
from 11 instances, so they are not independent of each other, and none has time
windows.

| group               | files | bgspprc sgm (s) | mean (s) | max (s) | VRPSolver sgm (s) | ratio | q1 / median / q3   | ratio, solve alone | labels created, geo | non-dominated, geo | peak MiB, median / max |
|---------------------|------:|----------------:|---------:|--------:|------------------:|------:|-------------------:|-------------------:|--------------------:|-------------------:|-----------------------:|
| all                 |   311 |           1.022 |    1.976 |   11.38 |             0.947 |  1.09 | 0.83 / 1.07 / 1.35 |               1.00 |            3.24e+06 |           2.67e+05 |               71 / 318 |
| no cuts             |    66 |           0.627 |    1.302 |    6.14 |             0.378 |  1.69 | 1.47 / 1.65 / 1.87 |               1.57 |            5.87e+06 |           1.05e+05 |                31 / 73 |
| vertex, 1–200       |    58 |           0.961 |    1.987 |    7.64 |             0.939 |  1.02 | 0.83 / 1.07 / 1.24 |               0.91 |            3.67e+06 |           3.40e+05 |              112 / 216 |
| vertex, 201–400     |    35 |           2.094 |    2.953 |    6.12 |             2.626 |  0.80 | 0.72 / 0.77 / 0.91 |               0.75 |            3.76e+06 |           4.96e+05 |              128 / 238 |
| vertex, over 400    |    20 |           1.636 |    2.000 |    4.17 |             2.410 |  0.68 | 0.62 / 0.68 / 0.71 |               0.66 |            2.06e+06 |           4.30e+05 |               86 / 204 |
| arc, 1–200          |    29 |           0.548 |    1.001 |    3.35 |             0.437 |  1.26 | 1.21 / 1.27 / 1.35 |               1.10 |            2.11e+06 |           2.43e+05 |               83 / 219 |
| arc, 201–400        |    48 |           0.880 |    2.027 |   11.38 |             0.825 |  1.07 | 0.97 / 1.05 / 1.19 |               0.94 |            2.05e+06 |           2.65e+05 |               71 / 263 |
| arc, over 400       |    55 |           1.651 |    2.611 |    6.98 |             1.785 |  0.92 | 0.82 / 0.88 / 1.09 |               0.87 |            2.80e+06 |           3.80e+05 |              123 / 318 |
| first call          |   105 |           1.049 |    2.051 |   11.38 |             1.008 |  1.05 | 0.83 / 1.02 / 1.28 |               0.96 |            3.27e+06 |           2.71e+05 |               71 / 318 |
| middle call         |   101 |           1.039 |    2.004 |    8.91 |             0.940 |  1.11 | 0.84 / 1.11 / 1.39 |               1.02 |            3.32e+06 |           2.68e+05 |               73 / 314 |
| last call           |   105 |           0.981 |    1.872 |    8.57 |             0.895 |  1.10 | 0.83 / 1.11 / 1.36 |               1.01 |            3.14e+06 |           2.62e+05 |               71 / 313 |

Groups are the cuts' memory type and number, then the call within a column
generation convergence. Labels are bgspprc's; VRPSolver's counts are not
available.

The files are not public; they are available on request. So the rows per file are
not in the repository, and `compute_means.py` neither makes nor checks this table:
it was grouped from the merged rows of `benchmarks/run_pricing_comparison.py`, and
recomputed from the single runs by a second script
([#278](https://github.com/spoorendonk/bucket-graph-spprc/issues/278#issuecomment-8211033146)).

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
|  8 | bgspprc  |  **0.045** |  **0.038** |  **0.101** | **56/56** |
|  8 | paper    |      0.063 |      0.053 |      0.406 | **56/56** |
| 16 | bgspprc  |  **0.063** |  **0.050** |  **0.342** | **56/56** |
| 16 | paper    |      0.106 |      0.086 |      3.010 | **56/56** |
| 24 | bgspprc  |  **0.078** |  **0.061** |  **0.921** | **56/56** |
| 24 | paper    |      0.136 |      0.108 |      9.123 |     53/56 |
<!-- compute_means: end -->

## Labelling direction and SIMD

Three ways to label, each in the solver with SIMD and in the one without
(`bgspprc-solve-nosimd`), all six from one build of the code at the top of this
page:

- `mono`: forward labels only, on one thread (`--mono --threads 1`);
- `bidir`: both directions, one after the other, on one thread
  (`--no-parallel-bidir --threads 1`);
- `para_bidir`: both directions at once, on 30 threads. With SIMD this is the
  default.

The one-thread runs are pinned to one core. scalar / SIMD is the geometric mean
of the per-instance (time without SIMD + 0.01) / (time with SIMD + 0.01), above 1
where SIMD is faster. A solve that stops at the label cap is unsolved and counts
as 120 s, as one that times out; none reached the memory limit of 64 GB. mem geo
is over the instances that all six solve.

- **Direction**: <!-- compute_means: mode-ablation-claim -->the default has the smallest sgm of the six on 9 of the 9 cells (set, ng); with SIMD, the ratio to it is 1.21–2.41 for `mono` and 1.19–1.42 for `bidir`<!-- compute_means: end -->.
- **SIMD**: <!-- compute_means: mode-ablation-simd-claim -->scalar / SIMD is 1.03–1.23 for `mono`, 1.00–1.16 for `bidir` and 1.01–1.19 for `para_bidir`<!-- compute_means: end --> over the lines of the tables, without rank-1 cuts.

The ablation in the paper on this solver is on another configuration: its `mono`
and `bidir` rows kept the thread pool.

### spprclib

<!-- compute_means: mode-ablation-spprclib -->
| ng | direction  | threads | scalar sgm (s) | SIMD sgm (s) | scalar / SIMD | scalar solved | SIMD solved | SIMD mem geo (MiB) |
|----|------------|--------:|---------------:|-------------:|--------------:|--------------:|------------:|-------------------:|
| 8  | mono       |       1 |          0.053 |        0.051 |          1.03 |         44/44 |       44/44 |               15.7 |
| 8  | bidir      |       1 |          0.056 |        0.056 |          1.00 |         44/44 |       44/44 |               17.9 |
| 8  | para_bidir |      30 |          0.041 |    **0.040** |          1.01 |         44/44 |       44/44 |               17.0 |
| 16 | mono       |       1 |          0.136 |        0.122 |          1.10 |         44/44 |       44/44 |               22.7 |
| 16 | bidir      |       1 |          0.095 |        0.090 |          1.05 |         44/44 |       44/44 |               21.8 |
| 16 | para_bidir |      30 |          0.072 |    **0.067** |          1.06 |         44/44 |       44/44 |               21.1 |
| 24 | mono       |       1 |          0.365 |        0.310 |          1.17 |         44/44 |       44/44 |               38.1 |
| 24 | bidir      |       1 |          0.170 |        0.156 |          1.08 |         44/44 |       44/44 |               29.4 |
| 24 | para_bidir |      30 |          0.132 |    **0.123** |          1.07 |         44/44 |       44/44 |               29.3 |

G-n262-k25-316 is left out at ng 8, 16 and 24: with the ng sets of these runs, ranked by
reduced cost, its ng-relaxation has no finite optimum for any solver to find. A cycle of
negative cost uses no capacity, and a path may repeat it without end.
<!-- compute_means: end -->

### Roberti

<!-- compute_means: mode-ablation-roberti -->
| ng | direction  | threads | scalar sgm (s) | SIMD sgm (s) | scalar / SIMD | scalar solved | SIMD solved | SIMD mem geo (MiB) |
|----|------------|--------:|---------------:|-------------:|--------------:|--------------:|------------:|-------------------:|
| 8  | mono       |       1 |          0.116 |        0.110 |          1.05 |         31/31 |       31/31 |               23.3 |
| 8  | bidir      |       1 |          0.123 |        0.121 |          1.02 |         31/31 |       31/31 |               26.8 |
| 8  | para_bidir |      30 |          0.089 |    **0.082** |          1.07 |         31/31 |       31/31 |               26.2 |
| 16 | mono       |       1 |          0.503 |        0.416 |          1.20 |         29/31 |       31/31 |               37.4 |
| 16 | bidir      |       1 |          0.374 |        0.320 |          1.16 |         31/31 |       31/31 |               37.7 |
| 16 | para_bidir |      30 |          0.294 |    **0.245** |          1.19 |         31/31 |       31/31 |               39.5 |
| 24 | mono       |       1 |          1.470 |        1.191 |          1.23 |         28/31 |       28/31 |               63.7 |
| 24 | bidir      |       1 |          0.974 |        0.836 |          1.16 |         28/31 |       28/31 |               56.9 |
| 24 | para_bidir |      30 |          0.834 |    **0.703** |          1.18 |         28/31 |       28/31 |               63.8 |
<!-- compute_means: end -->

### Solomon RCSPP

<!-- compute_means: mode-ablation-rcspp -->
| ng | direction  | threads | scalar sgm (s) | SIMD sgm (s) | scalar / SIMD | scalar solved | SIMD solved | SIMD mem geo (MiB) |
|----|------------|--------:|---------------:|-------------:|--------------:|--------------:|------------:|-------------------:|
| 8  | mono       |       1 |          0.085 |        0.078 |          1.08 |         56/56 |       56/56 |               13.7 |
| 8  | bidir      |       1 |          0.069 |        0.066 |          1.05 |         56/56 |       56/56 |               14.1 |
| 8  | para_bidir |      30 |          0.048 |    **0.045** |          1.06 |         56/56 |       56/56 |               13.6 |
| 16 | mono       |       1 |          0.134 |        0.119 |          1.11 |         55/56 |       55/56 |               15.5 |
| 16 | bidir      |       1 |          0.096 |        0.088 |          1.08 |         56/56 |       56/56 |               15.4 |
| 16 | para_bidir |      30 |          0.071 |    **0.064** |          1.10 |         56/56 |       56/56 |               14.9 |
| 24 | mono       |       1 |          0.168 |        0.149 |          1.12 |         54/56 |       54/56 |               16.5 |
| 24 | bidir      |       1 |          0.121 |        0.108 |          1.11 |         56/56 |       56/56 |               16.2 |
| 24 | para_bidir |      30 |          0.091 |    **0.080** |          1.13 |         56/56 |       56/56 |               15.6 |
<!-- compute_means: end -->

## Arc elimination

Does eliminating bucket arcs at the root gap pay for itself over one more solve?
The Solomon RCSPP instances are the root pricing problems of a column generation
at convergence, where branch-cut-and-price eliminates arcs at the gap θ, the
optimal integer value less the root bound. Each run solves exactly (time T0),
eliminates at a gap (T_elim), and solves again **at the same costs** (T1). The
code, the build, the machine and the repetitions are those at the top of this
page.

- **Second solve**: with a root gap, <!-- compute_means: gap-elim-pay-claim -->T0/T1 is 0.98–1.02 over the table's lines with the means' shift and 1.03–1.15 without, and T_elim + T1 is 1.96–3.75 and 2.41–5.99 times T0; T_elim + T1 is below T0 on 0 of 1840 rows (instance, ng, gap, arm)<!-- compute_means: end -->.
- **Arcs removed**: with a root gap, per ng and gap, <!-- compute_means: gap-elim-shares-claim -->bound-based elimination removes a median of 1.2–4.9 % of the bucket arcs with jump arcs and 0.8–2.0 % without, label-based 21.9–26.3 % and 8.3–10.8 %<!-- compute_means: end -->.
- **Root gap 0**: on those instances, <!-- compute_means: gap-elim-zero-claim -->T0/T1 is 0.94–1.17 over the table's lines with the means' shift and 1.13–1.38 without, and T_elim + T1 is 0.94–3.69 and 0.81–4.87 times T0; T_elim + T1 is below T0 on 85 of 392 rows (instance, ng, gap, arm)<!-- compute_means: end -->.
- **Checks**: <!-- compute_means: gap-elim-status-claim -->all 2232 rows (instance, ng, gap, arm) finished within 120 s; each keeps the costs of one run, and in none of them the second solve ended at another cost than the first<!-- compute_means: end -->.

So over one more solve at the same costs and at this cutoff, with a root gap,
<!-- compute_means: gap-elim-verdict-claim -->elimination pays for itself on none of the table's 48 lines, by either mean<!-- compute_means: end -->.
At root gap 0, <!-- compute_means: gap-elim-zero-verdict-claim -->elimination pays for itself on 6 of the table's 24 lines, by either mean<!-- compute_means: end -->.
Those are the lines of bound-based elimination without jump arcs, where T_elim is
under 1 ms and T0 6 to 39 ms; four of the six are below T0 by the unshifted mean
alone. Not all of it need be elimination's doing: after
[bucket fixing](#bucket-fixing) the second solve of these instances is mostly
faster too by the unshifted mean, at equal counts of labels on nearly every row.
What it saves over later pricing calls, whose costs differ, was not measured.
A likely reason with a root gap, which was not checked: both solves only look for
paths of reduced cost below 1e-3 (`--theta 1e-3`), far under the gaps, and that
cutoff may already discard most of what elimination at the gap would remove.

The columns:

- **gap**: the share of θ eliminated at. The masters have no cuts, so 1/2 and 1/4
  stand in for a root bound that cuts have tightened. The instances with θ = 0
  are the lines of gap 0.
- **threads**: `par` is 30 threads, `t2` two, at gaps 1 and 0 only.
- **elimination**: `bound` uses the completion bounds, `label` the labels
  (`--eliminate-label-based`).
- **jump arcs**: `nojumps` is `--no-jump-arcs`, where elimination keeps the arcs
  that jump arcs would stand in for. It is not elimination without repair.
- **Times**: medians of three runs, without the setup; each cell is the geometric
  mean shifted by 0.1 s, then the one without a shift. The ratios are those of
  the means, so T0/T1 above 1 is a faster second solve, and (T_elim+T1)/T0 below
  1 an elimination that pays for itself at once.
- **Shares**: of the bucket arcs before elimination, the median over the
  instances and the range, in percent.
- **mem**: the peak memory of the whole run. **cost ≠**: the instances whose
  second solve ended at another cost than the first, in the run whose costs the
  row keeps. The benchmark driver checked this of every run, warm-ups included.

At ng 24 four instances are left out: C204, R204 and RC204 were taken before
their column generation converged, and R208 has no root bound at this ng.

<!-- compute_means: gap-elim -->
| ng | gap | threads | elimination | jump arcs | solved |          T0 (s) |      T_elim (s) |          T1 (s) |       T0/T1 | (T_elim+T1)/T0 |     % arcs elim. |     % jump arcs | mem geo (MiB) | mem max (MiB) | cost ≠ |
|----|-----|---------|-------------|-----------|-------:|----------------:|----------------:|----------------:|------------:|---------------:|-----------------:|----------------:|--------------:|--------------:|-------:|
| 8  | 1   | par     | bound       | jumps     |  40/40 | 0.0804 / 0.0448 | 0.1167 / 0.0737 | 0.0819 / 0.0437 | 0.98 / 1.03 |    2.21 / 2.65 |   1.2 (0.1–83.5) |  0.6 (0.0–15.3) |          20.1 |          74.1 |      0 |
| 8  | 1   | par     | bound       | nojumps   |  40/40 | 0.0818 / 0.0469 | 0.1144 / 0.0691 | 0.0814 / 0.0429 | 1.00 / 1.09 |    2.13 / 2.41 |   0.8 (0.0–83.1) |   0.0 (0.0–0.0) |          19.5 |          75.3 |      0 |
| 8  | 1   | par     | label       | jumps     |  40/40 | 0.0817 / 0.0459 | 0.2302 / 0.1750 | 0.0804 / 0.0412 | 1.02 / 1.11 |    3.50 / 4.81 |  21.9 (0.5–84.7) |  9.7 (0.5–21.7) |          27.6 |          85.5 |      0 |
| 8  | 1   | par     | label       | nojumps   |  40/40 | 0.0805 / 0.0450 | 0.2226 / 0.1689 | 0.0804 / 0.0415 | 1.00 / 1.08 |    3.46 / 4.78 |   8.3 (0.0–84.2) |   0.0 (0.0–0.0) |          25.1 |          85.5 |      0 |
| 8  | 1   | t2      | bound       | jumps     |  40/40 | 0.0713 / 0.0332 | 0.1092 / 0.0637 | 0.0711 / 0.0308 | 1.00 / 1.08 |    2.23 / 2.90 |   1.2 (0.1–83.5) |  0.6 (0.0–15.3) |          18.6 |          64.5 |      0 |
| 8  | 1   | t2      | bound       | nojumps   |  40/40 | 0.0710 / 0.0331 | 0.1059 / 0.0585 | 0.0708 / 0.0308 | 1.00 / 1.07 |    2.19 / 2.74 |   0.8 (0.0–83.1) |   0.0 (0.0–0.0) |          18.0 |          64.1 |      0 |
| 8  | 1   | t2      | label       | jumps     |  40/40 | 0.0712 / 0.0332 | 0.2199 / 0.1620 | 0.0707 / 0.0323 | 1.01 / 1.03 |    3.75 / 5.99 |  21.9 (0.5–84.7) |  9.7 (0.5–21.7) |          26.0 |          75.5 |      0 |
| 8  | 1   | t2      | label       | nojumps   |  40/40 | 0.0715 / 0.0336 | 0.2129 / 0.1546 | 0.0706 / 0.0319 | 1.01 / 1.05 |    3.63 / 5.69 |   8.3 (0.0–84.2) |   0.0 (0.0–0.0) |          23.5 |          74.2 |      0 |
| 8  | 1/2 | par     | bound       | jumps     |  40/40 | 0.0813 / 0.0458 | 0.1157 / 0.0702 | 0.0817 / 0.0424 | 1.00 / 1.08 |    2.16 / 2.48 |   1.2 (0.4–86.6) |  0.6 (0.0–15.6) |          20.0 |          74.1 |      0 |
| 8  | 1/2 | par     | bound       | nojumps   |  40/40 | 0.0806 / 0.0443 | 0.1125 / 0.0659 | 0.0817 / 0.0428 | 0.99 / 1.04 |    2.14 / 2.47 |   0.8 (0.0–86.3) |   0.0 (0.0–0.0) |          19.5 |          74.7 |      0 |
| 8  | 1/2 | par     | label       | jumps     |  40/40 | 0.0801 / 0.0450 | 0.1980 / 0.1540 | 0.0806 / 0.0412 | 0.99 / 1.09 |    3.20 / 4.46 |  24.7 (0.5–87.7) | 10.5 (0.5–21.9) |          27.8 |          87.4 |      0 |
| 8  | 1/2 | par     | label       | nojumps   |  40/40 | 0.0813 / 0.0459 | 0.1898 / 0.1451 | 0.0805 / 0.0412 | 1.01 / 1.12 |    3.05 / 4.16 |   8.8 (0.0–87.2) |   0.0 (0.0–0.0) |          24.9 |          85.9 |      0 |
| 8  | 1/4 | par     | bound       | jumps     |  40/40 | 0.0805 / 0.0445 | 0.1166 / 0.0729 | 0.0821 / 0.0430 | 0.98 / 1.03 |    2.20 / 2.63 |   1.2 (0.5–87.8) |  0.6 (0.0–15.7) |          20.3 |          75.9 |      0 |
| 8  | 1/4 | par     | bound       | nojumps   |  40/40 | 0.0810 / 0.0459 | 0.1134 / 0.0680 | 0.0822 / 0.0438 | 0.98 / 1.05 |    2.15 / 2.45 |   0.8 (0.0–87.5) |   0.0 (0.0–0.0) |          19.5 |          75.5 |      0 |
| 8  | 1/4 | par     | label       | jumps     |  40/40 | 0.0798 / 0.0441 | 0.1864 / 0.1437 | 0.0800 / 0.0406 | 1.00 / 1.09 |    3.07 / 4.30 |  25.0 (0.6–88.7) | 11.0 (0.4–21.9) |          27.9 |          88.5 |      0 |
| 8  | 1/4 | par     | label       | nojumps   |  40/40 | 0.0805 / 0.0445 | 0.1812 / 0.1400 | 0.0808 / 0.0415 | 1.00 / 1.07 |    2.98 / 4.20 |   8.9 (0.0–88.4) |   0.0 (0.0–0.0) |          25.0 |          85.7 |      0 |
| 8  | 0   | par     | bound       | jumps     |  16/16 | 0.0162 / 0.0099 | 0.0047 / 0.0021 | 0.0148 / 0.0078 | 1.10 / 1.27 |    1.20 / 1.21 |  18.8 (0.7–96.4) |  3.7 (0.0–35.8) |          12.1 |          22.3 |      0 |
| 8  | 0   | par     | bound       | nojumps   |  16/16 | 0.0164 / 0.0104 | 0.0005 / 0.0005 | 0.0150 / 0.0076 | 1.10 / 1.38 |    0.94 / 0.81 |  11.6 (0.6–96.4) |   0.0 (0.0–0.0) |          11.0 |          18.0 |      0 |
| 8  | 0   | par     | label       | jumps     |  16/16 | 0.0152 / 0.0099 | 0.0310 / 0.0228 | 0.0136 / 0.0072 | 1.11 / 1.38 |    2.89 / 3.35 | 37.5 (12.6–96.5) |  8.5 (0.0–38.3) |          16.0 |          34.0 |      0 |
| 8  | 0   | par     | label       | nojumps   |  16/16 | 0.0144 / 0.0094 | 0.0269 / 0.0201 | 0.0136 / 0.0073 | 1.05 / 1.30 |    2.76 / 3.20 |  28.7 (2.7–96.5) |   0.0 (0.0–0.0) |          14.2 |          26.8 |      0 |
| 8  | 0   | t2      | bound       | jumps     |  16/16 | 0.0106 / 0.0058 | 0.0045 / 0.0019 | 0.0099 / 0.0044 | 1.07 / 1.30 |    1.35 / 1.37 |  18.8 (0.7–96.4) |  3.7 (0.0–35.8) |          11.9 |          22.4 |      0 |
| 8  | 0   | t2      | bound       | nojumps   |  16/16 | 0.0105 / 0.0057 | 0.0008 / 0.0006 | 0.0100 / 0.0045 | 1.05 / 1.27 |    1.02 / 0.97 |  11.6 (0.6–96.4) |   0.0 (0.0–0.0) |          10.8 |          18.3 |      0 |
| 8  | 0   | t2      | label       | jumps     |  16/16 | 0.0105 / 0.0057 | 0.0285 / 0.0201 | 0.0111 / 0.0050 | 0.94 / 1.13 |    3.69 / 4.87 | 37.5 (12.6–96.5) |  8.5 (0.0–38.3) |          15.8 |          34.1 |      0 |
| 8  | 0   | t2      | label       | nojumps   |  16/16 | 0.0105 / 0.0059 | 0.0252 / 0.0187 | 0.0104 / 0.0048 | 1.01 / 1.23 |    3.30 / 4.39 |  28.7 (2.7–96.5) |   0.0 (0.0–0.0) |          14.1 |          28.0 |      0 |
| 16 | 1   | par     | bound       | jumps     |  40/40 | 0.1326 / 0.0616 | 0.1921 / 0.1059 | 0.1327 / 0.0573 | 1.00 / 1.08 |    2.07 / 2.67 |   2.4 (0.1–83.6) |  0.7 (0.0–16.7) |          23.4 |         181.1 |      0 |
| 16 | 1   | par     | bound       | nojumps   |  40/40 | 0.1328 / 0.0625 | 0.1871 / 0.0958 | 0.1321 / 0.0574 | 1.01 / 1.09 |    2.02 / 2.47 |   1.2 (0.0–83.2) |   0.0 (0.0–0.0) |          22.7 |         181.3 |      0 |
| 16 | 1   | par     | label       | jumps     |  40/40 | 0.1323 / 0.0612 | 0.3066 / 0.2210 | 0.1315 / 0.0555 | 1.01 / 1.10 |    2.93 / 4.65 |  22.8 (0.5–84.7) | 10.9 (0.4–22.5) |          31.2 |         195.6 |      0 |
| 16 | 1   | par     | label       | nojumps   |  40/40 | 0.1333 / 0.0629 | 0.2988 / 0.2106 | 0.1312 / 0.0556 | 1.02 / 1.13 |    2.85 / 4.35 |   8.9 (0.0–84.2) |   0.0 (0.0–0.0) |          28.4 |         191.4 |      0 |
| 16 | 1   | t2      | bound       | jumps     |  40/40 | 0.1228 / 0.0467 | 0.1836 / 0.0923 | 0.1220 / 0.0431 | 1.01 / 1.08 |    2.08 / 2.95 |   2.4 (0.1–83.6) |  0.7 (0.0–16.7) |          21.8 |         160.3 |      0 |
| 16 | 1   | t2      | bound       | nojumps   |  40/40 | 0.1221 / 0.0465 | 0.1792 / 0.0850 | 0.1218 / 0.0431 | 1.00 / 1.08 |    2.05 / 2.79 |   1.2 (0.0–83.2) |   0.0 (0.0–0.0) |          21.1 |         160.1 |      0 |
| 16 | 1   | t2      | label       | jumps     |  40/40 | 0.1223 / 0.0463 | 0.2961 / 0.2052 | 0.1211 / 0.0447 | 1.01 / 1.04 |    3.01 / 5.58 |  22.8 (0.5–84.7) | 10.9 (0.4–22.5) |          29.6 |         172.9 |      0 |
| 16 | 1   | t2      | label       | nojumps   |  40/40 | 0.1221 / 0.0463 | 0.2873 / 0.1958 | 0.1219 / 0.0450 | 1.00 / 1.03 |    2.95 / 5.38 |   8.9 (0.0–84.2) |   0.0 (0.0–0.0) |          26.8 |         170.1 |      0 |
| 16 | 1/2 | par     | bound       | jumps     |  40/40 | 0.1336 / 0.0617 | 0.1909 / 0.1032 | 0.1324 / 0.0565 | 1.01 / 1.09 |    2.04 / 2.61 |   2.7 (0.4–86.8) |  0.7 (0.0–17.0) |          23.6 |         183.5 |      0 |
| 16 | 1/2 | par     | bound       | nojumps   |  40/40 | 0.1339 / 0.0640 | 0.1867 / 0.0964 | 0.1326 / 0.0578 | 1.01 / 1.11 |    2.01 / 2.43 |   1.2 (0.0–86.5) |   0.0 (0.0–0.0) |          22.6 |         184.6 |      0 |
| 16 | 1/2 | par     | label       | jumps     |  40/40 | 0.1308 / 0.0601 | 0.2821 / 0.2010 | 0.1308 / 0.0545 | 1.00 / 1.10 |    2.78 / 4.38 |  25.2 (0.6–87.9) | 11.6 (0.5–22.7) |          31.6 |         197.4 |      0 |
| 16 | 1/2 | par     | label       | nojumps   |  40/40 | 0.1320 / 0.0602 | 0.2725 / 0.1897 | 0.1309 / 0.0548 | 1.01 / 1.10 |    2.68 / 4.18 |   9.4 (0.0–87.4) |   0.0 (0.0–0.0) |          28.5 |         194.0 |      0 |
| 16 | 1/4 | par     | bound       | jumps     |  40/40 | 0.1325 / 0.0617 | 0.1910 / 0.1024 | 0.1328 / 0.0565 | 1.00 / 1.09 |    2.06 / 2.60 |   2.8 (0.5–88.0) |  0.7 (0.0–17.1) |          23.6 |         189.7 |      0 |
| 16 | 1/4 | par     | bound       | nojumps   |  40/40 | 0.1330 / 0.0618 | 0.1854 / 0.0932 | 0.1331 / 0.0576 | 1.00 / 1.07 |    2.01 / 2.46 |   1.3 (0.0–87.8) |   0.0 (0.0–0.0) |          22.8 |         190.7 |      0 |
| 16 | 1/4 | par     | label       | jumps     |  40/40 | 0.1318 / 0.0607 | 0.2739 / 0.1951 | 0.1302 / 0.0542 | 1.01 / 1.12 |    2.70 / 4.24 |  25.5 (0.6–89.1) | 11.7 (0.4–22.8) |          31.6 |         203.3 |      0 |
| 16 | 1/4 | par     | label       | nojumps   |  40/40 | 0.1319 / 0.0608 | 0.2654 / 0.1851 | 0.1313 / 0.0548 | 1.00 / 1.11 |    2.64 / 4.06 |   9.6 (0.0–88.7) |   0.0 (0.0–0.0) |          28.5 |         199.4 |      0 |
| 16 | 0   | par     | bound       | jumps     |  16/16 | 0.0375 / 0.0140 | 0.0045 / 0.0020 | 0.0390 / 0.0119 | 0.96 / 1.18 |    1.17 / 1.25 |  16.6 (0.7–96.5) |  2.5 (0.0–26.6) |          13.2 |          54.7 |      0 |
| 16 | 0   | par     | bound       | nojumps   |  16/16 | 0.0385 / 0.0146 | 0.0006 / 0.0005 | 0.0388 / 0.0122 | 0.99 / 1.20 |    1.02 / 0.92 |   7.9 (0.1–96.4) |   0.0 (0.0–0.0) |          12.2 |          54.0 |      0 |
| 16 | 0   | par     | label       | jumps     |  16/16 | 0.0396 / 0.0144 | 0.0397 / 0.0266 | 0.0371 / 0.0106 | 1.07 / 1.36 |    1.78 / 2.98 |  36.8 (6.4–96.5) |  7.1 (0.1–31.0) |          17.3 |          66.6 |      0 |
| 16 | 0   | par     | label       | nojumps   |  16/16 | 0.0375 / 0.0139 | 0.0354 / 0.0227 | 0.0374 / 0.0114 | 1.00 / 1.22 |    1.77 / 2.82 |  28.8 (0.2–96.5) |   0.0 (0.0–0.0) |          15.6 |          62.6 |      0 |
| 16 | 0   | t2      | bound       | jumps     |  16/16 | 0.0328 / 0.0086 | 0.0042 / 0.0018 | 0.0324 / 0.0068 | 1.01 / 1.26 |    1.12 / 1.34 |  16.6 (0.7–96.5) |  2.5 (0.0–26.6) |          12.8 |          48.8 |      0 |
| 16 | 0   | t2      | bound       | nojumps   |  16/16 | 0.0329 / 0.0086 | 0.0008 / 0.0006 | 0.0325 / 0.0069 | 1.01 / 1.25 |    1.01 / 0.97 |   7.9 (0.1–96.4) |   0.0 (0.0–0.0) |          11.9 |          48.2 |      0 |
| 16 | 0   | t2      | label       | jumps     |  16/16 | 0.0327 / 0.0088 | 0.0371 / 0.0233 | 0.0327 / 0.0074 | 1.00 / 1.20 |    1.95 / 4.06 |  36.8 (6.4–96.5) |  7.1 (0.1–31.0) |          16.9 |          61.7 |      0 |
| 16 | 0   | t2      | label       | nojumps   |  16/16 | 0.0328 / 0.0089 | 0.0335 / 0.0210 | 0.0326 / 0.0074 | 1.00 / 1.22 |    1.82 / 3.72 |  28.8 (0.2–96.5) |   0.0 (0.0–0.0) |          15.3 |          58.0 |      0 |
| 24 | 1   | par     | bound       | jumps     |  35/35 | 0.1274 / 0.0553 | 0.1835 / 0.0933 | 0.1267 / 0.0507 | 1.01 / 1.09 |    2.02 / 2.63 |   3.8 (0.0–84.8) |  2.0 (0.0–15.9) |          22.5 |         232.6 |      0 |
| 24 | 1   | par     | bound       | nojumps   |  35/35 | 0.1268 / 0.0560 | 0.1804 / 0.0888 | 0.1267 / 0.0518 | 1.00 / 1.08 |    2.01 / 2.53 |   1.8 (0.0–84.4) |   0.0 (0.0–0.0) |          21.9 |         232.9 |      0 |
| 24 | 1   | par     | label       | jumps     |  35/35 | 0.1264 / 0.0545 | 0.2812 / 0.1956 | 0.1249 / 0.0490 | 1.01 / 1.11 |    2.82 / 4.63 |  23.9 (0.0–85.6) | 11.7 (0.0–21.8) |          30.1 |         234.0 |      0 |
| 24 | 1   | par     | label       | nojumps   |  35/35 | 0.1260 / 0.0537 | 0.2740 / 0.1898 | 0.1244 / 0.0490 | 1.01 / 1.10 |    2.77 / 4.59 |  10.0 (0.0–85.0) |   0.0 (0.0–0.0) |          27.5 |         231.8 |      0 |
| 24 | 1   | t2      | bound       | jumps     |  35/35 | 0.1160 / 0.0402 | 0.1754 / 0.0826 | 0.1153 / 0.0368 | 1.01 / 1.09 |    2.05 / 3.02 |   3.8 (0.0–84.8) |  2.0 (0.0–15.9) |          21.1 |         198.7 |      0 |
| 24 | 1   | t2      | bound       | nojumps   |  35/35 | 0.1159 / 0.0404 | 0.1709 / 0.0756 | 0.1158 / 0.0373 | 1.00 / 1.08 |    2.02 / 2.83 |   1.8 (0.0–84.4) |   0.0 (0.0–0.0) |          20.3 |         198.5 |      0 |
| 24 | 1   | t2      | label       | jumps     |  35/35 | 0.1163 / 0.0405 | 0.2721 / 0.1831 | 0.1154 / 0.0391 | 1.01 / 1.03 |    2.91 / 5.70 |  23.9 (0.0–85.6) | 11.7 (0.0–21.8) |          28.6 |         198.7 |      0 |
| 24 | 1   | t2      | label       | nojumps   |  35/35 | 0.1158 / 0.0400 | 0.2648 / 0.1750 | 0.1156 / 0.0386 | 1.00 / 1.04 |    2.86 / 5.53 |  10.0 (0.0–85.0) |   0.0 (0.0–0.0) |          25.8 |         198.6 |      0 |
| 24 | 1/2 | par     | bound       | jumps     |  35/35 | 0.1260 / 0.0545 | 0.1840 / 0.0953 | 0.1269 / 0.0512 | 0.99 / 1.07 |    2.05 / 2.71 |   4.5 (0.0–88.0) |  2.5 (0.0–16.2) |          22.6 |         238.9 |      0 |
| 24 | 1/2 | par     | bound       | nojumps   |  35/35 | 0.1258 / 0.0542 | 0.1773 / 0.0824 | 0.1262 / 0.0507 | 1.00 / 1.07 |    1.99 / 2.47 |   1.9 (0.0–87.6) |   0.0 (0.0–0.0) |          21.9 |         238.8 |      0 |
| 24 | 1/2 | par     | label       | jumps     |  35/35 | 0.1264 / 0.0543 | 0.2644 / 0.1835 | 0.1250 / 0.0488 | 1.01 / 1.11 |    2.69 / 4.42 |  25.9 (0.0–88.6) | 12.4 (0.0–22.0) |          30.4 |         240.1 |      0 |
| 24 | 1/2 | par     | label       | nojumps   |  35/35 | 0.1268 / 0.0552 | 0.2547 / 0.1727 | 0.1248 / 0.0489 | 1.02 / 1.13 |    2.60 / 4.13 |  10.6 (0.0–88.2) |   0.0 (0.0–0.0) |          27.4 |         237.7 |      0 |
| 24 | 1/4 | par     | bound       | jumps     |  35/35 | 0.1275 / 0.0553 | 0.1835 / 0.0939 | 0.1263 / 0.0502 | 1.01 / 1.10 |    2.02 / 2.63 |   4.9 (0.0–89.3) |  2.6 (0.0–16.3) |          22.8 |         244.3 |      0 |
| 24 | 1/4 | par     | bound       | nojumps   |  35/35 | 0.1280 / 0.0556 | 0.1781 / 0.0847 | 0.1262 / 0.0506 | 1.01 / 1.10 |    1.96 / 2.45 |   2.0 (0.0–89.0) |   0.0 (0.0–0.0) |          21.9 |         246.4 |      0 |
| 24 | 1/4 | par     | label       | jumps     |  35/35 | 0.1273 / 0.0555 | 0.2589 / 0.1774 | 0.1249 / 0.0482 | 1.02 / 1.15 |    2.62 / 4.19 |  26.3 (0.0–89.7) | 12.4 (0.0–22.1) |          30.5 |         242.7 |      0 |
| 24 | 1/4 | par     | label       | nojumps   |  35/35 | 0.1252 / 0.0524 | 0.2483 / 0.1676 | 0.1247 / 0.0482 | 1.00 / 1.09 |    2.58 / 4.25 |  10.8 (0.0–89.3) |   0.0 (0.0–0.0) |          27.5 |         243.5 |      0 |
| 24 | 0   | par     | bound       | jumps     |  17/17 | 0.0216 / 0.0136 | 0.0046 / 0.0022 | 0.0210 / 0.0111 | 1.03 / 1.22 |    1.19 / 1.19 |  15.3 (0.9–96.1) |  2.9 (0.0–28.0) |          12.5 |          22.8 |      0 |
| 24 | 0   | par     | bound       | nojumps   |  17/17 | 0.0209 / 0.0126 | 0.0006 / 0.0005 | 0.0207 / 0.0109 | 1.01 / 1.16 |    1.01 / 0.94 |   8.9 (0.2–95.5) |   0.0 (0.0–0.0) |          11.4 |          18.1 |      0 |
| 24 | 0   | par     | label       | jumps     |  17/17 | 0.0223 / 0.0134 | 0.0351 / 0.0265 | 0.0191 / 0.0097 | 1.17 / 1.38 |    2.33 / 2.97 | 36.1 (12.7–96.3) |  9.7 (0.6–31.0) |          16.6 |          33.8 |      0 |
| 24 | 0   | par     | label       | nojumps   |  17/17 | 0.0213 / 0.0134 | 0.0298 / 0.0221 | 0.0193 / 0.0098 | 1.10 / 1.36 |    2.20 / 2.62 |  25.8 (1.4–95.7) |   0.0 (0.0–0.0) |          14.9 |          28.4 |      0 |
| 24 | 0   | t2      | bound       | jumps     |  17/17 | 0.0158 / 0.0084 | 0.0043 / 0.0020 | 0.0152 / 0.0071 | 1.04 / 1.18 |    1.22 / 1.36 |  15.3 (0.9–96.1) |  2.9 (0.0–28.0) |          12.2 |          23.5 |      0 |
| 24 | 0   | t2      | bound       | nojumps   |  17/17 | 0.0162 / 0.0083 | 0.0008 / 0.0006 | 0.0154 / 0.0070 | 1.05 / 1.19 |    1.00 / 0.98 |   8.9 (0.2–95.5) |   0.0 (0.0–0.0) |          11.2 |          18.9 |      0 |
| 24 | 0   | t2      | label       | jumps     |  17/17 | 0.0157 / 0.0081 | 0.0323 / 0.0223 | 0.0164 / 0.0071 | 0.96 / 1.15 |    2.94 / 3.95 | 36.1 (12.7–96.3) |  9.7 (0.6–31.0) |          16.4 |          34.8 |      0 |
| 24 | 0   | t2      | label       | nojumps   |  17/17 | 0.0157 / 0.0081 | 0.0280 / 0.0195 | 0.0156 / 0.0068 | 1.01 / 1.19 |    2.64 / 3.55 |  25.8 (1.4–95.7) |   0.0 (0.0–0.0) |          14.6 |          28.6 |      0 |
<!-- compute_means: end -->

Arcs eliminated by Solomon class, on 30 threads: the median and the range, in
percent. The classes ending in 1 have tight time windows, those in 2 wide ones.

<!-- compute_means: gap-elim-arcs -->
| ng | gap | arm           |               C1 |               C2 |               R1 |              R2 |              RC1 |             RC2 |
|----|-----|---------------|-----------------:|-----------------:|-----------------:|----------------:|-----------------:|----------------:|
| 8  | 1   | bound-jumps   |                  |    1.1 (0.7–1.6) |   6.9 (3.7–83.5) |   0.5 (0.3–0.8) |   7.2 (4.9–24.3) |   0.4 (0.1–0.8) |
| 8  | 1   | bound-nojumps |                  |    0.1 (0.0–0.2) |   3.2 (1.5–83.1) |   0.1 (0.0–0.8) |   4.2 (2.3–21.2) |   0.1 (0.0–0.8) |
| 8  | 1   | label-jumps   |                  |  10.3 (6.4–14.2) | 26.7 (18.2–84.7) | 11.5 (0.5–39.1) | 27.4 (21.0–43.6) | 13.7 (0.5–36.1) |
| 8  | 1   | label-nojumps |                  |    0.8 (0.2–1.4) |  11.4 (4.5–84.2) |  2.9 (0.0–36.0) |  14.4 (8.6–38.8) |  4.3 (0.0–31.9) |
| 8  | 1/2 | bound-jumps   |                  |    1.2 (0.7–1.6) |   8.5 (4.1–86.6) |   0.6 (0.5–0.8) |  11.4 (6.3–31.8) |   0.6 (0.4–0.8) |
| 8  | 1/2 | bound-nojumps |                  |    0.1 (0.0–0.2) |   3.9 (1.6–86.3) |   0.1 (0.0–0.8) |   7.3 (2.9–28.5) |   0.2 (0.0–0.8) |
| 8  | 1/2 | label-jumps   |                  |  10.3 (6.4–14.3) | 27.7 (19.3–87.7) | 13.1 (0.5–39.3) | 33.8 (26.1–54.1) | 16.7 (0.6–36.6) |
| 8  | 1/2 | label-nojumps |                  |    0.8 (0.2–1.4) |  11.5 (4.7–87.2) |  3.3 (0.0–36.2) |  20.1 (9.4–48.6) |  5.4 (0.0–32.2) |
| 8  | 1/4 | bound-jumps   |                  |    1.2 (0.7–1.6) |   9.4 (4.2–87.8) |   0.6 (0.5–0.8) |  13.7 (7.2–34.5) |   0.6 (0.5–0.8) |
| 8  | 1/4 | bound-nojumps |                  |    0.1 (0.0–0.2) |   4.3 (1.6–87.5) |   0.1 (0.0–0.8) |   9.1 (3.2–30.9) |   0.2 (0.0–0.8) |
| 8  | 1/4 | label-jumps   |                  |  10.3 (6.4–14.3) | 27.9 (19.4–88.7) | 13.6 (0.6–39.4) | 36.5 (26.7–56.8) | 17.3 (0.7–36.7) |
| 8  | 1/4 | label-nojumps |                  |    0.8 (0.2–1.4) |  11.5 (4.8–88.4) |  3.5 (0.0–36.3) |  21.3 (9.7–51.0) |  5.8 (0.0–32.4) |
| 8  | 0   | bound-jumps   |  43.8 (8.5–96.1) |   3.7 (0.7–96.4) | 52.2 (52.2–52.2) |                 |                  |                 |
| 8  | 0   | bound-nojumps |  17.9 (2.3–95.4) |   3.5 (0.6–96.4) | 29.5 (29.5–29.5) |                 |                  |                 |
| 8  | 0   | label-jumps   | 47.8 (12.6–96.4) | 34.3 (26.0–96.5) | 58.5 (58.5–58.5) |                 |                  |                 |
| 8  | 0   | label-nojumps |  24.4 (2.7–95.8) |  28.7 (6.2–96.5) | 33.8 (33.8–33.8) |                 |                  |                 |
| 16 | 1   | bound-jumps   | 10.6 (10.6–10.6) |    1.0 (1.0–1.0) |   7.3 (3.8–83.6) |   0.5 (0.4–0.8) |   7.8 (5.3–23.9) |   0.5 (0.1–0.8) |
| 16 | 1   | bound-nojumps |    5.8 (5.8–5.8) |    0.1 (0.1–0.1) |   3.3 (1.5–83.2) |   0.1 (0.0–0.8) |   4.4 (2.5–20.9) |   0.2 (0.0–0.8) |
| 16 | 1   | label-jumps   | 25.9 (25.9–25.9) | 14.2 (14.2–14.2) | 26.9 (17.9–84.7) | 12.6 (0.5–39.2) | 26.9 (20.5–43.1) | 16.0 (0.6–36.1) |
| 16 | 1   | label-nojumps | 13.7 (13.7–13.7) |    1.3 (1.3–1.3) |  11.5 (4.5–84.2) |  3.2 (0.0–36.1) |  14.4 (9.1–38.3) |  5.2 (0.0–31.9) |
| 16 | 1/2 | bound-jumps   | 10.7 (10.7–10.7) |    1.0 (1.0–1.0) |   8.5 (4.4–86.8) |   0.6 (0.5–0.8) |  11.7 (6.5–31.0) |   0.6 (0.4–0.8) |
| 16 | 1/2 | bound-nojumps |    5.8 (5.8–5.8) |    0.1 (0.1–0.1) |   3.9 (1.7–86.5) |   0.1 (0.0–0.8) |   7.5 (2.9–27.8) |   0.2 (0.0–0.8) |
| 16 | 1/2 | label-jumps   | 25.9 (25.9–25.9) | 14.2 (14.2–14.2) | 27.7 (19.2–87.9) | 13.4 (0.6–39.3) | 34.0 (26.4–53.4) | 17.1 (0.7–36.5) |
| 16 | 1/2 | label-nojumps | 13.7 (13.7–13.7) |    1.3 (1.3–1.3) |  11.6 (4.7–87.4) |  3.4 (0.0–36.2) |  19.9 (9.5–48.1) |  5.7 (0.0–32.2) |
| 16 | 1/4 | bound-jumps   | 10.7 (10.7–10.7) |    1.0 (1.0–1.0) |   9.1 (4.6–88.0) |   0.6 (0.5–0.8) |  13.9 (7.2–33.6) |   0.6 (0.5–0.8) |
| 16 | 1/4 | bound-nojumps |    5.8 (5.8–5.8) |    0.1 (0.1–0.1) |   4.1 (1.7–87.8) |   0.2 (0.0–0.8) |   9.2 (3.2–30.1) |   0.2 (0.0–0.8) |
| 16 | 1/4 | label-jumps   | 25.9 (25.9–25.9) | 14.2 (14.2–14.2) | 27.9 (19.4–89.1) | 13.7 (0.6–39.4) | 36.4 (26.7–56.4) | 17.4 (0.7–36.7) |
| 16 | 1/4 | label-nojumps | 13.8 (13.8–13.8) |    1.3 (1.3–1.3) |  11.6 (4.8–88.7) |  3.5 (0.0–36.3) |  21.3 (9.7–50.7) |  5.8 (0.0–32.4) |
| 16 | 0   | bound-jumps   |  37.6 (7.7–96.2) |   1.7 (0.7–96.5) | 47.9 (47.9–47.9) |                 |                  |                 |
| 16 | 0   | bound-nojumps |  23.9 (2.2–95.6) |   1.7 (0.1–96.4) | 26.8 (26.8–26.8) |                 |                  |                 |
| 16 | 0   | label-jumps   | 47.6 (11.9–96.4) |  32.5 (6.4–96.5) | 55.3 (55.3–55.3) |                 |                  |                 |
| 16 | 0   | label-nojumps |  33.1 (2.6–95.8) |  26.6 (0.2–96.5) | 31.7 (31.7–31.7) |                 |                  |                 |
| 24 | 1   | bound-jumps   |                  |                  |   7.0 (3.8–84.8) |   0.6 (0.5–0.8) |   8.0 (5.3–23.9) |   0.5 (0.0–0.8) |
| 24 | 1   | bound-nojumps |                  |                  |   3.2 (1.5–84.4) |   0.2 (0.0–0.8) |   4.5 (2.5–20.9) |   0.2 (0.0–0.8) |
| 24 | 1   | label-jumps   |                  |                  | 26.6 (18.1–85.6) | 14.3 (0.5–39.1) | 28.1 (21.5–43.5) | 20.7 (0.0–36.2) |
| 24 | 1   | label-nojumps |                  |                  |  11.4 (4.5–85.0) |  3.5 (0.0–36.0) |  14.9 (9.0–38.7) |  6.7 (0.0–31.9) |
| 24 | 1/2 | bound-jumps   |                  |                  |   8.3 (4.2–88.0) |   0.6 (0.5–0.8) |  11.7 (6.6–31.3) |   0.7 (0.0–0.8) |
| 24 | 1/2 | bound-nojumps |                  |                  |   3.8 (1.6–87.6) |   0.2 (0.0–0.8) |   7.4 (3.0–28.0) |   0.2 (0.0–0.8) |
| 24 | 1/2 | label-jumps   |                  |                  | 27.7 (19.3–88.6) | 14.5 (0.6–39.2) | 34.2 (26.4–53.8) | 21.8 (0.0–36.6) |
| 24 | 1/2 | label-nojumps |                  |                  |  11.4 (4.7–88.2) |  3.9 (0.0–36.1) |  20.1 (9.5–48.3) |  7.5 (0.0–32.3) |
| 24 | 1/4 | bound-jumps   |                  |                  |   9.0 (4.3–89.3) |   0.6 (0.5–0.8) |  13.9 (7.3–34.0) |   0.7 (0.0–0.8) |
| 24 | 1/4 | bound-nojumps |                  |                  |   4.1 (1.7–89.0) |   0.2 (0.0–0.8) |   9.1 (3.3–30.4) |   0.2 (0.0–0.8) |
| 24 | 1/4 | label-jumps   |                  |                  | 27.9 (19.4–89.7) | 14.5 (0.6–39.3) | 36.5 (26.7–56.6) | 22.1 (0.0–36.7) |
| 24 | 1/4 | label-nojumps |                  |                  |  11.5 (4.8–89.3) |  4.1 (0.0–36.2) |  21.3 (9.7–50.9) |  7.7 (0.0–32.4) |
| 24 | 0   | bound-jumps   |  35.1 (9.0–96.1) |   2.2 (0.9–56.2) | 53.6 (53.6–53.6) |                 |                  |                 |
| 24 | 0   | bound-nojumps |  13.1 (2.4–95.5) |   1.8 (0.2–53.3) | 31.0 (31.0–31.0) |                 |                  |                 |
| 24 | 0   | label-jumps   | 40.3 (12.7–96.3) | 32.9 (14.3–70.7) | 59.4 (59.4–59.4) |                 |                  |                 |
| 24 | 0   | label-nojumps |  23.2 (2.7–95.7) |  25.8 (1.4–66.0) | 34.9 (34.9–34.9) |                 |                  |                 |
<!-- compute_means: end -->

Jump arcs added, likewise:

<!-- compute_means: gap-elim-jumps -->
| ng | gap | arm         |               C1 |               C2 |               R1 |             R2 |             RC1 |            RC2 |
|----|-----|-------------|-----------------:|-----------------:|-----------------:|---------------:|----------------:|---------------:|
| 8  | 1   | bound-jumps |                  |    1.0 (0.7–1.4) |   3.8 (0.4–15.3) |  0.3 (0.0–0.5) |   3.6 (2.9–8.1) |  0.2 (0.1–0.4) |
| 8  | 1   | label-jumps |                  |   9.5 (6.1–12.9) |  14.1 (0.5–21.7) | 7.4 (0.5–15.8) | 13.4 (5.0–15.7) | 4.6 (0.5–13.8) |
| 8  | 1/2 | bound-jumps |                  |    1.1 (0.7–1.4) |   4.3 (0.3–15.6) |  0.4 (0.0–0.5) |  4.4 (3.5–10.1) |  0.4 (0.1–0.5) |
| 8  | 1/2 | label-jumps |                  |   9.5 (6.1–12.9) |  14.8 (0.5–21.9) | 8.6 (0.5–16.7) | 16.8 (5.7–18.6) | 7.1 (0.6–15.0) |
| 8  | 1/4 | bound-jumps |                  |    1.1 (0.7–1.5) |   4.5 (0.3–15.7) |  0.4 (0.0–0.5) |  4.9 (3.8–10.9) |  0.4 (0.1–0.5) |
| 8  | 1/4 | label-jumps |                  |   9.5 (6.1–12.9) |  14.9 (0.4–21.9) | 8.7 (0.6–16.9) | 17.4 (5.9–19.1) | 7.5 (0.7–15.3) |
| 8  | 0   | bound-jumps |   5.2 (0.7–35.8) |    0.3 (0.0–1.7) | 26.5 (26.5–26.5) |                |                 |                |
| 8  | 0   | label-jumps |  10.2 (0.6–38.3) |   4.9 (0.0–19.9) | 28.5 (28.5–28.5) |                |                 |                |
| 16 | 1   | bound-jumps |    5.0 (5.0–5.0) |    0.9 (0.9–0.9) |   3.9 (0.4–16.7) |  0.4 (0.0–0.5) |   3.7 (3.0–8.5) |  0.3 (0.1–0.5) |
| 16 | 1   | label-jumps | 12.3 (12.3–12.3) | 12.9 (12.9–12.9) |  14.2 (0.4–22.5) | 8.4 (0.5–15.3) | 13.6 (4.9–16.0) | 5.3 (0.6–14.5) |
| 16 | 1/2 | bound-jumps |    5.1 (5.1–5.1) |    0.9 (0.9–0.9) |   4.2 (0.3–17.0) |  0.4 (0.0–0.5) |  4.5 (3.4–10.8) |  0.4 (0.1–0.5) |
| 16 | 1/2 | label-jumps | 12.3 (12.3–12.3) | 12.9 (12.9–12.9) |  14.8 (0.5–22.7) | 8.7 (0.6–16.6) | 17.0 (5.5–18.7) | 7.4 (0.7–15.2) |
| 16 | 1/4 | bound-jumps |    5.1 (5.1–5.1) |    0.9 (0.9–0.9) |   4.3 (0.3–17.1) |  0.4 (0.0–0.5) |  5.0 (3.7–11.8) |  0.4 (0.1–0.5) |
| 16 | 1/4 | label-jumps | 12.3 (12.3–12.3) | 12.9 (12.9–12.9) |  14.9 (0.4–22.8) | 8.8 (0.6–16.9) | 17.4 (5.9–19.2) | 7.5 (0.7–15.3) |
| 16 | 0   | bound-jumps |   6.6 (0.6–26.6) |    0.4 (0.0–0.9) | 24.7 (24.7–24.7) |                |                 |                |
| 16 | 0   | label-jumps |  10.2 (0.6–31.0) |   5.0 (0.1–19.9) | 27.3 (27.3–27.3) |                |                 |                |
| 24 | 1   | bound-jumps |                  |                  |   3.9 (0.4–15.9) |  0.4 (0.0–0.5) |   3.8 (2.9–7.8) |  0.3 (0.0–0.4) |
| 24 | 1   | label-jumps |                  |                  |  14.4 (0.5–21.8) | 8.7 (0.5–16.4) | 13.4 (5.0–16.4) | 8.1 (0.0–14.0) |
| 24 | 1/2 | bound-jumps |                  |                  |   4.2 (0.3–16.2) |  0.4 (0.0–0.5) |   4.6 (3.4–9.8) |  0.4 (0.0–0.4) |
| 24 | 1/2 | label-jumps |                  |                  |  14.8 (0.4–22.0) | 9.0 (0.6–16.8) | 16.9 (5.7–18.8) | 8.8 (0.0–15.0) |
| 24 | 1/4 | bound-jumps |                  |                  |   4.4 (0.3–16.3) |  0.4 (0.0–0.5) |  5.0 (3.7–10.6) |  0.4 (0.0–0.5) |
| 24 | 1/4 | label-jumps |                  |                  |  14.9 (0.4–22.1) | 9.1 (0.6–16.9) | 17.4 (5.9–19.1) | 8.9 (0.0–15.2) |
| 24 | 0   | bound-jumps |   5.9 (0.6–28.0) |    0.4 (0.0–2.9) | 25.4 (25.4–25.4) |                |                 |                |
| 24 | 0   | label-jumps |  11.1 (0.6–31.0) |   5.0 (3.7–19.9) | 27.2 (27.2–27.2) |                |                 |                |
<!-- compute_means: end -->

## Bucket fixing

The same question for fixing buckets, on its own: the instances, the gaps θ and
the protocol are those of [arc elimination](#arc-elimination), with fixing at
the gap (T_fix) in place of elimination. A bucket is fixed when no path of
reduced cost within the gap can pass through it, and closed to forward labels
once every later bucket of its vertex is fixed too, to backward labels once every
earlier one is. Labelling keeps out of closed buckets only. Fixing adds no jump
arcs, so there is no run without them.

- **Second solve**: with a root gap, <!-- compute_means: gap-fix-pay-claim -->T0/T1 is 0.97–1.01 over the table's lines with the means' shift and 1.01–1.07 without, and T_fix + T1 is 1.98–2.16 and 2.39–2.77 times T0; T_fix + T1 is below T0 on 0 of 690 rows (instance, ng, gap, threads)<!-- compute_means: end -->.
- **Labels**: <!-- compute_means: gap-fix-work-claim -->the second solve creates, compares and keeps exactly as many labels as the first on 690 of 690 rows with a root gap and 94 of 98 rows without; on the others no count changes by more than 0.08 %<!-- compute_means: end -->. Where the counts are equal, fixing saved no labelling, and T0/T1 away from 1 is not its doing.
- **Buckets fixed**: with a root gap, per ng and gap, <!-- compute_means: gap-fix-shares-claim -->a median of 0.0–2.4 % of the buckets is fixed, 0.0–0.0 % closed to forward and 0.0–2.3 % to backward labels; no bucket is fixed on 342 of the 342 rows (instance, ng, gap, threads) with wide time windows (the classes ending in 2) and on 0 of the 348 rows with tight ones<!-- compute_means: end -->. The medians are those on 30 threads.
- **Root gap 0**: on those instances, <!-- compute_means: gap-fix-zero-claim -->T0/T1 is 0.96–1.08 over the table's lines with the means' shift and 1.00–1.12 without, and T_fix + T1 is 0.93–1.05 and 0.89–1.01 times T0; T_fix + T1 is below T0 on 73 of 98 rows (instance, ng, gap, threads)<!-- compute_means: end -->. There <!-- compute_means: gap-fix-zero-step-claim -->T_fix is at most 0.2 ms, and on 70 of the 73 rows below T0 the second solve's counts of labels are the first's<!-- compute_means: end -->, so being below T0 is no sign of a saving. Fixing is quick because the first solve's cutoff is above the gap, so its bounds serve. At the other gaps T_fix includes labelling again, up to the gap.
- **Checks**: <!-- compute_means: gap-fix-status-claim -->all 788 rows (instance, ng, gap, threads) finished within 120 s; each keeps the costs of one run, and in none of them the second solve ended at another cost than the first<!-- compute_means: end -->.

So over one more solve at the same costs and at this cutoff, with a root gap,
<!-- compute_means: gap-fix-verdict-claim -->fixing pays for itself on none of the table's 18 lines, by either mean<!-- compute_means: end -->.
What it saves over later pricing calls, whose costs differ, was not measured, nor
was fixing together with arc elimination.

The columns are those of the elimination table, without the kind of elimination
and jump arcs, with T_fix for T_elim, and with other shares, of the grid's
buckets: **% fixed**, and **% closed fw** and **bw**, those closed to forward and
to backward labels. Two threads (`t2`) ran at every gap.

<!-- compute_means: gap-fix -->
| ng | gap | threads | solved |          T0 (s) |       T_fix (s) |          T1 (s) |       T0/T1 | (T_fix+T1)/T0 |        % fixed |    % closed fw |    % closed bw | mem geo (MiB) | mem max (MiB) | cost ≠ |
|----|-----|---------|-------:|----------------:|----------------:|----------------:|------------:|--------------:|---------------:|---------------:|---------------:|--------------:|--------------:|-------:|
| 8  | 1   | par     |  40/40 | 0.0804 / 0.0449 | 0.1128 / 0.0676 | 0.0819 / 0.0441 | 0.98 / 1.02 |   2.15 / 2.51 |  0.0 (0.0–8.8) |  0.0 (0.0–3.4) |  0.0 (0.0–5.4) |          19.6 |          75.1 |      0 |
| 8  | 1   | t2      |  40/40 | 0.0715 / 0.0334 | 0.1050 / 0.0566 | 0.0705 / 0.0318 | 1.01 / 1.05 |   2.16 / 2.67 |  0.0 (0.0–8.8) |  0.0 (0.0–3.4) |  0.0 (0.0–5.4) |          18.0 |          64.3 |      0 |
| 8  | 1/2 | par     |  40/40 | 0.0815 / 0.0451 | 0.1112 / 0.0631 | 0.0822 / 0.0437 | 0.99 / 1.03 |   2.11 / 2.39 |  0.0 (0.0–9.8) |  0.0 (0.0–3.7) |  0.0 (0.0–6.1) |          19.4 |          74.9 |      0 |
| 8  | 1/2 | t2      |  40/40 | 0.0713 / 0.0332 | 0.1043 / 0.0550 | 0.0706 / 0.0312 | 1.01 / 1.06 |   2.15 / 2.63 |  0.0 (0.0–9.8) |  0.0 (0.0–3.7) |  0.0 (0.0–6.1) |          17.9 |          64.4 |      0 |
| 8  | 1/4 | par     |  40/40 | 0.0792 / 0.0441 | 0.1108 / 0.0623 | 0.0820 / 0.0435 | 0.97 / 1.01 |   2.16 / 2.42 | 0.0 (0.0–10.9) |  0.0 (0.0–3.9) |  0.0 (0.0–7.0) |          19.6 |          75.0 |      0 |
| 8  | 1/4 | t2      |  40/40 | 0.0712 / 0.0335 | 0.1038 / 0.0547 | 0.0704 / 0.0313 | 1.01 / 1.07 |   2.15 / 2.59 | 0.0 (0.0–10.9) |  0.0 (0.0–3.9) |  0.0 (0.0–7.0) |          17.9 |          64.4 |      0 |
| 8  | 0   | par     |  16/16 | 0.0159 / 0.0100 | 0.0001 / 0.0001 | 0.0163 / 0.0093 | 0.98 / 1.08 |   1.03 / 0.95 | 4.5 (0.0–30.3) |  0.4 (0.0–9.5) | 3.8 (0.0–20.9) |          11.0 |          17.6 |      0 |
| 8  | 0   | t2      |  16/16 | 0.0110 / 0.0058 | 0.0000 / 0.0000 | 0.0102 / 0.0051 | 1.08 / 1.12 |   0.93 / 0.89 | 4.5 (0.0–30.3) |  0.4 (0.0–9.5) | 3.8 (0.0–20.9) |          10.8 |          18.3 |      0 |
| 16 | 1   | par     |  40/40 | 0.1315 / 0.0596 | 0.1863 / 0.0930 | 0.1331 / 0.0589 | 0.99 / 1.01 |   2.04 / 2.57 |  1.1 (0.0–8.8) |  0.0 (0.0–3.5) |  1.1 (0.0–5.3) |          22.7 |         182.3 |      0 |
| 16 | 1   | t2      |  40/40 | 0.1225 / 0.0473 | 0.1777 / 0.0823 | 0.1218 / 0.0445 | 1.01 / 1.06 |   2.03 / 2.71 |  1.1 (0.0–8.8) |  0.0 (0.0–3.5) |  1.1 (0.0–5.3) |          21.1 |         160.3 |      0 |
| 16 | 1/2 | par     |  40/40 | 0.1325 / 0.0604 | 0.1848 / 0.0918 | 0.1327 / 0.0591 | 1.00 / 1.02 |   2.01 / 2.52 |  1.1 (0.0–9.8) |  0.0 (0.0–3.5) |  1.1 (0.0–6.2) |          22.8 |         185.3 |      0 |
| 16 | 1/2 | t2      |  40/40 | 0.1223 / 0.0469 | 0.1768 / 0.0800 | 0.1215 / 0.0438 | 1.01 / 1.07 |   2.02 / 2.67 |  1.1 (0.0–9.8) |  0.0 (0.0–3.5) |  1.1 (0.0–6.2) |          21.0 |         158.4 |      0 |
| 16 | 1/4 | par     |  40/40 | 0.1322 / 0.0603 | 0.1844 / 0.0895 | 0.1326 / 0.0582 | 1.00 / 1.04 |   2.01 / 2.47 | 1.2 (0.0–11.1) |  0.0 (0.0–3.6) |  1.2 (0.0–7.5) |          22.8 |         189.6 |      0 |
| 16 | 1/4 | t2      |  40/40 | 0.1222 / 0.0476 | 0.1762 / 0.0802 | 0.1216 / 0.0452 | 1.00 / 1.05 |   2.02 / 2.66 | 1.2 (0.0–11.1) |  0.0 (0.0–3.6) |  1.2 (0.0–7.5) |          21.0 |         154.8 |      0 |
| 16 | 0   | par     |  16/16 | 0.0385 / 0.0141 | 0.0001 / 0.0001 | 0.0401 / 0.0141 | 0.96 / 1.00 |   1.05 / 1.01 | 3.7 (0.0–27.4) |  0.2 (0.0–8.8) | 3.4 (0.0–18.6) |          12.2 |          53.4 |      0 |
| 16 | 0   | t2      |  16/16 | 0.0325 / 0.0086 | 0.0000 / 0.0000 | 0.0323 / 0.0078 | 1.01 / 1.10 |   0.99 / 0.91 | 3.7 (0.0–27.4) |  0.2 (0.0–8.8) | 3.4 (0.0–18.6) |          11.8 |          48.3 |      0 |
| 24 | 1   | par     |  35/35 | 0.1271 / 0.0565 | 0.1779 / 0.0840 | 0.1270 / 0.0529 | 1.00 / 1.07 |   1.98 / 2.44 |  2.2 (0.0–9.8) |  0.0 (0.0–3.4) |  2.2 (0.0–6.4) |          21.8 |         231.9 |      0 |
| 24 | 1   | t2      |  35/35 | 0.1160 / 0.0402 | 0.1697 / 0.0726 | 0.1153 / 0.0378 | 1.01 / 1.06 |   2.00 / 2.77 |  2.2 (0.0–9.8) |  0.0 (0.0–3.4) |  2.2 (0.0–6.4) |          20.3 |         198.7 |      0 |
| 24 | 1/2 | par     |  35/35 | 0.1258 / 0.0538 | 0.1773 / 0.0827 | 0.1267 / 0.0523 | 0.99 / 1.03 |   2.00 / 2.53 | 2.3 (0.0–10.8) |  0.0 (0.0–3.8) |  2.2 (0.0–7.0) |          21.8 |         238.7 |      0 |
| 24 | 1/2 | t2      |  35/35 | 0.1162 / 0.0403 | 0.1690 / 0.0708 | 0.1154 / 0.0376 | 1.01 / 1.07 |   1.99 / 2.72 | 2.3 (0.0–10.8) |  0.0 (0.0–3.8) |  2.2 (0.0–7.0) |          20.3 |         198.0 |      0 |
| 24 | 1/4 | par     |  35/35 | 0.1263 / 0.0554 | 0.1772 / 0.0822 | 0.1271 / 0.0527 | 0.99 / 1.05 |   1.99 / 2.45 | 2.4 (0.0–11.2) |  0.0 (0.0–3.8) |  2.3 (0.0–7.4) |          21.9 |         241.5 |      0 |
| 24 | 1/4 | t2      |  35/35 | 0.1160 / 0.0402 | 0.1685 / 0.0699 | 0.1155 / 0.0378 | 1.00 / 1.06 |   1.99 / 2.70 | 2.4 (0.0–11.2) |  0.0 (0.0–3.8) |  2.3 (0.0–7.4) |          20.3 |         194.6 |      0 |
| 24 | 0   | par     |  17/17 | 0.0207 / 0.0126 | 0.0001 / 0.0001 | 0.0215 / 0.0123 | 0.96 / 1.03 |   1.05 / 0.99 | 3.2 (0.0–28.0) | 0.2 (0.0–12.1) | 3.0 (0.0–15.9) |          11.4 |          19.0 |      0 |
| 24 | 0   | t2      |  17/17 | 0.0158 / 0.0083 | 0.0000 / 0.0000 | 0.0154 / 0.0077 | 1.03 / 1.08 |   0.97 / 0.93 | 3.2 (0.0–28.0) | 0.2 (0.0–12.1) | 3.0 (0.0–15.9) |          11.1 |          18.9 |      0 |
<!-- compute_means: end -->

Buckets fixed by Solomon class, on 30 threads: the median and the range, in
percent.

<!-- compute_means: gap-fix-fixed -->
| ng | gap |             C1 |             C2 |             R1 |            R2 |           RC1 |           RC2 |
|----|-----|---------------:|---------------:|---------------:|--------------:|--------------:|--------------:|
| 8  | 1   |                |  0.0 (0.0–0.0) |  2.4 (2.2–8.8) | 0.0 (0.0–0.0) | 2.7 (2.2–3.3) | 0.0 (0.0–0.0) |
| 8  | 1/2 |                |  0.0 (0.0–0.0) |  2.8 (2.3–9.8) | 0.0 (0.0–0.0) | 2.8 (2.2–3.8) | 0.0 (0.0–0.0) |
| 8  | 1/4 |                |  0.0 (0.0–0.0) | 2.8 (2.5–10.9) | 0.0 (0.0–0.0) | 3.3 (2.4–5.6) | 0.0 (0.0–0.0) |
| 8  | 0   | 4.9 (2.7–30.3) | 0.0 (0.0–12.0) |  6.2 (6.2–6.2) |               |               |               |
| 16 | 1   |  4.4 (4.4–4.4) |  0.0 (0.0–0.0) |  2.5 (2.2–8.8) | 0.0 (0.0–0.0) | 2.7 (2.2–3.3) | 0.0 (0.0–0.0) |
| 16 | 1/2 |  4.4 (4.4–4.4) |  0.0 (0.0–0.0) |  2.8 (2.2–9.8) | 0.0 (0.0–0.0) | 2.8 (2.2–3.8) | 0.0 (0.0–0.0) |
| 16 | 1/4 |  4.4 (4.4–4.4) |  0.0 (0.0–0.0) | 2.8 (2.5–11.1) | 0.0 (0.0–0.0) | 3.2 (2.4–5.5) | 0.0 (0.0–0.0) |
| 16 | 0   | 5.6 (2.7–27.4) | 0.0 (0.0–15.2) |  5.9 (5.9–5.9) |               |               |               |
| 24 | 1   |                |                |  2.4 (2.2–9.8) | 0.0 (0.0–0.0) | 2.7 (2.2–3.3) | 0.0 (0.0–0.0) |
| 24 | 1/2 |                |                | 2.8 (2.3–10.8) | 0.0 (0.0–0.0) | 2.8 (2.2–3.8) | 0.0 (0.0–0.0) |
| 24 | 1/4 |                |                | 2.8 (2.5–11.2) | 0.0 (0.0–0.0) | 3.4 (2.4–5.5) | 0.0 (0.0–0.0) |
| 24 | 0   | 4.6 (2.8–28.0) |  0.0 (0.0–2.8) |  6.2 (6.2–6.2) |               |               |               |
<!-- compute_means: end -->

Closed to forward labels, likewise:

<!-- compute_means: gap-fix-closed-fw -->
| ng | gap |             C1 |            C2 |            R1 |            R2 |           RC1 |           RC2 |
|----|-----|---------------:|--------------:|--------------:|--------------:|--------------:|--------------:|
| 8  | 1   |                | 0.0 (0.0–0.0) | 0.0 (0.0–3.4) | 0.0 (0.0–0.0) | 0.0 (0.0–0.0) | 0.0 (0.0–0.0) |
| 8  | 1/2 |                | 0.0 (0.0–0.0) | 0.3 (0.0–3.7) | 0.0 (0.0–0.0) | 0.0 (0.0–0.0) | 0.0 (0.0–0.0) |
| 8  | 1/4 |                | 0.0 (0.0–0.0) | 0.3 (0.1–3.9) | 0.0 (0.0–0.0) | 0.2 (0.0–1.4) | 0.0 (0.0–0.0) |
| 8  | 0   |  0.8 (0.1–9.5) | 0.0 (0.0–4.6) | 1.0 (1.0–1.0) |               |               |               |
| 16 | 1   |  0.1 (0.1–0.1) | 0.0 (0.0–0.0) | 0.3 (0.0–3.5) | 0.0 (0.0–0.0) | 0.0 (0.0–0.0) | 0.0 (0.0–0.0) |
| 16 | 1/2 |  0.1 (0.1–0.1) | 0.0 (0.0–0.0) | 0.3 (0.0–3.5) | 0.0 (0.0–0.0) | 0.0 (0.0–0.0) | 0.0 (0.0–0.0) |
| 16 | 1/4 |  0.1 (0.1–0.1) | 0.0 (0.0–0.0) | 0.3 (0.1–3.6) | 0.0 (0.0–0.0) | 0.2 (0.0–1.3) | 0.0 (0.0–0.0) |
| 16 | 0   |  1.5 (0.1–8.8) | 0.0 (0.0–6.3) | 0.9 (0.9–0.9) |               |               |               |
| 24 | 1   |                |               | 0.0 (0.0–3.4) | 0.0 (0.0–0.0) | 0.0 (0.0–0.0) | 0.0 (0.0–0.0) |
| 24 | 1/2 |                |               | 0.3 (0.0–3.8) | 0.0 (0.0–0.0) | 0.0 (0.0–0.0) | 0.0 (0.0–0.0) |
| 24 | 1/4 |                |               | 0.3 (0.1–3.8) | 0.0 (0.0–0.0) | 0.3 (0.0–1.2) | 0.0 (0.0–0.0) |
| 24 | 0   | 0.6 (0.0–12.1) | 0.0 (0.0–0.8) | 1.2 (1.2–1.2) |               |               |               |
<!-- compute_means: end -->

Closed to backward labels:

<!-- compute_means: gap-fix-closed-bw -->
| ng | gap |             C1 |            C2 |            R1 |            R2 |           RC1 |           RC2 |
|----|-----|---------------:|--------------:|--------------:|--------------:|--------------:|--------------:|
| 8  | 1   |                | 0.0 (0.0–0.0) | 2.4 (2.2–5.4) | 0.0 (0.0–0.0) | 2.7 (2.2–3.3) | 0.0 (0.0–0.0) |
| 8  | 1/2 |                | 0.0 (0.0–0.0) | 2.5 (2.2–6.1) | 0.0 (0.0–0.0) | 2.8 (2.2–3.8) | 0.0 (0.0–0.0) |
| 8  | 1/4 |                | 0.0 (0.0–0.0) | 2.5 (2.3–7.0) | 0.0 (0.0–0.0) | 3.0 (2.4–4.2) | 0.0 (0.0–0.0) |
| 8  | 0   | 4.3 (2.7–20.9) | 0.0 (0.0–7.4) | 3.8 (3.8–3.8) |               |               |               |
| 16 | 1   |  4.2 (4.2–4.2) | 0.0 (0.0–0.0) | 2.4 (2.2–5.3) | 0.0 (0.0–0.0) | 2.7 (2.2–3.3) | 0.0 (0.0–0.0) |
| 16 | 1/2 |  4.2 (4.2–4.2) | 0.0 (0.0–0.0) | 2.5 (2.2–6.2) | 0.0 (0.0–0.0) | 2.8 (2.2–3.8) | 0.0 (0.0–0.0) |
| 16 | 1/4 |  4.2 (4.2–4.2) | 0.0 (0.0–0.0) | 2.5 (2.3–7.5) | 0.0 (0.0–0.0) | 3.0 (2.4–4.2) | 0.0 (0.0–0.0) |
| 16 | 0   | 4.2 (2.6–18.6) | 0.0 (0.0–8.8) | 3.7 (3.7–3.7) |               |               |               |
| 24 | 1   |                |               | 2.4 (2.2–6.4) | 0.0 (0.0–0.0) | 2.7 (2.2–3.3) | 0.0 (0.0–0.0) |
| 24 | 1/2 |                |               | 2.5 (2.2–7.0) | 0.0 (0.0–0.0) | 2.8 (2.2–3.8) | 0.0 (0.0–0.0) |
| 24 | 1/4 |                |               | 2.5 (2.3–7.4) | 0.0 (0.0–0.0) | 3.1 (2.4–4.2) | 0.0 (0.0–0.0) |
| 24 | 0   | 4.3 (2.8–15.9) | 0.0 (0.0–2.0) | 3.9 (3.9–3.9) |               |               |               |
<!-- compute_means: end -->

## Reproduce

```bash
# PathWyse 1.1.0 table, as on the README, and in full
python3 benchmarks/compute_means.py pathwyse11-summary
python3 benchmarks/compute_means.py pathwyse11
# PathWyse and bgspprc times and costs per instance, as CSV
python3 benchmarks/compute_means.py pathwyse11 --rows
# Prize-collecting tables, and their costs against the record's (fetched first)
benchmarks/fetch_prize_collecting.sh
python3 benchmarks/compute_means.py prize-collecting --pc benchmarks/prize-collecting
# Parallel pull labelling table
python3 benchmarks/compute_means.py rcspp
# Labelling direction and SIMD tables
python3 benchmarks/compute_means.py mode-ablation
# Arc elimination and bucket fixing tables
python3 benchmarks/compute_means.py gap-elim
python3 benchmarks/compute_means.py gap-fix
# Check every marked table and claim on the README and this page
python3 benchmarks/compute_means.py --check README.md docs/results.md
# Rewrite them from the CSVs after a rerun
python3 benchmarks/compute_means.py --write README.md docs/results.md
# Fetch the benchmark instances (once)
benchmarks/fetch_instances.sh
# Rerun both comparisons, job by job (hours): status lists the jobs
python3 benchmarks/run_comparison.py --out DIR status
# Rerun the elimination and fixing studies, likewise; their tables come from the
# report, and this page's from DIR/results/{elim,fix} copied to benchmarks/gap-study
python3 benchmarks/run_gap_study.py --out DIR status
python3 benchmarks/run_gap_study.py --out DIR report
# Rerun the direction and SIMD ablation, likewise; this page's tables come from
# DIR/results/modes/bgspprc.csv copied to benchmarks/mode-ablation
python3 benchmarks/run_mode_ablation.py --out DIR status
python3 benchmarks/run_mode_ablation.py --out DIR report
```
