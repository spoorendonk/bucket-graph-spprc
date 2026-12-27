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

The machine's kernel was updated between the two passes: the runs at 120 s are on
Linux 7.0.0-48 and those at 600 s on 7.0.0-56, so the counts at the two limits,
side by side below, are from different kernels. All times and memory peaks are from
the first.

- **Proofs and speed**: on two threads each, <!-- compute_means: prize-collecting-claim -->bgspprc proves 85 of the 96 optima in 120 s and PathWyse 86; with 600 s, 89 and 88. On the 85 that both prove in 120 s, the mean times (geometric, shifted by 0.1 s) are 0.568 s and 0.668 s<!-- compute_means: end -->.
- **By class**, over the instances that both prove in 120 s, `t2` against `PWBucket` by sgm is <!-- compute_means: prize-collecting-class-claim -->faster without time windows, at node limit 8, at capacity 40, at size 100; not faster with time windows, at node limit 18, at capacity 25, at size 50<!-- compute_means: end -->.

<!-- compute_means: prize-collecting -->
Proven elementary optima:

| arm      | proven in 120 s | no windows | windows | proven in 600 s | no windows | windows | the others at 120 s |
|----------|----------------:|-----------:|--------:|----------------:|-----------:|--------:|--------------------:|
| t2       |           85/96 |      37/48 |   48/48 |           89/96 |      41/48 |   48/48 |          11 TIMEOUT |
| par      |           85/96 |      37/48 |   48/48 |                 |            |         |          11 TIMEOUT |
| PWBucket |           86/96 |      38/48 |   48/48 |           88/96 |      40/48 |   48/48 |          10 TIMEOUT |

Times in seconds, geometric means shifted by 0.1 s and not:

| arm | rows both prove | time            | arm sgm 0.1 s | PWBucket | ratio | arm geo | PWBucket | ratio |
|-----|-----------------|-----------------|--------------:|---------:|------:|--------:|---------:|------:|
| t2  | 85              | setup and solve |         0.568 |    0.668 |  1.18 |   0.401 |    0.469 |  1.17 |
| t2  | 85              | wall            |         0.595 |    0.693 |  1.16 |   0.442 |    0.515 |  1.17 |
| par | 85              | setup and solve |         0.628 |    0.668 |  1.06 |   0.464 |    0.469 |  1.01 |
| par | 85              | wall            |         0.662 |    0.693 |  1.05 |   0.512 |    0.515 |  1.01 |

Instances proven within a factor of the faster arm's time:

| arms          | arm      | ≤ 1× | ≤ 2× | ≤ 5× | ≤ 10× | ≤ 100× | proven |
|---------------|----------|-----:|-----:|-----:|------:|-------:|-------:|
| t2, PWBucket  | t2       |  47% |  53% |  80% |   85% |    89% |    89% |
| t2, PWBucket  | PWBucket |  43% |  60% |  72% |   78% |    90% |    90% |
| par, PWBucket | par      |  44% |  52% |  78% |   84% |    89% |    89% |
| par, PWBucket | PWBucket |  46% |  61% |  74% |   83% |    90% |    90% |

Peak memory:

| arm      | geo MiB, 85 rows all prove | max of them | max of all |
|----------|---------------------------:|------------:|-----------:|
| t2       |                         40 |         172 |        358 |
| par      |                         54 |         599 |        836 |
| PWBucket |                         19 |         130 |        195 |

By class, times shifted by 0.1 s:

| class        |     | instances | t2 proven | par proven | PWBucket proven | both | t2 sgm | PWBucket sgm |
|--------------|-----|----------:|----------:|-----------:|----------------:|-----:|-------:|-------------:|
| time windows | no  |        48 |        37 |         37 |              38 |   37 |  0.967 |        1.446 |
| time windows | yes |        48 |        48 |         48 |              48 |   48 |  0.365 |        0.348 |
| node limit   | 8   |        48 |        48 |         48 |              48 |   48 |  0.151 |        0.535 |
| node limit   | 18  |        48 |        37 |         37 |              38 |   37 |  2.270 |        0.882 |
| capacity     | 25  |        48 |        47 |         47 |              47 |   47 |  0.447 |        0.271 |
| capacity     | 40  |        48 |        38 |         38 |              39 |   38 |  0.755 |        1.789 |
| size         | 50  |        48 |        44 |         44 |              45 |   44 |  0.333 |        0.310 |
| size         | 100 |        48 |        41 |         41 |              41 |   41 |  0.963 |        1.404 |
<!-- compute_means: end -->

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

## Arc elimination

Does eliminating bucket arcs at the root gap pay for itself over one more solve?
The Solomon RCSPP instances are the root pricing problems of a column generation
at convergence, where branch-cut-and-price eliminates arcs at the gap θ, the
optimal integer value less the root bound. Each run solves exactly (time T0),
eliminates at a gap (T_elim), and solves again **at the same costs** (T1). The
code, the build, the machine and the repetitions are those at the top of this
page.

- **Second solve**: with a root gap, <!-- compute_means: gap-elim-pay-claim -->T0/T1 is 0.97–1.03 over the table's lines with the means' shift and 1.00–1.11 without, and T_elim + T1 is 2.02–3.66 and 2.66–5.47 times T0; T_elim + T1 is below T0 on 0 of 1840 rows (instance, ng, gap, arm)<!-- compute_means: end -->.
- **Arcs removed**: with a root gap, per ng and gap, <!-- compute_means: gap-elim-shares-claim -->bound-based elimination removes a median of 1.2–4.9 % of the bucket arcs with jump arcs and 0.8–2.0 % without, label-based 21.9–26.3 % and 8.3–10.8 %<!-- compute_means: end -->.
- **Root gap 0**: on those instances, <!-- compute_means: gap-elim-zero-claim -->T0/T1 is 0.94–1.17 over the table's lines with the means' shift and 1.10–1.43 without, and T_elim + T1 is 1.10–3.05 and 1.18–3.72 times T0; T_elim + T1 is below T0 on 17 of 392 rows (instance, ng, gap, arm)<!-- compute_means: end -->.
- **Checks**: <!-- compute_means: gap-elim-status-claim -->all 2232 rows (instance, ng, gap, arm) finished within 120 s; each keeps the costs of one run, and in none of them the second solve ended at another cost than the first<!-- compute_means: end -->.

So over one more solve at the same costs and at this cutoff,
<!-- compute_means: gap-elim-verdict-claim -->elimination pays for itself on none of the table's 72 lines, by either mean<!-- compute_means: end -->.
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
| 8  | 1   | par     | bound       | jumps     |  40/40 | 0.1016 / 0.0562 | 0.1500 / 0.0991 | 0.1042 / 0.0562 | 0.97 / 1.00 |    2.23 / 2.79 |   1.2 (0.1–83.5) |  0.6 (0.0–15.3) |          25.9 |          85.2 |      0 |
| 8  | 1   | par     | bound       | nojumps   |  40/40 | 0.1010 / 0.0566 | 0.1485 / 0.0962 | 0.1033 / 0.0560 | 0.98 / 1.01 |    2.22 / 2.71 |   0.8 (0.0–83.1) |   0.0 (0.0–0.0) |          26.9 |          82.1 |      0 |
| 8  | 1   | par     | label       | jumps     |  40/40 | 0.1014 / 0.0560 | 0.2876 / 0.2197 | 0.1023 / 0.0538 | 0.99 / 1.04 |    3.54 / 4.97 |  21.9 (0.5–84.7) |  9.7 (0.5–21.7) |          33.9 |          96.3 |      0 |
| 8  | 1   | par     | label       | nojumps   |  40/40 | 0.0988 / 0.0546 | 0.2736 / 0.2069 | 0.1010 / 0.0534 | 0.98 / 1.02 |    3.48 / 4.86 |   8.3 (0.0–84.2) |   0.0 (0.0–0.0) |          32.3 |          91.1 |      0 |
| 8  | 1   | t2      | bound       | jumps     |  40/40 | 0.0923 / 0.0474 | 0.1406 / 0.0887 | 0.0906 / 0.0434 | 1.02 / 1.09 |    2.22 / 2.83 |   1.2 (0.1–83.5) |  0.6 (0.0–15.3) |          26.4 |          77.9 |      0 |
| 8  | 1   | t2      | bound       | nojumps   |  40/40 | 0.0924 / 0.0474 | 0.1393 / 0.0872 | 0.0907 / 0.0436 | 1.02 / 1.09 |    2.20 / 2.80 |   0.8 (0.0–83.1) |   0.0 (0.0–0.0) |          27.6 |          75.1 |      0 |
| 8  | 1   | t2      | label       | jumps     |  40/40 | 0.0922 / 0.0473 | 0.2762 / 0.2088 | 0.0899 / 0.0441 | 1.03 / 1.07 |    3.66 / 5.47 |  21.9 (0.5–84.7) |  9.7 (0.5–21.7) |          34.4 |          89.3 |      0 |
| 8  | 1   | t2      | label       | nojumps   |  40/40 | 0.0923 / 0.0474 | 0.2640 / 0.1961 | 0.0903 / 0.0441 | 1.02 / 1.07 |    3.52 / 5.20 |   8.3 (0.0–84.2) |   0.0 (0.0–0.0) |          33.2 |          84.8 |      0 |
| 8  | 1/2 | par     | bound       | jumps     |  40/40 | 0.1014 / 0.0555 | 0.1495 / 0.0966 | 0.1035 / 0.0552 | 0.98 / 1.01 |    2.22 / 2.76 |   1.2 (0.4–86.6) |  0.6 (0.0–15.6) |          26.1 |          84.7 |      0 |
| 8  | 1/2 | par     | bound       | nojumps   |  40/40 | 0.1027 / 0.0574 | 0.1471 / 0.0951 | 0.1027 / 0.0559 | 1.00 / 1.03 |    2.17 / 2.66 |   0.8 (0.0–86.3) |   0.0 (0.0–0.0) |          26.7 |          82.9 |      0 |
| 8  | 1/2 | par     | label       | jumps     |  40/40 | 0.1019 / 0.0564 | 0.2445 / 0.1903 | 0.1014 / 0.0525 | 1.01 / 1.07 |    3.11 / 4.41 |  24.7 (0.5–87.7) | 10.5 (0.5–21.9) |          34.3 |          97.5 |      0 |
| 8  | 1/2 | par     | label       | nojumps   |  40/40 | 0.1028 / 0.0574 | 0.2318 / 0.1766 | 0.1014 / 0.0527 | 1.01 / 1.09 |    2.96 / 4.09 |   8.8 (0.0–87.2) |   0.0 (0.0–0.0) |          32.1 |          92.0 |      0 |
| 8  | 1/4 | par     | bound       | jumps     |  40/40 | 0.1022 / 0.0566 | 0.1493 / 0.0977 | 0.1048 / 0.0566 | 0.98 / 1.00 |    2.21 / 2.75 |   1.2 (0.5–87.8) |  0.6 (0.0–15.7) |          26.1 |          84.1 |      0 |
| 8  | 1/4 | par     | bound       | nojumps   |  40/40 | 0.1014 / 0.0561 | 0.1487 / 0.0960 | 0.1021 / 0.0555 | 0.99 / 1.01 |    2.20 / 2.72 |   0.8 (0.0–87.5) |   0.0 (0.0–0.0) |          26.7 |          82.0 |      0 |
| 8  | 1/4 | par     | label       | jumps     |  40/40 | 0.1000 / 0.0562 | 0.2309 / 0.1799 | 0.1013 / 0.0533 | 0.99 / 1.06 |    3.05 / 4.26 |  25.0 (0.6–88.7) | 11.0 (0.4–21.9) |          34.3 |          98.2 |      0 |
| 8  | 1/4 | par     | label       | nojumps   |  40/40 | 0.1014 / 0.0569 | 0.2199 / 0.1673 | 0.1010 / 0.0523 | 1.00 / 1.09 |    2.89 / 3.96 |   8.9 (0.0–88.4) |   0.0 (0.0–0.0) |          32.2 |          91.7 |      0 |
| 8  | 0   | par     | bound       | jumps     |  16/16 | 0.0197 / 0.0128 | 0.0071 / 0.0045 | 0.0198 / 0.0104 | 1.00 / 1.23 |    1.35 / 1.27 |  18.8 (0.7–96.4) |  3.7 (0.0–35.8) |          15.6 |          40.6 |      0 |
| 8  | 0   | par     | bound       | nojumps   |  16/16 | 0.0192 / 0.0126 | 0.0057 / 0.0044 | 0.0196 / 0.0101 | 0.98 / 1.24 |    1.30 / 1.30 |  11.6 (0.6–96.4) |   0.0 (0.0–0.0) |          15.2 |          42.1 |      0 |
| 8  | 0   | par     | label       | jumps     |  16/16 | 0.0190 / 0.0121 | 0.0360 / 0.0263 | 0.0163 / 0.0087 | 1.17 / 1.38 |    2.67 / 3.15 | 37.5 (12.6–96.5) |  8.5 (0.0–38.3) |          19.9 |          54.0 |      0 |
| 8  | 0   | par     | label       | nojumps   |  16/16 | 0.0195 / 0.0129 | 0.0305 / 0.0225 | 0.0176 / 0.0090 | 1.11 / 1.43 |    2.40 / 2.72 |  28.7 (2.7–96.5) |   0.0 (0.0–0.0) |          18.2 |          51.5 |      0 |
| 8  | 0   | t2      | bound       | jumps     |  16/16 | 0.0160 / 0.0096 | 0.0068 / 0.0038 | 0.0155 / 0.0068 | 1.03 / 1.41 |    1.37 / 1.23 |  18.8 (0.7–96.4) |  3.7 (0.0–35.8) |          16.5 |          42.6 |      0 |
| 8  | 0   | t2      | bound       | nojumps   |  16/16 | 0.0160 / 0.0096 | 0.0050 / 0.0037 | 0.0154 / 0.0067 | 1.04 / 1.42 |    1.25 / 1.27 |  11.6 (0.6–96.4) |   0.0 (0.0–0.0) |          16.3 |          43.5 |      0 |
| 8  | 0   | t2      | label       | jumps     |  16/16 | 0.0160 / 0.0096 | 0.0348 / 0.0252 | 0.0157 / 0.0069 | 1.02 / 1.38 |    3.05 / 3.72 | 37.5 (12.6–96.5) |  8.5 (0.0–38.3) |          20.8 |          55.3 |      0 |
| 8  | 0   | t2      | label       | nojumps   |  16/16 | 0.0160 / 0.0096 | 0.0287 / 0.0209 | 0.0155 / 0.0068 | 1.03 / 1.40 |    2.68 / 3.25 |  28.7 (2.7–96.5) |   0.0 (0.0–0.0) |          19.5 |          53.0 |      0 |
| 16 | 1   | par     | bound       | jumps     |  40/40 | 0.1777 / 0.0815 | 0.2647 / 0.1500 | 0.1820 / 0.0811 | 0.98 / 1.01 |    2.12 / 2.86 |   2.4 (0.1–83.6) |  0.7 (0.0–16.7) |          28.5 |         172.8 |      0 |
| 16 | 1   | par     | bound       | nojumps   |  40/40 | 0.1799 / 0.0836 | 0.2632 / 0.1497 | 0.1815 / 0.0811 | 0.99 / 1.03 |    2.08 / 2.79 |   1.2 (0.0–83.2) |   0.0 (0.0–0.0) |          29.0 |         170.7 |      0 |
| 16 | 1   | par     | label       | jumps     |  40/40 | 0.1780 / 0.0806 | 0.4058 / 0.2925 | 0.1787 / 0.0769 | 1.00 / 1.05 |    2.90 / 4.72 |  22.8 (0.5–84.7) | 10.9 (0.4–22.5) |          36.6 |         185.0 |      0 |
| 16 | 1   | par     | label       | nojumps   |  40/40 | 0.1806 / 0.0825 | 0.3922 / 0.2769 | 0.1805 / 0.0777 | 1.00 / 1.06 |    2.79 / 4.42 |   8.9 (0.0–84.2) |   0.0 (0.0–0.0) |          34.6 |         179.0 |      0 |
| 16 | 1   | t2      | bound       | jumps     |  40/40 | 0.1700 / 0.0704 | 0.2547 / 0.1379 | 0.1685 / 0.0651 | 1.01 / 1.08 |    2.08 / 2.93 |   2.4 (0.1–83.6) |  0.7 (0.0–16.7) |          28.9 |         157.7 |      0 |
| 16 | 1   | t2      | bound       | nojumps   |  40/40 | 0.1697 / 0.0704 | 0.2521 / 0.1353 | 0.1682 / 0.0652 | 1.01 / 1.08 |    2.06 / 2.90 |   1.2 (0.0–83.2) |   0.0 (0.0–0.0) |          29.8 |         154.8 |      0 |
| 16 | 1   | t2      | label       | jumps     |  40/40 | 0.1698 / 0.0703 | 0.3949 / 0.2807 | 0.1679 / 0.0666 | 1.01 / 1.06 |    2.93 / 5.13 |  22.8 (0.5–84.7) | 10.9 (0.4–22.5) |          37.2 |         170.1 |      0 |
| 16 | 1   | t2      | label       | nojumps   |  40/40 | 0.1698 / 0.0704 | 0.3806 / 0.2648 | 0.1682 / 0.0666 | 1.01 / 1.06 |    2.84 / 4.87 |   8.9 (0.0–84.2) |   0.0 (0.0–0.0) |          35.4 |         164.5 |      0 |
| 16 | 1/2 | par     | bound       | jumps     |  40/40 | 0.1792 / 0.0814 | 0.2637 / 0.1465 | 0.1812 / 0.0799 | 0.99 / 1.02 |    2.09 / 2.81 |   2.7 (0.4–86.8) |  0.7 (0.0–17.0) |          28.7 |         172.8 |      0 |
| 16 | 1/2 | par     | bound       | nojumps   |  40/40 | 0.1791 / 0.0822 | 0.2628 / 0.1466 | 0.1811 / 0.0802 | 0.99 / 1.03 |    2.08 / 2.78 |   1.2 (0.0–86.5) |   0.0 (0.0–0.0) |          29.0 |         168.9 |      0 |
| 16 | 1/2 | par     | label       | jumps     |  40/40 | 0.1784 / 0.0833 | 0.3753 / 0.2708 | 0.1800 / 0.0776 | 0.99 / 1.07 |    2.74 / 4.32 |  25.2 (0.6–87.9) | 11.6 (0.5–22.7) |          37.1 |         186.6 |      0 |
| 16 | 1/2 | par     | label       | nojumps   |  40/40 | 0.1792 / 0.0819 | 0.3589 / 0.2529 | 0.1796 / 0.0771 | 1.00 / 1.06 |    2.63 / 4.15 |   9.4 (0.0–87.4) |   0.0 (0.0–0.0) |          34.6 |         180.1 |      0 |
| 16 | 1/4 | par     | bound       | jumps     |  40/40 | 0.1782 / 0.0807 | 0.2638 / 0.1472 | 0.1820 / 0.0799 | 0.98 / 1.01 |    2.10 / 2.84 |   2.8 (0.5–88.0) |  0.7 (0.0–17.1) |          29.0 |         175.5 |      0 |
| 16 | 1/4 | par     | bound       | nojumps   |  40/40 | 0.1809 / 0.0845 | 0.2621 / 0.1451 | 0.1822 / 0.0806 | 0.99 / 1.05 |    2.06 / 2.69 |   1.3 (0.0–87.8) |   0.0 (0.0–0.0) |          28.9 |         171.8 |      0 |
| 16 | 1/4 | par     | label       | jumps     |  40/40 | 0.1784 / 0.0820 | 0.3635 / 0.2604 | 0.1801 / 0.0770 | 0.99 / 1.07 |    2.67 / 4.25 |  25.5 (0.6–89.1) | 11.7 (0.4–22.8) |          37.3 |         189.8 |      0 |
| 16 | 1/4 | par     | label       | nojumps   |  40/40 | 0.1785 / 0.0799 | 0.3487 / 0.2437 | 0.1790 / 0.0762 | 1.00 / 1.05 |    2.58 / 4.12 |   9.6 (0.0–88.7) |   0.0 (0.0–0.0) |          34.8 |         181.9 |      0 |
| 16 | 0   | par     | bound       | jumps     |  16/16 | 0.0476 / 0.0178 | 0.0080 / 0.0047 | 0.0493 / 0.0154 | 0.97 / 1.16 |    1.19 / 1.28 |  16.6 (0.7–96.5) |  2.5 (0.0–26.6) |          16.6 |          62.1 |      0 |
| 16 | 0   | par     | bound       | nojumps   |  16/16 | 0.0489 / 0.0191 | 0.0068 / 0.0050 | 0.0498 / 0.0164 | 0.98 / 1.17 |    1.14 / 1.31 |   7.9 (0.1–96.4) |   0.0 (0.0–0.0) |          16.4 |          66.0 |      0 |
| 16 | 0   | par     | label       | jumps     |  16/16 | 0.0494 / 0.0189 | 0.0457 / 0.0297 | 0.0456 / 0.0135 | 1.08 / 1.40 |    1.70 / 2.65 |  36.8 (6.4–96.5) |  7.1 (0.1–31.0) |          21.0 |          74.7 |      0 |
| 16 | 0   | par     | label       | nojumps   |  16/16 | 0.0486 / 0.0186 | 0.0394 / 0.0249 | 0.0449 / 0.0135 | 1.08 / 1.37 |    1.57 / 2.36 |  28.8 (0.2–96.5) |   0.0 (0.0–0.0) |          19.9 |          75.4 |      0 |
| 16 | 0   | t2      | bound       | jumps     |  16/16 | 0.0439 / 0.0144 | 0.0074 / 0.0040 | 0.0430 / 0.0106 | 1.02 / 1.36 |    1.13 / 1.18 |  16.6 (0.7–96.5) |  2.5 (0.0–26.6) |          17.5 |          60.3 |      0 |
| 16 | 0   | t2      | bound       | nojumps   |  16/16 | 0.0438 / 0.0143 | 0.0062 / 0.0040 | 0.0429 / 0.0105 | 1.02 / 1.36 |    1.10 / 1.23 |   7.9 (0.1–96.4) |   0.0 (0.0–0.0) |          17.6 |          67.2 |      0 |
| 16 | 0   | t2      | label       | jumps     |  16/16 | 0.0439 / 0.0143 | 0.0442 / 0.0282 | 0.0431 / 0.0106 | 1.02 / 1.35 |    1.82 / 3.21 |  36.8 (6.4–96.5) |  7.1 (0.1–31.0) |          22.0 |          74.9 |      0 |
| 16 | 0   | t2      | label       | nojumps   |  16/16 | 0.0439 / 0.0144 | 0.0381 / 0.0237 | 0.0426 / 0.0106 | 1.03 / 1.35 |    1.66 / 2.82 |  28.8 (0.2–96.5) |   0.0 (0.0–0.0) |          20.9 |          76.7 |      0 |
| 24 | 1   | par     | bound       | jumps     |  35/35 | 0.1741 / 0.0738 | 0.2583 / 0.1380 | 0.1774 / 0.0725 | 0.98 / 1.02 |    2.07 / 2.88 |   3.8 (0.0–84.8) |  2.0 (0.0–15.9) |          27.1 |         196.7 |      0 |
| 24 | 1   | par     | bound       | nojumps   |  35/35 | 0.1738 / 0.0738 | 0.2566 / 0.1351 | 0.1786 / 0.0732 | 0.97 / 1.01 |    2.06 / 2.85 |   1.8 (0.0–84.4) |   0.0 (0.0–0.0) |          27.4 |         196.3 |      0 |
| 24 | 1   | par     | label       | jumps     |  35/35 | 0.1742 / 0.0717 | 0.3853 / 0.2690 | 0.1747 / 0.0689 | 1.00 / 1.04 |    2.81 / 4.86 |  23.9 (0.0–85.6) | 11.7 (0.0–21.8) |          34.9 |         198.1 |      0 |
| 24 | 1   | par     | label       | nojumps   |  35/35 | 0.1750 / 0.0733 | 0.3727 / 0.2541 | 0.1757 / 0.0696 | 1.00 / 1.05 |    2.72 / 4.55 |  10.0 (0.0–85.0) |   0.0 (0.0–0.0) |          32.9 |         198.3 |      0 |
| 24 | 1   | t2      | bound       | jumps     |  35/35 | 0.1659 / 0.0629 | 0.2488 / 0.1260 | 0.1645 / 0.0574 | 1.01 / 1.10 |    2.04 / 2.96 |   3.8 (0.0–84.8) |  2.0 (0.0–15.9) |          27.6 |         178.3 |      0 |
| 24 | 1   | t2      | bound       | nojumps   |  35/35 | 0.1660 / 0.0629 | 0.2467 / 0.1242 | 0.1642 / 0.0575 | 1.01 / 1.09 |    2.02 / 2.94 |   1.8 (0.0–84.4) |   0.0 (0.0–0.0) |          28.3 |         180.9 |      0 |
| 24 | 1   | t2      | label       | jumps     |  35/35 | 0.1658 / 0.0627 | 0.3754 / 0.2581 | 0.1638 / 0.0588 | 1.01 / 1.07 |    2.84 / 5.26 |  23.9 (0.0–85.6) | 11.7 (0.0–21.8) |          35.5 |         178.2 |      0 |
| 24 | 1   | t2      | label       | nojumps   |  35/35 | 0.1660 / 0.0628 | 0.3612 / 0.2425 | 0.1642 / 0.0587 | 1.01 / 1.07 |    2.74 / 4.98 |  10.0 (0.0–85.0) |   0.0 (0.0–0.0) |          33.6 |         178.0 |      0 |
| 24 | 1/2 | par     | bound       | jumps     |  35/35 | 0.1754 / 0.0738 | 0.2571 / 0.1347 | 0.1765 / 0.0710 | 0.99 / 1.04 |    2.03 / 2.81 |   4.5 (0.0–88.0) |  2.5 (0.0–16.2) |          27.6 |         203.8 |      0 |
| 24 | 1/2 | par     | bound       | nojumps   |  35/35 | 0.1745 / 0.0747 | 0.2556 / 0.1348 | 0.1781 / 0.0720 | 0.98 / 1.04 |    2.05 / 2.80 |   1.9 (0.0–87.6) |   0.0 (0.0–0.0) |          27.7 |         204.2 |      0 |
| 24 | 1/2 | par     | label       | jumps     |  35/35 | 0.1758 / 0.0753 | 0.3608 / 0.2505 | 0.1751 / 0.0687 | 1.00 / 1.10 |    2.64 / 4.38 |  25.9 (0.0–88.6) | 12.4 (0.0–22.0) |          35.2 |         203.4 |      0 |
| 24 | 1/2 | par     | label       | nojumps   |  35/35 | 0.1745 / 0.0741 | 0.3442 / 0.2305 | 0.1738 / 0.0680 | 1.00 / 1.09 |    2.55 / 4.14 |  10.6 (0.0–88.2) |   0.0 (0.0–0.0) |          33.0 |         200.9 |      0 |
| 24 | 1/4 | par     | bound       | jumps     |  35/35 | 0.1752 / 0.0737 | 0.2584 / 0.1372 | 0.1765 / 0.0718 | 0.99 / 1.03 |    2.05 / 2.86 |   4.9 (0.0–89.3) |  2.6 (0.0–16.3) |          27.4 |         192.8 |      0 |
| 24 | 1/4 | par     | bound       | nojumps   |  35/35 | 0.1744 / 0.0737 | 0.2546 / 0.1340 | 0.1758 / 0.0704 | 0.99 / 1.05 |    2.03 / 2.80 |   2.0 (0.0–89.0) |   0.0 (0.0–0.0) |          27.5 |         203.8 |      0 |
| 24 | 1/4 | par     | label       | jumps     |  35/35 | 0.1761 / 0.0761 | 0.3528 / 0.2413 | 0.1747 / 0.0684 | 1.01 / 1.11 |    2.59 / 4.19 |  26.3 (0.0–89.7) | 12.4 (0.0–22.1) |          35.3 |         204.9 |      0 |
| 24 | 1/4 | par     | label       | nojumps   |  35/35 | 0.1735 / 0.0722 | 0.3375 / 0.2243 | 0.1743 / 0.0680 | 1.00 / 1.06 |    2.53 / 4.16 |  10.8 (0.0–89.3) |   0.0 (0.0–0.0) |          32.9 |         204.9 |      0 |
| 24 | 0   | par     | bound       | jumps     |  17/17 | 0.0264 / 0.0161 | 0.0075 / 0.0050 | 0.0270 / 0.0147 | 0.98 / 1.10 |    1.28 / 1.34 |  15.3 (0.9–96.1) |  2.9 (0.0–28.0) |          16.1 |          42.2 |      0 |
| 24 | 0   | par     | bound       | nojumps   |  17/17 | 0.0255 / 0.0163 | 0.0063 / 0.0051 | 0.0273 / 0.0149 | 0.94 / 1.10 |    1.30 / 1.35 |   8.9 (0.2–95.5) |   0.0 (0.0–0.0) |          16.0 |          42.5 |      0 |
| 24 | 0   | par     | label       | jumps     |  17/17 | 0.0259 / 0.0159 | 0.0405 / 0.0290 | 0.0241 / 0.0126 | 1.07 / 1.26 |    2.38 / 2.85 | 36.1 (12.7–96.3) |  9.7 (0.6–31.0) |          20.8 |          55.1 |      0 |
| 24 | 0   | par     | label       | nojumps   |  17/17 | 0.0258 / 0.0157 | 0.0341 / 0.0246 | 0.0243 / 0.0128 | 1.06 / 1.23 |    2.15 / 2.58 |  25.8 (1.4–95.7) |   0.0 (0.0–0.0) |          19.4 |          52.1 |      0 |
| 24 | 0   | t2      | bound       | jumps     |  17/17 | 0.0224 / 0.0128 | 0.0072 / 0.0044 | 0.0216 / 0.0103 | 1.03 / 1.24 |    1.26 / 1.28 |  15.3 (0.9–96.1) |  2.9 (0.0–28.0) |          17.0 |          42.7 |      0 |
| 24 | 0   | t2      | bound       | nojumps   |  17/17 | 0.0224 / 0.0128 | 0.0056 / 0.0040 | 0.0213 / 0.0102 | 1.05 / 1.26 |    1.18 / 1.25 |   8.9 (0.2–95.5) |   0.0 (0.0–0.0) |          17.1 |          43.8 |      0 |
| 24 | 0   | t2      | label       | jumps     |  17/17 | 0.0224 / 0.0127 | 0.0394 / 0.0279 | 0.0228 / 0.0105 | 0.98 / 1.21 |    2.63 / 3.29 | 36.1 (12.7–96.3) |  9.7 (0.6–31.0) |          21.8 |          56.0 |      0 |
| 24 | 0   | t2      | label       | nojumps   |  17/17 | 0.0225 / 0.0128 | 0.0329 / 0.0233 | 0.0228 / 0.0104 | 0.99 / 1.23 |    2.34 / 2.89 |  25.8 (1.4–95.7) |   0.0 (0.0–0.0) |          20.4 |          53.6 |      0 |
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

- **Second solve**: with a root gap, <!-- compute_means: gap-fix-pay-claim -->T0/T1 is 0.98–1.02 over the table's lines with the means' shift and 0.96–1.06 without, and T_fix + T1 is 1.94–2.11 and 2.48–2.66 times T0; T_fix + T1 is below T0 on 0 of 690 rows (instance, ng, gap, threads)<!-- compute_means: end -->.
- **Labels**: <!-- compute_means: gap-fix-work-claim -->the second solve creates, compares and keeps exactly as many labels as the first on 690 of 690 rows with a root gap and 94 of 98 rows without; on the others no count changes by more than 0.08 %<!-- compute_means: end -->. Where the counts are equal, fixing saved no labelling, and T0/T1 away from 1 is not its doing.
- **Buckets fixed**: with a root gap, per ng and gap, <!-- compute_means: gap-fix-shares-claim -->a median of 0.0–2.4 % of the buckets is fixed, 0.0–0.0 % closed to forward and 0.0–2.3 % to backward labels; no bucket is fixed on 342 of the 342 rows (instance, ng, gap, threads) with wide time windows (the classes ending in 2) and on 0 of the 348 rows with tight ones<!-- compute_means: end -->. The medians are those on 30 threads.
- **Root gap 0**: on those instances, <!-- compute_means: gap-fix-zero-claim -->T0/T1 is 0.93–1.04 over the table's lines with the means' shift and 0.99–1.09 without, and T_fix + T1 is 0.96–1.08 and 0.92–1.02 times T0; T_fix + T1 is below T0 on 66 of 98 rows (instance, ng, gap, threads)<!-- compute_means: end -->. There <!-- compute_means: gap-fix-zero-step-claim -->T_fix is at most 0.2 ms, and on 64 of the 66 rows below T0 the second solve's counts of labels are the first's<!-- compute_means: end -->, so being below T0 is no sign of a saving. Fixing is quick because the first solve's cutoff is above the gap, so its bounds serve. At the other gaps T_fix includes labelling again, up to the gap.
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
| 8  | 1   | par     |  40/40 | 0.1028 / 0.0569 | 0.1394 / 0.0832 | 0.1030 / 0.0567 | 1.00 / 1.00 |   2.08 / 2.48 |  0.0 (0.0–8.8) |  0.0 (0.0–3.4) |  0.0 (0.0–5.4) |          24.2 |          82.3 |      0 |
| 8  | 1   | t2      |  40/40 | 0.0923 / 0.0474 | 0.1297 / 0.0746 | 0.0907 / 0.0448 | 1.02 / 1.06 |   2.10 / 2.54 |  0.0 (0.0–8.8) |  0.0 (0.0–3.4) |  0.0 (0.0–5.4) |          24.4 |          75.1 |      0 |
| 8  | 1/2 | par     |  40/40 | 0.1015 / 0.0564 | 0.1379 / 0.0829 | 0.1036 / 0.0573 | 0.98 / 0.99 |   2.11 / 2.50 |  0.0 (0.0–9.8) |  0.0 (0.0–3.7) |  0.0 (0.0–6.1) |          24.0 |          81.4 |      0 |
| 8  | 1/2 | t2      |  40/40 | 0.0921 / 0.0473 | 0.1293 / 0.0737 | 0.0907 / 0.0447 | 1.02 / 1.06 |   2.10 / 2.52 |  0.0 (0.0–9.8) |  0.0 (0.0–3.7) |  0.0 (0.0–6.1) |          24.4 |          75.1 |      0 |
| 8  | 1/4 | par     |  40/40 | 0.1009 / 0.0558 | 0.1383 / 0.0821 | 0.1029 / 0.0557 | 0.98 / 1.00 |   2.11 / 2.49 | 0.0 (0.0–10.9) |  0.0 (0.0–3.9) |  0.0 (0.0–7.0) |          24.2 |          81.7 |      0 |
| 8  | 1/4 | t2      |  40/40 | 0.0921 / 0.0473 | 0.1290 / 0.0734 | 0.0905 / 0.0447 | 1.02 / 1.06 |   2.10 / 2.52 | 0.0 (0.0–10.9) |  0.0 (0.0–3.9) |  0.0 (0.0–7.0) |          24.3 |          75.1 |      0 |
| 8  | 0   | par     |  16/16 | 0.0191 / 0.0125 | 0.0001 / 0.0001 | 0.0194 / 0.0125 | 0.99 / 1.00 |   1.02 / 1.01 | 4.5 (0.0–30.3) |  0.4 (0.0–9.5) | 3.8 (0.0–20.9) |          13.5 |          32.5 |      0 |
| 8  | 0   | t2      |  16/16 | 0.0160 / 0.0096 | 0.0000 / 0.0000 | 0.0154 / 0.0087 | 1.04 / 1.09 |   0.96 / 0.92 | 4.5 (0.0–30.3) |  0.4 (0.0–9.5) | 3.8 (0.0–20.9) |          14.2 |          33.4 |      0 |
| 16 | 1   | par     |  40/40 | 0.1804 / 0.0828 | 0.2513 / 0.1273 | 0.1809 / 0.0815 | 1.00 / 1.02 |   2.00 / 2.54 |  1.1 (0.0–8.8) |  0.0 (0.0–3.5) |  1.1 (0.0–5.3) |          26.6 |         169.8 |      0 |
| 16 | 1   | t2      |  40/40 | 0.1701 / 0.0706 | 0.2418 / 0.1178 | 0.1687 / 0.0670 | 1.01 / 1.05 |   1.99 / 2.64 |  1.1 (0.0–8.8) |  0.0 (0.0–3.5) |  1.1 (0.0–5.3) |          26.9 |         154.8 |      0 |
| 16 | 1/2 | par     |  40/40 | 0.1800 / 0.0817 | 0.2508 / 0.1292 | 0.1816 / 0.0818 | 0.99 / 1.00 |   2.00 / 2.60 |  1.1 (0.0–9.8) |  0.0 (0.0–3.5) |  1.1 (0.0–6.2) |          26.7 |         170.8 |      0 |
| 16 | 1/2 | t2      |  40/40 | 0.1701 / 0.0705 | 0.2413 / 0.1168 | 0.1688 / 0.0670 | 1.01 / 1.05 |   1.99 / 2.63 |  1.1 (0.0–9.8) |  0.0 (0.0–3.5) |  1.1 (0.0–6.2) |          26.8 |         153.9 |      0 |
| 16 | 1/4 | par     |  40/40 | 0.1799 / 0.0806 | 0.2509 / 0.1266 | 0.1817 / 0.0802 | 0.99 / 1.00 |   2.00 / 2.59 | 1.2 (0.0–11.1) |  0.0 (0.0–3.6) |  1.2 (0.0–7.5) |          26.6 |         173.0 |      0 |
| 16 | 1/4 | t2      |  40/40 | 0.1704 / 0.0707 | 0.2413 / 0.1162 | 0.1689 / 0.0670 | 1.01 / 1.06 |   1.99 / 2.62 | 1.2 (0.0–11.1) |  0.0 (0.0–3.6) |  1.2 (0.0–7.5) |          26.8 |         151.7 |      0 |
| 16 | 0   | par     |  16/16 | 0.0492 / 0.0186 | 0.0001 / 0.0001 | 0.0498 / 0.0188 | 0.99 / 0.99 |   1.01 / 1.02 | 3.7 (0.0–27.4) |  0.2 (0.0–8.8) | 3.4 (0.0–18.6) |          14.7 |          59.1 |      0 |
| 16 | 0   | t2      |  16/16 | 0.0439 / 0.0144 | 0.0000 / 0.0000 | 0.0435 / 0.0134 | 1.01 / 1.07 |   0.99 / 0.93 | 3.7 (0.0–27.4) |  0.2 (0.0–8.8) | 3.4 (0.0–18.6) |          15.4 |          57.2 |      0 |
| 24 | 1   | par     |  35/35 | 0.1748 / 0.0748 | 0.2429 / 0.1170 | 0.1780 / 0.0739 | 0.98 / 1.01 |   1.97 / 2.57 |  2.2 (0.0–9.8) |  0.0 (0.0–3.4) |  2.2 (0.0–6.4) |          25.4 |         197.9 |      0 |
| 24 | 1   | t2      |  35/35 | 0.1660 / 0.0629 | 0.2353 / 0.1066 | 0.1644 / 0.0594 | 1.01 / 1.06 |   1.95 / 2.66 |  2.2 (0.0–9.8) |  0.0 (0.0–3.4) |  2.2 (0.0–6.4) |          25.6 |         180.8 |      0 |
| 24 | 1/2 | par     |  35/35 | 0.1740 / 0.0724 | 0.2436 / 0.1153 | 0.1785 / 0.0753 | 0.98 / 0.96 |   1.98 / 2.66 | 2.3 (0.0–10.8) |  0.0 (0.0–3.8) |  2.2 (0.0–7.0) |          25.4 |         203.2 |      0 |
| 24 | 1/2 | t2      |  35/35 | 0.1660 / 0.0629 | 0.2347 / 0.1051 | 0.1645 / 0.0595 | 1.01 / 1.06 |   1.94 / 2.64 | 2.3 (0.0–10.8) |  0.0 (0.0–3.8) |  2.2 (0.0–7.0) |          25.5 |         178.1 |      0 |
| 24 | 1/4 | par     |  35/35 | 0.1750 / 0.0739 | 0.2436 / 0.1155 | 0.1784 / 0.0748 | 0.98 / 0.99 |   1.97 / 2.59 | 2.4 (0.0–11.2) |  0.0 (0.0–3.8) |  2.3 (0.0–7.4) |          25.5 |         204.3 |      0 |
| 24 | 1/4 | t2      |  35/35 | 0.1660 / 0.0631 | 0.2346 / 0.1048 | 0.1647 / 0.0596 | 1.01 / 1.06 |   1.94 / 2.63 | 2.4 (0.0–11.2) |  0.0 (0.0–3.8) |  2.3 (0.0–7.4) |          25.6 |         173.9 |      0 |
| 24 | 0   | par     |  17/17 | 0.0258 / 0.0165 | 0.0001 / 0.0001 | 0.0276 / 0.0163 | 0.93 / 1.01 |   1.08 / 1.00 | 3.2 (0.0–28.0) | 0.2 (0.0–12.1) | 3.0 (0.0–15.9) |          14.0 |          33.1 |      0 |
| 24 | 0   | t2      |  17/17 | 0.0224 / 0.0128 | 0.0000 / 0.0000 | 0.0216 / 0.0119 | 1.04 / 1.08 |   0.97 / 0.93 | 3.2 (0.0–28.0) | 0.2 (0.0–12.1) | 3.0 (0.0–15.9) |          14.9 |          34.0 |      0 |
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
```
