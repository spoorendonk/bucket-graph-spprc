# bucket-graph-spprc

<!-- docs:start -->
*Bucket graph labeling for the shortest path problem with resource constraints*

[![Docs](https://img.shields.io/badge/docs-spoorendonk.dk%2Fbucket--graph--spprc-6d28d9.svg)](https://spoorendonk.dk/bucket-graph-spprc/)
[![arXiv](https://img.shields.io/badge/arXiv-2606.30847-b31b1b.svg)](https://arxiv.org/abs/2606.30847)
[![DOI](https://zenodo.org/badge/DOI/10.5281/zenodo.20819208.svg)](https://doi.org/10.5281/zenodo.20819208)
[![License: MIT](https://img.shields.io/badge/License-MIT-blue.svg)](https://github.com/spoorendonk/bucket-graph-spprc/blob/main/LICENSE)

Header-only C++ library and CLI: the bucket graph labeling algorithm of Sadykov, Uchoa & Pessoa
(2021), with extensions from Sadykov et al. (2026), for the Shortest Path Problem with Resource
Constraints (SPPRC) and vehicle routing variants. Paper: [arXiv:2606.30847](https://arxiv.org/abs/2606.30847).

<!-- figure:start -->
<p align="center"><picture>
  <source media="(prefers-color-scheme: dark)" srcset="docs/figures/bucket-graph-dark.svg">
  <img src="docs/figures/bucket-graph-light.svg" alt="The bucket graph of a small SPPRC, its optimal path highlighted." width="640">
</picture><br>
<em>The bucket graph of a small SPPRC: each vertex's time window cut into buckets, the bucket arcs, and the optimal path.</em></p>
<!-- figure:end -->

## Problem

Given a directed graph $G = (V, A)$ with source $s$, sink $t$, reduced arc costs $\bar c_a$,
a set $\mathcal S$ of standard resources and a set $\mathcal R$ of other resources, the
resource constrained shortest path problem (RCSP) is

$$
\begin{aligned}
\min \quad & \sum_{k=1}^{n} \bar c_{a_k} + \sum_{R \in \mathcal R} R(P) \\
\text{s.t.} \quad
& \tau^r_0 = l^r_{v_0} && \forall r \in \mathcal S \\
& \tau^r_k = \max\lbrace l^r_{v_k},\ \tau^r_{k-1} + q^r_{a_k} \rbrace && \forall r \in \mathcal S,\ k = 1, \dots, n \\
& \tau^r_k \le u^r_{v_k} && \forall r \in \mathcal S,\ k = 0, \dots, n \\
& P = (v_0, a_1, v_1, \dots, a_n, v_n) \in \mathcal P
\end{aligned}
$$

over the $s$–$t$ paths $\mathcal P$ ($v_0 = s$, $v_n = t$), not necessarily elementary. A
standard resource $r$ (time, load) consumes $q^r_a$ per arc and has a window $[l^r_v, u^r_v]$
per vertex. A resource $R$ maps a path to $\mathbb R \cup \lbrace \infty \rbrace$, and
$R(P) = \infty$ implies $R(P') = \infty$ for every extension $P'$ of $P$ (Sadykov et al., 2026,
§2); a standard resource is one too, $0$ within its windows and $\infty$ outside, set out as
rows above.

- **Main resources**: one or two standard resources.
- **ng-paths** (feasibility): a path may not return to a vertex while it is in the path's ng-memory.
- **Limited-memory rank-1 cuts** (cost): charge their duals.

## Method

Sadykov, Uchoa & Pessoa's (2021) algorithm with the resource interface of Sadykov et al.
(2026); new here is an open, header-only implementation whose resources compose at compile time.

1. **Buckets**: each vertex's main-resource window is cut into about ξ = 100 buckets, ξ
   doubled when dominance gets expensive; bucket and jump arcs join them.
2. **Labeling**, forward or bidirectional to a midpoint, one strongly connected component
   at a time; a new label is checked for dominance (SIMD) against its bucket and those below.
3. **Completion bounds** fix buckets and eliminate bucket arcs on no path within the gap.
4. **Concatenation** joins forward and backward labels across the arcs at the midpoint.
5. **Multi-stage pricing**: two heuristic stages, then exact; on request, every path within a gap.
6. **Resources** are types with the meta-solver's seven functions (a C++ concept); standard,
   ng-path, rank-1 cut, cumulative cost and pickup-and-delivery resources are built in.

[Method](docs/internals.md) has the math, the pseudocode and the references.

## Results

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

Setup: 45 spprclib, 31 Roberti and 56 Solomon RCSPP instances, less any that a note under the
table names, 120 s each, AMD Ryzen 9 3950X; bgspprc v0.3.0 at its defaults and PathWyse 1.1.0's
two algorithms, both on **two threads** and on the same pure ng-relaxation with the same ng sets.
Times are setup plus solve, medians of three runs, unsolved counted as 120 s; sgm is their
geometric mean shifted by 0.01 s, geo unshifted; ratio above 1: bgspprc faster, q1–q3 its spread
over the instances. bgspprc was measured at commit 7acaf7d on 2026-12-29; PathWyse's rows, here and
below, are from runs of 2026-12-24 to 27 ([setup and full table](docs/results.md)).

At two threads each, bgspprc is <!-- compute_means: pathwyse11-claim -->1.09×–27.67× faster than PathWyse 1.1.0 in every cell and solves at least as many instances in each<!-- compute_means: end -->.
It <!-- compute_means: pathwyse11-memory-claim -->uses 1.19×–2.25× the peak memory of PathWyse 1.1.0 in every cell<!-- compute_means: end -->, by geometric mean,
and its 30 threads are <!-- compute_means: pathwyse11-threads-claim -->1.05×–1.16× slower than two at every set and ng<!-- compute_means: end -->.
On 30 threads it is <!-- compute_means: pull-claim -->1.32×–1.67× faster than parallel pull labelling at every ng<!-- compute_means: end --> on the Solomon RCSPP set,
by the times that Petersen & Spoorendonk (2025) published for 32 threads, not rerun here.

On [prize-collecting instances](docs/results.md#prize-collecting-instances), solved to a proven elementary
optimum on two threads each, <!-- compute_means: prize-collecting-claim -->bgspprc proves 88 of the 96 optima in 120 s and PathWyse 86; with 600 s, 91 and 88. On the 86 that both prove in 120 s, the mean times (geometric, shifted by 0.1 s) are 0.314 s and 0.708 s<!-- compute_means: end -->.

On 311 root-node pricing problems of VRPSolver with its limited-memory rank-1 cuts (Sadykov, Uchoa
& Pessoa [2021](https://doi.org/10.1287/trsc.2020.0985); Sadykov et al.
[2026](https://inria.hal.science/hal-05486295v2)), bgspprc finds VRPSolver's optimum on every one, and
by geometric mean the two take about the same time:

| cuts (memory, number) | files | bgspprc sgm (s) | VRPSolver sgm (s) | bgspprc / VRPSolver (q1–q3) |
|-----------------------|------:|----------------:|------------------:|----------------------------:|
| none                  |    66 |           0.627 |             0.378 |            1.69 (1.47–1.87) |
| vertex, 1–200         |    58 |           0.961 |             0.939 |            1.02 (0.83–1.24) |
| vertex, 201–400       |    35 |           2.094 |             2.626 |            0.80 (0.72–0.91) |
| vertex, over 400      |    20 |           1.636 |             2.410 |            0.68 (0.62–0.71) |
| arc, 1–200            |    29 |           0.548 |             0.437 |            1.26 (1.21–1.35) |
| arc, 201–400          |    48 |           0.880 |             0.825 |            1.07 (0.97–1.19) |
| arc, over 400         |    55 |           1.651 |             1.785 |            0.92 (0.82–1.09) |
| all                   |   311 |           1.022 |             0.947 |            1.09 (0.83–1.35) |

Here a ratio above 1 means that bgspprc takes longer. Both label symmetrically on one thread, on
VRPSolver's bucket arcs and grid, but **on different machines, and nothing is scaled**: VRPSolver's times
came with the problems, so the ratios do not show which code is faster. They are its labelling call
alone, while bgspprc's include its setup; for the solve alone the ratio over all files is 1.00
([setup and full table](docs/results.md#vrpsolvers-pricing-problems)).

Known issue: v0.2.0 can miss or misprice paths; use v0.3.0 ([known issues](docs/results.md#known-issues)).

## Usage

```bash
git clone https://github.com/spoorendonk/bucket-graph-spprc.git && cd bucket-graph-spprc
cmake -B build && cmake --build build
```

Solve with ng-sets of size 8: `cost=` is the best reduced cost, the next line one optimal path's vertices:

```console
$ ./build/bgspprc-solve --ng 8 tests/fixtures/spprclib/B-n45-k6-54.sppcc
B-n45-k6-54                     sppcc  n=46    arcs=1980    theta=-1e-06  cost=-135225.000  paths=1    54.4ms
  0 24 17 36 17 24 17 36 10 36 17 24 17 36 17 24 17 45
```

More: [quick reference](docs/quickref.md) (every command), [options](docs/options.md) (and instance formats), [results](docs/results.md), [method](docs/internals.md), [C++ reference](docs/cpp.md) (CMake, an example, the API).

## Citing

The paper, and the software by its concept DOI:

```bibtex
@misc{spoorendonk2026bgspprc,
  title         = {bucket-graph-spprc: an extensible C++ library for the shortest
                   path problem with resource constraints},
  author        = {Spoorendonk, Simon},
  year          = {2026},
  eprint        = {2606.30847},
  archivePrefix = {arXiv},
  primaryClass  = {math.OC},
  url           = {https://arxiv.org/abs/2606.30847}
}
@software{spoorendonk2026bgspprcsoftware,
  title   = {bucket-graph-spprc: a header-only C++ bucket graph labeling library for the SPPRC},
  author  = {Spoorendonk, Simon},
  year    = {2026},
  version = {0.3.0},
  doi     = {10.5281/zenodo.20819208},
  url     = {https://doi.org/10.5281/zenodo.20819208}
}
```

The concept DOI resolves to the latest release; its Zenodo page lists each version's own DOI.
GitHub's *Cite this repository* reads `CITATION.cff`.

## License

MIT. See [LICENSE](https://github.com/spoorendonk/bucket-graph-spprc/blob/main/LICENSE).
