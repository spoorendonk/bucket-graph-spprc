# bucket-graph-spprc

<!-- docs:start -->
*Bucket graph labeling for the shortest path problem with resource constraints*

[![Docs](https://img.shields.io/badge/docs-spoorendonk.dk%2Fbucket--graph--spprc-6d28d9.svg)](https://spoorendonk.dk/bucket-graph-spprc/)
[![arXiv](https://img.shields.io/badge/arXiv-2606.30847-b31b1b.svg)](https://arxiv.org/abs/2606.30847)
[![DOI](https://zenodo.org/badge/DOI/10.5281/zenodo.20819208.svg)](https://doi.org/10.5281/zenodo.20819208)
[![License: MIT](https://img.shields.io/badge/License-MIT-blue.svg)](https://github.com/spoorendonk/bucket-graph-spprc/blob/main/LICENSE)

Header-only C++ library and CLI: the bucket graph labeling algorithm of
[Sadykov et al. (2021)](https://doi.org/10.1287/trsc.2020.0985), with extensions from
[Sadykov et al. (2026)](https://inria.hal.science/hal-05486295v2), for the Shortest Path Problem with
Resource Constraints (SPPRC) and vehicle routing variants. Paper:
[Spoorendonk (2026)](https://arxiv.org/abs/2606.30847).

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
$R(P) = \infty$ implies $R(P') = \infty$ for every extension $P'$ of $P$
([Sadykov et al. (2026)](https://inria.hal.science/hal-05486295v2), §2); a standard resource is one too, $0$ within its windows and $\infty$ outside, set out as
rows above.

- **Main resources**: one or two standard resources.
- **ng-paths** (feasibility): a path may not return to a vertex while it is in the path's ng-memory.
- **Limited-memory rank-1 cuts** (cost): charge their duals.

## Method

The algorithm of [Sadykov et al. (2021)](https://doi.org/10.1287/trsc.2020.0985) with the resource
interface of [Sadykov et al. (2026)](https://inria.hal.science/hal-05486295v2); new here is an open,
header-only implementation whose resources compose at compile time.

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

Geometric means of the times in seconds, shifted by 0.01 s. A ratio is the geometric
mean of the other solver's time over bgspprc's, 0.01 s added to both: above 1, bgspprc is faster. PathWyse 1.1.0 ([Salani et al. (2024)](https://doi.org/10.1080/10556788.2023.2296978)) is the faster of its two algorithms on each row, and its `PWBucket` on
prize-collecting; both solvers have two threads. VRPSolver ([Sadykov et al. (2021)](https://doi.org/10.1287/trsc.2020.0985),
[Sadykov et al. (2026)](https://inria.hal.science/hal-05486295v2)) ran on another machine.

- **PathWyse**, against [each of its two algorithms](docs/results.md#pathwyse): bgspprc is <!-- compute_means: pathwyse11-claim -->1.09×–27.67× faster than PathWyse 1.1.0 in every cell and solves at least as many instances in each<!-- compute_means: end -->.
- **Prize-collecting**, to a proven elementary optimum: <!-- compute_means: prize-collecting-claim -->bgspprc proves 88 of the 96 optima in 120 s and PathWyse 86; with 600 s, 91 and 88. On the 86 that both prove in 120 s, the mean times are 0.224 s and 0.537 s<!-- compute_means: end -->.
- **VRPSolver**, on its root-node pricing problems with rank-1 cuts: the same optimum on every file, and about the same time once bgspprc's setup, which VRPSolver's times leave out, is set aside. bgspprc does better the more cuts there are.
- **Symmetric labelling** on CVRP pricing, on one thread: <!-- compute_means: symmetric-claim -->1.38×–1.62× faster than two directions, and faster on all 147 solves<!-- compute_means: end -->.
- **Parallel pull labelling** ([Petersen and Spoorendonk (2025)](https://arxiv.org/abs/2511.01397)), on 30 threads: bgspprc is <!-- compute_means: pull-claim -->1.32×–1.67× faster than parallel pull labelling at every ng<!-- compute_means: end -->.

[All results](docs/results.md). Use v0.3.0: v0.2.0 can miss or misprice paths.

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
