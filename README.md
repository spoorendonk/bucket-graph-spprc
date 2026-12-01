<p align="center"><picture>
  <source media="(prefers-color-scheme: dark)" srcset="docs/figures/logo-dark.svg">
  <img src="docs/figures/logo-light.svg" alt="" height="72">
</picture></p>

# bucket-graph-spprc

<!-- docs:start -->
[![Docs](https://img.shields.io/badge/docs-spoorendonk.dk%2Fbucket--graph--spprc-6d28d9.svg)](https://spoorendonk.dk/bucket-graph-spprc/)
[![arXiv](https://img.shields.io/badge/arXiv-2606.30847-b31b1b.svg)](https://arxiv.org/abs/2606.30847)
[![DOI](https://zenodo.org/badge/DOI/10.5281/zenodo.20819208.svg)](https://doi.org/10.5281/zenodo.20819208)
[![License: MIT](https://img.shields.io/badge/License-MIT-blue.svg)](https://github.com/spoorendonk/bucket-graph-spprc/blob/main/LICENSE)

Header-only C++ library and CLI implementing the bucket graph labeling algorithm for the
Shortest Path Problem with Resource Constraints (SPPRC) and vehicle routing variants. Based on
Sadykov, Uchoa & Pessoa (2021) with extensions from Sadykov et al. (2026), it accompanies the
paper [arXiv:2606.30847](https://arxiv.org/abs/2606.30847).

<!-- figure:start -->
<p align="center"><picture>
  <source media="(prefers-color-scheme: dark)" srcset="docs/figures/bucket-graph-dark.svg">
  <img src="docs/figures/bucket-graph-light.svg" alt="The bucket graph of a small SPPRC, its optimal path highlighted." width="640">
</picture><br>
<em>The bucket graph of a small SPPRC: each vertex's time window cut into buckets, the bucket arcs, and the optimal path.</em></p>
<!-- figure:end -->

## Problem

Given a directed graph $G = (V, A)$ with a source $s$ and a sink $t$, reduced arc costs
$\bar c_a$ and a set $\mathcal R$ of resources, the resource constrained shortest path
problem (RCSP) is

$$
\min_{P \in \mathcal P} \ \bar c(P) = \sum_{a \in P} \bar c_a + \sum_{R \in \mathcal R} R(P),
$$

where $\mathcal P$ holds the paths from $s$ to $t$, which need not be elementary. A resource
$R$ maps a path to a cost in $\mathbb R \cup \lbrace \infty \rbrace$, and $R(P) = \infty$
implies $R(P') = \infty$ for every extension $P'$ of $P$ (Sadykov et al., 2026, §2). A
standard resource $r$ (time, load) has a consumption $q^r_a$ per arc and a window
$[l^r_v, u^r_v]$ per vertex. Along $P = (v_0, a_1, v_1, \dots, a_n, v_n)$ it accumulates

$$
t^r_0 = l^r_{v_0}, \qquad t^r_k = \max\lbrace l^r_{v_k},\ t^r_{k-1} + q^r_{a_k} \rbrace, \quad k = 1, \dots, n,
$$

and $R(P) = 0$ if $t^r_k \le u^r_{v_k}$ for every $k$, else $\infty$. One or two standard
resources are the main resources. ng-paths are a feasibility resource: a path may not return
to a vertex while that vertex is in the path's ng-memory. Limited-memory rank-1 cuts are cost
resources that charge their duals.

## Method

The algorithm is Sadykov, Uchoa & Pessoa's (2021), with the resource interface of Sadykov
et al. (2026); new here is an open, header-only implementation whose resources compose at
compile time.

1. **Buckets**: each vertex's window over the main resources is cut into buckets, about
   ξ = 25 per vertex, ξ doubled when dominance gets expensive; bucket and jump arcs join them.
2. **Labeling**, forward or bidirectional to a midpoint, one strongly connected component
   at a time; a new label is checked for dominance (SIMD) against its bucket and those below.
3. **Completion bounds** prove which buckets and bucket arcs lie on no path within the gap:
   buckets are fixed and arcs eliminated for later solves.
4. **Concatenation** joins forward and backward labels across the arcs at the midpoint.
5. **Multi-stage pricing**: two heuristic stages before the exact one, and enumeration of
   every path within a gap on request.
6. **Resources** are types with the meta-solver's seven functions, a C++ concept; standard,
   ng-path, rank-1 cut, cumulative cost and pickup-and-delivery resources are built in.

[Method](docs/internals.md) has the math, the pseudocode and the references.

## Results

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

Setup: 45 spprclib and 31 Roberti instances, 120 s per instance, shifted geometric mean
(sgm) with shift 1 s, timeouts at 120 s; bgspprc's default parallel bidirectional build
against PathWyse `d53c01b`, patched to the same pure ng-relaxation; the CSVs of v0.2.0.
Ratio = (PathWyse sgm + 1) / (bgspprc sgm + 1).

bgspprc is 1.3×–2.35× faster than PathWyse in every cell and solves at least as many
instances. It is 1.9×–2.4× slower than parallel pull labelling (Petersen & Spoorendonk,
2025) on the Solomon RCSPP set; [Results](docs/results.md) has that comparison, the mode
ablation and the commands that reproduce every table.

## Usage

Needs CMake 3.25 and a C++23 compiler: GCC 14, Clang 18 or Apple clang 17 on.

```bash
git clone https://github.com/spoorendonk/bucket-graph-spprc.git && cd bucket-graph-spprc
cmake -B build && cmake --build build
```

Solve a test instance with ng-sets of size 8; the result line gives the best path's reduced
cost, the line under it the vertices of one optimal path:

```console
$ ./build/bgspprc-solve --ng 8 tests/fixtures/spprclib/B-n45-k6-54.sppcc
B-n45-k6-54                     sppcc  n=46    arcs=1980    theta=-1e-06  cost=-135225.000  paths=1    54.4ms
  0 17 24 17 36 17 24 17 36 10 36 17 24 17 36 17 24 45
```

From C++, fetch the release with CMake and describe the problem in a `ProblemView`:

```cmake
include(FetchContent)
FetchContent_Declare(bgspprc GIT_REPOSITORY https://github.com/spoorendonk/bucket-graph-spprc.git
                             GIT_TAG v0.2.0)
FetchContent_MakeAvailable(bgspprc)
target_link_libraries(your_target PRIVATE bgspprc)
```

```cpp
#include <bgspprc/solver.h>
#include <print>
using namespace bgspprc;

ProblemView pv;  // a view of arrays you own: they and pv must outlive the solver
pv.n_vertices = n;  pv.source = 0;  pv.sink = n - 1;
pv.n_arcs = m;  pv.arc_from = from.data();  pv.arc_to = to.data();  pv.arc_base_cost = cost.data();
pv.n_resources = 1;  pv.arc_resource = &time_ptr;  pv.vertex_lb = &lb_ptr;  pv.vertex_ub = &ub_ptr;

Solver<EmptyPack> solver(pv, EmptyPack{});
solver.set_stage(Stage::Exact);  // a heuristic stage's empty result proves nothing
solver.build();
for (auto& p : solver.solve()) std::println("cost={} arcs={}", p.reduced_cost, p.arcs.size());
```

v0.2.0 prices at the base costs after a rebuild of the bucket arcs: see the
[CHANGELOG](https://github.com/spoorendonk/bucket-graph-spprc/blob/main/CHANGELOG.md#known-issues-in-020).
More: [quick reference](docs/quickref.md) · [options](docs/options.md) ·
[results](docs/results.md) · [method](docs/internals.md) · [C++ reference](docs/cpp.md).

## Citing

The paper, and the software by its concept DOI, which resolves to the latest release:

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
  title  = {bucket-graph-spprc: a header-only C++ bucket graph labeling library for the SPPRC},
  author = {Spoorendonk, Simon},
  year   = {2026},
  doi    = {10.5281/zenodo.20819208},
  url    = {https://doi.org/10.5281/zenodo.20819208}
}
```

To pin the code and the tables, cite a version DOI instead: v0.2.0 is
[10.5281/zenodo.24137027](https://doi.org/10.5281/zenodo.24137027). GitHub's *Cite this
repository* reads `CITATION.cff`.

## License

MIT. See [LICENSE](https://github.com/spoorendonk/bucket-graph-spprc/blob/main/LICENSE).
