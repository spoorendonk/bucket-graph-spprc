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

<!-- compute_means: summary -->
| set      | ng | bgspprc sgm (s) | PathWyse sgm (s) | ratio (95% CI)     | bgspprc faster / tied / slower | solved (bgspprc / PathWyse) |
|----------|---:|----------------:|-----------------:|-------------------:|-------------------------------:|----------------------------:|
| spprclib |  8 |       **0.917** |            1.522 |  1.32× (1.16–1.55) |                    31 / 12 / 2 |           **44** / 42 of 45 |
| spprclib | 16 |       **2.048** |            4.284 |  1.73× (1.45–2.11) |                    34 / 11 / 0 |           **40** / 38 of 45 |
| spprclib | 24 |       **5.838** |           10.590 |  1.69× (1.41–2.06) |                    29 / 14 / 2 |           **38** / 31 of 45 |
| roberti  |  8 |       **0.551** |            2.330 |  2.15× (1.58–3.05) |                     28 / 2 / 1 |           **31** / 30 of 31 |
| roberti  | 16 |       **3.176** |            8.796 |  2.35× (1.91–2.88) |                     28 / 3 / 0 |       **28** / **28** of 31 |
| roberti  | 24 |      **14.813** |           26.824 |  1.76× (1.43–2.22) |                    19 / 11 / 1 |           **23** / 19 of 31 |
<!-- compute_means: end -->

Setup: 45 spprclib and 31 Roberti instances, 120 s each, AMD Ryzen 9 3950X; bgspprc v0.2.0 on
32 threads, PathWyse 0.2.0 on one, patched to the same ng-relaxation; ratio above 1: bgspprc
faster ([metrics](docs/results.md)).
The defaults have since moved to ξ = 100 buckets per vertex, a midpoint fixed in the middle and a symmetric backward stopping rule, in the library and so in the CLI
([#211](https://github.com/spoorendonk/bucket-graph-spprc/issues/211#issuecomment-7422487326), [#224](https://github.com/spoorendonk/bucket-graph-spprc/issues/224#issuecomment-7425023925)).

bgspprc is <!-- compute_means: pathwyse-claim -->1.32×–2.35× faster than PathWyse in every cell and solves at least as many instances in each<!-- compute_means: end -->;
it is <!-- compute_means: pull-claim -->1.92×–2.40× slower than parallel pull labelling at every ng<!-- compute_means: end -->
on the Solomon RCSPP set, by the times Petersen & Spoorendonk (2025) published, not rerun here.
[Results](docs/results.md): that comparison, the mode ablation and the commands for every table.

Known issue: v0.2.0 prices at the base costs after a bucket-arc rebuild ([known issues](docs/results.md#known-issues)).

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
  version = {0.2.0},
  doi     = {10.5281/zenodo.20819208},
  url     = {https://doi.org/10.5281/zenodo.20819208}
}
```

The concept DOI resolves to the latest release; its Zenodo page lists each version's own DOI.
GitHub's *Cite this repository* reads `CITATION.cff`.

## License

MIT. See [LICENSE](https://github.com/spoorendonk/bucket-graph-spprc/blob/main/LICENSE).
