# Method

The bucket graph labeling algorithm of Sadykov, Uchoa and Pessoa [1], with
the resource interface of the bucket graph meta-solver [2]. The README states
the problem; this page gives the label, each component's math and its
algorithm, and the features with their defaults.

## Labels and their extension

A forward label $L = (v, c, q, s)$ is a partial path from $s$ to $v$: its
reduced cost $c$, its main resources $q$ (one or two standard resources) and
the states $s = (s_R)_R$ of the other resources. Extending it along an arc
$a = (v, w)$ gives

$$
\begin{aligned}
q'_r &= \max\lbrace l^r_w,\ q_r + q^r_a \rbrace, \quad \text{infeasible if } q'_r > u^r_w,\\
(s'_R, \delta_R) &= \mathrm{ext}_R(s_R, a), \qquad
c' = c + \bar c_a + \textstyle\sum_R \delta_R,
\end{aligned}
$$

and a resource returns $\delta_R = \infty$ for an infeasible extension. A
backward label from $t$ extends against the arc:
$q'_r = \min\lbrace u^r_v,\ q_r - q^r_a \rbrace$, infeasible below $l^r_v$.
$L_1$ dominates $L_2$ at the same vertex when

$$
c_1 + \textstyle\sum_R \mathrm{dom}_R(s_1, s_2) \le c_2
\quad\text{and}\quad q_1 \le q_2 \ \text{(forward; } \ge \text{ backward)}.
$$

A resource is a type with the meta-solver's seven functions (`symmetric`,
`init_state`, `extend_along_arc`, `extend_to_vertex`, `domination_cost`,
`concatenation_cost`, `min_domination_cost`), checked by a C++ concept, and a
`ResourcePack` composes them at compile time.

## Features

| Feature | Default | Options (CLI; library) |
|---|---|---|
| [Bucket steps](#bucket-graph) | ξ = 25 buckets per vertex; the CLI's per format in `--help` | `--steps`, `--xi`, `--auto-steps`; `Options::bucket_steps`, `Options::xi` |
| [A+ ξ-doubling](#bucket-graph) | on in `Solver` | none |
| [Jump arcs](#bucket-graph) | on | `--no-jump-arcs`; `Options::no_jump_arcs` |
| [Direction](#bidirectional-labeling-and-concatenation) | bidirectional | `--mono`; `Options::bidirectional` |
| [Parallel bidirectional](#bidirectional-labeling-and-concatenation) | on, with a parallel executor | `--no-parallel-bidir`; `Options::parallel_bidir` |
| [Executor](#labeling) | CLI: thread pool; library: sequential | `--no-parallel`; `Solver`'s `Exec` |
| [SIMD dominance](#labeling) | on with libstdc++ | `bgspprc-solve-nosimd`; `BGSPPRC_DISABLE_SIMD` |
| [Label cap](#labeling) | 500000 labels per SCC | `--max-scc-labels`; `Options::max_scc_labels` |
| [Threshold θ](#completion-bounds-fixing-and-elimination) | −1e−6 | `--theta`; `Options::theta` |
| [Stages](#stages) | CLI: exact; library: Heuristic1 | `--stage`; `Solver::set_stage` |
| [Enumeration](#stages) | off; at most 5000000 labels | `Solver::enumerate(gap)`, `Stage::Enumerate`; `Options::max_enum_labels` |
| [ng-paths](#ng-paths) | off; the CLI's per format in `--help` | `--ng K`, `--ng-metric`; `NgPathResource` |
| [Rank-1 cuts](#rank-1-cuts) | none | `R1CResource::set_cuts` |

## Bucket graph

The main resources' window at each vertex is cut into buckets of width
$\Delta_r$; a label lands in bucket $b(L) = (v, \lfloor (q_r - l^r_v) /
\Delta_r \rfloor_r)$. A step left at 0 is the range over $\xi^{1/n}$, with
$n$ the number of main resources, rounded to 0.1 [1, §6.3]. A *bucket arc*
joins bucket $b$ of $v$ to the buckets of $w$ that a label of $b$ can reach
along $(v, w)$. Once arcs are eliminated, a *jump arc* lets a label of $b$
take an arc whose bucket arc from $b$ is gone but not from a later bucket $b'$
of $v$: the label moves to $b'$, its main resources raised to the lower bound
of $b'$, and takes the arc from there.

```text
A+ (on an exact solve, not cut by the label cap, that finds nothing):
  if dominance checks per kept label, over the exact solves since the last
      check, > 500 and arcs per vertex < 10000:
    ξ ← 2ξ  (steps ÷ 2 in 1D, ÷ √2 in 2D); rebuild the grid; solve again
```

## Labeling

The bucket graph's strongly connected components are labelled in
topological order. $\bar c_{\text{best}}(b)$ is the cheapest label of bucket
$b$, which lets dominance skip a bucket whole.

```text
for each SCC C in topological order:
  repeat until no label of C is left to extend:
    for each bucket b of C, by its lower bound:
      for each label L of b not yet extended:
        for each bucket arc and jump arc (b, a, b') not eliminated:
          L' ← extend(L, a); skip if infeasible or b(L') is fixed
          for each bucket b'' ≤ b(L') of the same vertex
              with c_best(b'') + min_dom ≤ c(L'):
            if a label of b'' dominates L': drop L', next arc
          insert L' into b(L') by cost; drop the labels of b(L') it dominates
```

The dominance scan over a bucket's labels runs on SIMD lanes where the
standard library has `<experimental/simd>`. A solve that reaches the label cap
in an SCC stops extending there, and is then not exact.

## Bidirectional labeling and concatenation

Forward labels are extended up to a midpoint $\mu$ of the first main resource,
backward labels down to it; with a parallel executor the two directions run
at once. Concatenation is across an arc [2]: a forward label $L_f$ at $v$ not
extended further is taken along $(v, w)$ and joined with each backward label
$L_b$ at $w$:

$$
c(L_f \oplus_a L_b) = c(L'_f) + c(L_b) + \textstyle\sum_R \mathrm{conc}_R(s'_f, s_b),
\qquad q'_f \le q_b,
$$

so every path is joined exactly once. A path below θ is returned.

## Completion bounds, fixing and elimination

The completion bound of a bucket is the cheapest way on from it, over bucket
and jump arcs, ignoring every resource but the main ones:

$$
\mathrm{fw}(b) = \min_{(b, a, b')} \bigl(\bar c_a + \mathrm{fw}(b')\bigr),
\qquad \mathrm{fw}(b) = 0 \text{ at the sink},
$$

computed per SCC in reverse topological order, relaxed inside an SCC until it
settles. With $g$ the gap given to `fix_buckets` and `eliminate_arcs`
(UB − LB in column generation [1, eq. (16)]), bucket $b$ is fixed when
$c_{\text{best}}(b) + \mathrm{fw}(b) > g$ (bidirectionally, also its
backward pair and $c_{\text{best}}(b) + c^{\text{bw}}_{\text{best}}(b) > g$),
and a bucket arc is eliminated when no path through it can be below $g$
[1, §4]. Every solve returns only paths below the threshold θ. Fixed buckets and eliminated arcs stay out of later solves; a
change of costs keeps them but proves nothing new until the next exact solve.

## Stages

```text
Heuristic1: one label per bucket, the cheapest
Heuristic2: dominance on cost and the main resources only
Exact:      full dominance; an empty result proves no path below θ
Enumerate:  no dominance; every path below the bound, up to the label
            limit: the gap of enumerate(gap), or θ for solve() at this stage
Solver: Heuristic1 → Heuristic2 after an empty solve or the 4th,
        Heuristic2 → Exact after an empty solve or 11 more
```

## ng-paths

Each vertex $v$ has an ng-set $N(v) \ni v$ [3]. The state is the set $M$ of
vertices the path may not return to:

$$
M' = (M \cap N(w)) \cup \lbrace w \rbrace, \quad \text{infeasible if } w \in M,
\qquad \mathrm{dom}(M_1, M_2) = 0 \text{ if } M_1 \subseteq M_2, \text{ else } \infty.
$$

$M$ is stored in 32 bits, one per member of the current vertex's $N(v)$,
remapped at each extension, and one for the destination mark [2, §4.2.2], so
$|N(v)| \le 31$.

## Rank-1 cuts

A limited-memory rank-1 cut $c$ [9] has numerators $k_v$ over a denominator
$d \in [2, 8]$, a memory (arcs, or vertices) and a dual $\sigma_c \le 0$,
charged as $\beta_c = -\sigma_c \ge 0$. Its state is the running sum
$s \in \lbrace 0, \dots, d - 1 \rbrace$; an arc out of the memory resets it to
0, and arriving at $w$

$$
s' = (s + k_w) \bmod d, \qquad \delta = \beta_c \left\lfloor \frac{s + k_w}{d} \right\rfloor,
\qquad \mathrm{dom}_c(s_1, s_2) = \begin{cases}\beta_c & s_1 > s_2\\ 0 & \text{else.}\end{cases}
$$

Each cut's sum is a field of $\lceil \log_2 d \rceil$ bits, packed in cut order
into 64-bit words (`BasicR1C*<Words>`; a 1-bit numerator-1 cut takes an XOR
toggle). `set_cuts` takes `R1Cut` (multipliers, arc memory) or `R1VertexCut`
(vertex memory: an arc keeps the sum when both ends are in memory or $C$);
refusals throw `R1CError`. The global layout, from `set_cuts(cuts, n_vertices,
n_arcs)`, places every cut at every vertex; the per-vertex one, from the
`ProblemView` overloads, places a cut only where its memory reaches, so a
state is read through `field(cut, vertex)`. `fit(cuts, view)` packs as
the per-vertex `set_cuts` does, without throwing for room.

## References

1. Sadykov, Uchoa, Pessoa (2021). *A bucket graph-based labeling algorithm
   with application to vehicle routing*. Transportation Science 55(1):4–28.
   [doi:10.1287/trsc.2020.0985](https://doi.org/10.1287/trsc.2020.0985)
2. Sadykov, Froger, Uchoa, Pessoa, Bulhões, de Araujo (2026). *Bucket graph
   meta-solver for the resource constrained shortest path problem*.
   [hal-05486295](https://inria.hal.science/hal-05486295v2)
3. Baldacci, Mingozzi, Roberti (2011). *New route relaxation and pricing
   strategies for the vehicle routing problem*. Operations Research
   59(5):1269–1283.
   [doi:10.1287/opre.1110.0975](https://doi.org/10.1287/opre.1110.0975)
4. Pessoa, Sadykov, Uchoa, Vanderbeck (2020). *A generic exact solver for
   vehicle routing and related problems*. Mathematical Programming
   183:483–523.
   [doi:10.1007/s10107-020-01523-z](https://doi.org/10.1007/s10107-020-01523-z)
5. Petersen, Spoorendonk (2025). *A parallel pull labelling algorithm for the
   resource constrained shortest path problem*.
   [arXiv:2511.01397](https://arxiv.org/abs/2511.01397)
6. Salani, Basso, Giuffrida (2024). *PathWyse: a flexible, open-source library
   for the resource constrained shortest path problem*. Optimization Methods
   and Software, 1–23.
   [doi:10.1080/10556788.2023.2296978](https://doi.org/10.1080/10556788.2023.2296978)
7. Seman, Munari, Bulhões, Camponogara (2024). *BALDES: a branch-cut-and-price
   bucket graph labeling algorithm for vehicle routing*.
   [github.com/lseman/baldes](https://github.com/lseman/baldes)
8. Spoorendonk (2026). *bucket-graph-spprc: an extensible C++ library for the
   shortest path problem with resource constraints*.
   [arXiv:2606.30847](https://arxiv.org/abs/2606.30847)
9. Pecin, Pessoa, Poggi, Uchoa (2017). *Improved branch-cut-and-price for
   capacitated vehicle routing*. Mathematical Programming Computation
   9:61–100.
   [doi:10.1007/s12532-016-0108-8](https://doi.org/10.1007/s12532-016-0108-8)
