# Method

The bucket graph labeling algorithm of
[Sadykov et al. (2021)](https://doi.org/10.1287/trsc.2020.0985), the pricing engine of
VRPSolver ([Pessoa et al. (2020)](https://doi.org/10.1007/s10107-020-01523-z)), with the
resource interface of the bucket graph meta-solver of
[Sadykov et al. (2026)](https://inria.hal.science/hal-05486295v2), for the problem the README
states. [Spoorendonk (2026)](https://arxiv.org/abs/2606.30847) describes this implementation.
BALDES ([Seman et al. (2024)](https://github.com/lseman/baldes)) is another implementation of
bucket graph labeling, and [Results](results.md) compares this one with PathWyse
([Salani et al. (2024)](https://doi.org/10.1080/10556788.2023.2296978)), VRPSolver and
parallel pull labelling
([Petersen and Spoorendonk (2025)](https://arxiv.org/abs/2511.01397)). The algorithms show
each method's core and leave out guards, tolerances, caps and bookkeeping, which
are in the source.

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
`concatenation_cost`, `min_domination_cost`), checked by a C++ concept; a
`ResourcePack` composes them at compile time.

## Features

| Feature | Default | Options (CLI; library) |
|---|---|---|
| [Bucket steps](#bucket-graph) | ξ = 100 buckets per vertex, about √ξ per main resource on a 2D grid | `--steps`, `--xi`, `--auto-steps`; `Options::bucket_steps`, `Options::xi` |
| [Acyclic steps](#bucket-graph) | off | `--acyclic-steps`; `Options::acyclic_steps` |
| [A+ ξ-doubling](#bucket-graph) | on in `Solver` | none |
| [Jump arcs](#bucket-graph) | on | `--no-jump-arcs`; `Options::no_jump_arcs` |
| [Arc costs at build](#bucket-graph) | off: bucket arcs are laid at the base costs and rewritten by the next solve | `--arc-costs-at-build`, `--no-arc-costs-at-build`; `Options::arc_costs_at_build` |
| [Direction](#bidirectional-labeling-and-concatenation) | bidirectional | `--mono`; `Options::bidirectional` |
| [Parallel bidirectional](#bidirectional-labeling-and-concatenation) | on, with a parallel executor | `--no-parallel-bidir`; `Options::parallel_bidir` |
| [Shared join bound](#bidirectional-labeling-and-concatenation) | off | `--shared-join-bound`; `Options::shared_join_bound` |
| [Side join bound](#bidirectional-labeling-and-concatenation) | on in bidirectional mode, off in symmetric mode | `--side-join-bound`, `--no-side-join-bound`; `Options::side_join_bound` |
| [Arrival join bound](#bidirectional-labeling-and-concatenation) | on; symmetric mode only | `Options::arrival_join_bound`; `--arrival-join-bound`, `--no-arrival-join-bound` in a build that reads pricing files |
| [Join skips extended labels](#bidirectional-labeling-and-concatenation) | off | `--join-skip-extended`; `Options::join_skip_extended` |
| [Arrival prune](#bidirectional-labeling-and-concatenation) | off; a forward label past the midpoint is bounded by the next vertex's cheapest backward label | `--arrival-prune`; `Options::arrival_prune` |
| [Paths built](#bidirectional-labeling-and-concatenation) | all | `--max-built-paths`; `Options::max_built_paths`, `Solver::set_max_built_paths` |
| [Joins held](#bidirectional-labeling-and-concatenation) | at most 16777216, then the cheapest; acts where the join is not pruned to a number of paths | `--max-join-candidates`; `Options::max_join_candidates` |
| [Join pruned to the paths built](#bidirectional-labeling-and-concatenation) | on; acts where the paths built are limited | `--prune-to-built-paths`, `--no-prune-to-built-paths`; `Options::prune_to_built_paths` |
| [Concurrent setup](#bidirectional-labeling-and-concatenation) | on; fw and bw SCCs and completion bounds at once, with a parallel executor | `--concurrent-setup`, `--no-concurrent-setup`; `Options::concurrent_setup` |
| [Midpoint](#bidirectional-labeling-and-concatenation) | fixed in the middle of the range (0.5); 0 moves it between exact solves | `--mid-frac`; `Options::mid_frac` |
| [Balanced midpoint](#bidirectional-labeling-and-concatenation) | off; chosen while an exact solve labels | `--balance-midpoint`; `Options::balance_midpoint` |
| [Backward labels below the midpoint](#bidirectional-labeling-and-concatenation) | dropped with two main resources, kept with one | `--drop-below-midpoint`, `--no-drop-below-midpoint`; `Options::drop_below_midpoint` |
| [Cross join](#bidirectional-labeling-and-concatenation) | on in bidirectional and symmetric mode, unless an option that excludes it is on | `--cross-join`, `--no-cross-join`; `Options::cross_join` |
| [Executor](#labeling) | CLI: thread pool; library: sequential | `--no-parallel`; `Solver`'s `Exec` |
| [Eager dominance](#labeling) | on with two main resources, off with one | `--eager-dominance`, `--no-eager-dominance`; `Options::eager_dominance` |
| [Join dominance](#labeling) | off | `--join-dominance`; `Options::join_dominance` |
| [c_best over the SCC](#labeling) | on | `--scc-c-best`, `--no-scc-c-best`; `Options::scc_c_best` |
| [Skipped batch sorts](#labeling) | on | `--skip-batch-sorts`, `--no-skip-batch-sorts`; `Options::skip_batch_sorts` |
| [Completion prune](#completion-bounds-fixing-and-elimination) | on; always on in enumeration and `label_path_bounds()` | `--completion-prune`, `--no-completion-prune`; `Options::completion_prune` |
| [Early completion prune](#completion-bounds-fixing-and-elimination) | on, with completion prune | `--early-completion-prune`, `--no-early-completion-prune`; `Options::early_completion_prune` |
| [Completion from backward labels](#completion-bounds-fixing-and-elimination) | on, with completion prune | `--completion-from-backward`, `--no-completion-from-backward`; `Options::completion_from_backward` |
| [Reach in ng dominance](#ng-paths) | off | `--ng-reachability`; `Options::ng_reachability` |
| [Scan index](#labeling) | exact stage without active rank-1 cuts, from 64 labels in a bucket | `--scan-index-from`; `Options::scan_index_from` |
| [Release dominated labels](#labeling) | on | `--release-dominated`, `--no-release-dominated`; `Options::release_dominated` |
| [Shrink label columns](#labeling) | on | `--shrink-label-columns`, `--no-shrink-label-columns`; `Options::shrink_label_columns` |
| [Release dominated parents](#labeling) | on, with release dominated labels | `--release-parents`, `--no-release-parents`; `Options::release_parents` |
| [Growing label blocks](#labeling) | on | `--grow-label-blocks`, `--no-grow-label-blocks`; `Options::grow_label_blocks` |
| [SIMD dominance](#labeling) | on with libstdc++, but not with Clang for a target with AVX-512 | `bgspprc-solve-nosimd`; `BGSPPRC_DISABLE_SIMD` |
| [Label cap](#labeling) | 500000 labels per SCC | `--max-scc-labels`; `Options::max_scc_labels` |
| [Memory cap](#labeling) | off; caps the label pools' bytes | `--max-label-mib`; `Options::max_label_bytes` |
| [Threshold θ](#completion-bounds-fixing-and-elimination) | −1e−6 | `--theta`; `Options::theta`, `Solver::set_theta` |
| [Stages](#stages) | CLI: exact; library: Heuristic1 | `--stage`; `Solver::set_stage` |
| [Enumeration](#stages) | off; at most 5000000 labels | `Solver::enumerate(gap)`, `Stage::Enumerate`; `Options::max_enum_labels`, `Options::max_enum_paths` |
| [ng-paths](#ng-paths) | off; the CLI's per format in `--help` | `--ng K`, `--ng-metric`; `NgPathResource` |
| [Rank-1 cuts](#rank-1-cuts) | none | `R1CResource::set_cuts` |

### Defaults by mode

Five of these, left unset, go by the mode in force and the number of main
resources. A value set always wins, and `mode_options()` tells what is in
force.

| Option | Bidirectional, one main resource | Bidirectional, two | Symmetric | Mono |
|---|---|---|---|---|
| `cross_join` | on | on | on | off |
| `side_join_bound` | on | on | off | off |
| `drop_below_midpoint` | off | on | off | off |
| `scc_c_best` | on | on | on | on |
| `skip_batch_sorts` | on | on | on | on |

Their time over that with all five off, as geometric means over the instances
that take 0.1 s or more without them, timed on a laptop with ng sets of 8 and
24:

| Mode | Main resources | Instances | ng 8 | ng 24 |
|---|---|---|---|---|
| bidirectional, 1 thread | 2 | rcspp | 0.55 | 0.57 |
| | 2 | prize-collecting | 0.58 | |
| | 1 | spprclib | 0.83 | 0.70 |
| bidirectional, 2 threads | 2 | rcspp | 0.62 | 0.59 |
| | 1 | roberti | 0.93 | 0.95 |
| | 1 | spprclib | 0.90 | 0.93 |
| symmetric, 1 thread | 1 | spprclib | 0.71 | 0.34 |
| mono, 1 thread | 2 | rcspp | 0.97 | |
| | 1 | spprclib | 0.97 | 0.98 |

## Bucket graph

The main resources' window at each vertex is cut into buckets of width
$\Delta_r$; a label lands in bucket $b(L) = (v, \lfloor (q_r - l^r_v) /
\Delta_r \rfloor_r)$. A step left at 0 is the range over $\xi^{1/n}$, with
$n$ the number of main resources, rounded to 0.1
([Sadykov et al. (2021)](https://doi.org/10.1287/trsc.2020.0985), §6.3); $\xi = 100$ by
default (25 up to v0.2.0), so about 10 × 10 buckets per vertex on a 2D grid.

- A *bucket arc* joins bucket $b$ of $v$ to the buckets of $w$ that a label of
  $b$ can reach along $(v, w)$.
- A *jump arc*, once arcs are eliminated, lets a label of $b$ take an arc
  whose bucket arc from $b$ is gone but not from a later bucket $b'$ of $v$:
  the label moves to $b'$, its main resources raised to the lower bound of
  $b'$, and takes the arc from there.

An arc consuming less than $\Delta_0$ can keep a label in its layer, so the
buckets form cyclic SCCs, which labelling passes over until nothing changes,
and a label can be dominated after it was extended. *Acyclic steps* (off by
default) set $\Delta_0$ a hair under $d_{\min}$, the least consumption of
main resource 0 over the arcs with neither end at the source or the sink.
Every bucket arc then leads to a later bucket, each SCC is one bucket swept
once (once a step with a balanced midpoint), and no label is dominated after
its extension. A step of exactly
$d_{\min}$ is not enough: a vertex's last bucket is closed, so an arc from
its upper bound can lead to another vertex's last bucket. The option needs
$\Delta_0$ left at 0 and no symmetric mode, and refuses an arc off the
source and sink that consumes nothing; a small $d_{\min}$ makes many
buckets.

```{pcode}
\begin{algorithm}
\caption{A+ $\xi$-doubling}
\begin{algorithmic}
\If{an exact solve, not cut by the label or memory cap, finds nothing}
  \State $\rho \gets$ dominance checks per kept label, over the exact solves since the last check
  \State $\alpha \gets$ bucket and jump arcs of the buckets not closed, both directions if bidirectional, per vertex
  \If{$\rho > 500$ and $\alpha < 10000$}
    \State $\xi \gets 2\xi$ (steps $\div 2$ in 1D, $\div \sqrt{2}$ in 2D); rebuild the grid; solve again
  \EndIf
\EndIf
\end{algorithmic}
\end{algorithm}
```

## Labeling

The bucket graph's strongly connected components are labelled in
topological order. $b'' \preceq b$ is a bucket of the same vertex no higher
than $b$ in any main resource (backward: no lower);
$c_{\text{best}}(b)$, the cheapest label of the buckets $b'' \preceq b$, lets dominance skip a bucket whole; $m = \sum_R$
`min_domination_cost()`.

```{pcode}
\begin{algorithm}
\caption{Labeling}
\begin{algorithmic}
\For{each SCC $C$ in topological order}
  \Repeat
    \For{each bucket $b$ of $C$}
      \For{each label $L$ of $b$ not yet extended}
        \State drop $L$, next label, if a label of a bucket $b'' \preceq b$, $b'' \ne b$, with $c_{\text{best}}(b'') + m \le c(L)$ dominates it
        \For{each bucket arc and jump arc $(b, a, b')$ not eliminated}
          \State $L' \gets \mathrm{ext}(L, a)$; skip if infeasible or $b(L')$ is fixed
          \State skip if a label of $b(L')$ dominates $L'$
          \State insert $L'$ into $b(L')$ by cost; drop the labels of $b(L')$ it dominates
        \EndFor
      \EndFor
    \EndFor
  \Until{no label of $C$ is left to extend}
\EndFor
\end{algorithmic}
\end{algorithm}
```

A label dropped before it was extended goes back to the label pool, whose
next label of that bucket reuses the slot: no label has it as a parent
(`release_dominated`, on by default). The parents of warm-started
labels and labels dropped during warm injection stay, and one dropped from
the bucket being walked goes back at the next compaction. An extended one
may be a parent, so it goes back only through `release_parents`, below;
with `release_dominated` off, every dropped label stays.

With `release_parents` as well (on by default), each label
counts its children in buckets, and a dropped label goes back once that
count is zero, extended or not; freeing it takes one from its parent's
count, which frees the parent in turn when it is dropped too. A compaction
that runs over its buckets in parallel frees nothing in its tasks: it moves
the dropped labels to the end of each bucket, and the thread labelling the
direction frees them afterwards, since a parent may sit in another bucket.
Warm parents, labels dropped during warm injection, and enumeration keep
their labels as above.

Compaction gives back a bucket's label columns' room where a column holds
less than half of it, from 8 entries up (`shrink_label_columns`, on by
default); with `release_parents`, once the dropped labels at each
bucket's end are freed. With `shrink_label_columns` off it keeps that room,
for the next solve to reuse.

**Scan index** (`scan_index_from`). A bucket's columns are in cost order,
and most of a long solve is the scan of them for a label that dominates a new
one. A dominator's ng set is a subset of the new label's, so it is no larger. In
an exact solve a bucket of 64 labels or more therefore keeps its columns a
second time, grouped by the size of the ng set (32 and more is one group) and by
cost within a group. The scan reads the groups from the smallest set up to the
new label's size, and leaves each at its first label that costs too much. An
insertion or a removal updates both copies, and a compaction builds the second
one again. Everything else reads the bucket in cost order, so on the same grid
and midpoint the labels and the paths stay the same. It is off while a rank-1
cut is active: the scan then tries more labels whose cut states refuse, and the
solve gets slower.

The label pool gives a bucket a first block of 8 labels and each next one
twice as large, up to 64 (`grow_label_blocks`, on by
default), so a bucket that holds a few labels takes a small block. These blocks
are carved from slabs the pool allocates, the first of 16 KB and each next
one twice as large, up to 256 KB (at 64 B a label), so the pool makes fewer
allocations, not more. With `grow_label_blocks` off every block holds 64
labels, and a bucket with a few leaves most of its block empty.

- **SIMD**: the dominance scan over a bucket's labels runs on SIMD lanes where
  the standard library has `<experimental/simd>`.
- **Label cap**: a solve that reaches it in an SCC stops extending there and is
  not exact. This cap and the next two stops are checked before each 32 labels
  of a bucket, not for each label.
- **Memory cap** (opt-in): once a direction's passes have filled its share of
  the label pools' bytes (all of it, or half each when bidirectional), every
  SCC stops extending, the join runs on the labels made so far, and the solve
  is not exact.
- **Interrupt** (opt-in): labelling, the completion bounds, the join and the
  building of paths ask a function the caller set, about every 0.1 s, whether
  to stop. A stopped solve returns paths it has, is not exact, and drops its
  labels and bounds ([Stopping a solve](cpp.md#stopping-a-solve)).
- **Eager dominance** (by default only with two main resources): $L'$ is also
  skipped if a label of a bucket $b'' \preceq b(L')$ dominates it, and once
  inserted it drops the labels it dominates in the buckets
  $b''' \succeq b(L')$ of its vertex. Every pair of labels at a vertex is then
  compared when the later one is inserted, so the check before extension is
  skipped, and labels past the midpoint, which are never extended, reach the
  join filtered. Left unset, the option follows the
  grid: off with one main resource, and with two the `kEagerDominanceOn2d`
  default, on after a timing on the Solomon RCSPP graphs found it
  0.78× the time there; a value set always wins.
- **Join dominance** (opt-in): without eager dominance, a label past the
  midpoint is compared at insertion with its own bucket only. This runs the
  check before extension on the forward ones once labeling is done, just
  before an exact solve's join, which then skips those a label of a bucket
  $b'' \preceq b(L)$ dominates. The labeling and the best cost are the same;
  fewer joins are tried, another path of the best cost may be returned, and
  other paths may drop out.
- **c_best over the SCC** (`scc_c_best`, on by default): once an SCC is
  labelled, $c_{\text{best}}$ of its buckets is set from their labels and from
  the neighbouring lower buckets (backward: higher). That step visits the SCC's
  own buckets only. Without the option it walks every bucket of the SCC's
  vertices, and as on a fine grid nearly every bucket is its own SCC, the walks
  cost the square of the buckets per vertex. The bounds, labels and paths are
  the same.
- **Skipped batch sorts** (`skip_batch_sorts`, on by default): an exact solve
  collects the labels one label's extensions make, sorts them by bucket, and
  inserts those of one bucket together, sorted by cost. The option skips the
  first sort when they are in bucket order already or each is at another
  vertex, where the order of insertion does not matter, and the second when
  they are in cost order. The labels and paths are the same, but for the order
  of ties.

## Bidirectional labeling and concatenation

Forward labels are extended up to a midpoint $\mu$ of the first main resource,
backward labels down to it, in turn or at once with a parallel executor.
$\mu$ is fixed at a fraction of the resource's range, the middle (0.5) by
default; with the fraction 0 it starts in the middle and, outside symmetric
mode, moves between exact solves to shorten the direction that held more
labels. Symmetric mode, whose join needs the middle, always takes it.
With `balance_midpoint` (opt-in) an exact solve chooses $\mu$ while it
labels, since any fixed one can leave one direction a label explosion the
other would not have: the range is cut into 20 steps, each direction labels
its 4 outer ones, and then the one whose last step made less work (labels
inserted and dominance checks) takes the next step, until they meet. While
two steps or more are left, both take one when their work is within a factor
of 2, or once a label or memory cap has cut the solve. The choice reads
counts, not times, so it is the same on any number of threads.
A forward label's resource at $v$ counts the arc into $v$ and a backward
label's does not, so at one $\mu$ the backward search would extend suffixes
one arc further. So the two stop alike: a
backward label at $v$ is past $\mu$ when its resource, less
$\min_{(u,v)} d_{uv}$, is below $\mu$. Every path is still joined once, so
the search stays exact. This needs the first main resource never to fall
along a path: after a fall, the backward label the join needs may lie below
$\mu$ and never be made. So if a labelled arc consumes a negative amount of
it, even one of rounding size, the solve labels forward only, in symmetric
mode too; `bidirectional()` tells which mode is in force. A negative
consumption of the second main resource changes nothing.

A backward label past $\mu$ is stored but not extended. One whose resource is
itself below $\mu$ by more than the join's tolerance (1e-9, for the rounding of
the two directions) is not joined either: a forward label left to join is past
$\mu$, and needs a backward one at or above its own resource less that
tolerance. With `drop_below_midpoint` (on by default with two main
resources) an exact solve drops such
a label when it is made, before any dominance check. The other backward labels
and the best cost are the same. Some forward labels past $\mu$ may go too: one
is kept only if the least backward cost at a next vertex brings it below
$\theta$, a test that reads no resource, so the labels dropped used to count
there. It saves checks where windows let a backward label land below $\mu$,
as time windows do, and nothing where every arc into a vertex consumes the
same amount, as with capacity. A solve that a label or memory cap cuts, which
is not exact, may return fewer paths or a costlier best one with it, since its
join also takes the forward labels left unextended below $\mu$. The option has
no effect in mono and symmetric mode, in the other stages, with the fraction 0
or with `balance_midpoint`.

Concatenation is across an arc
([Sadykov et al. (2026)](https://inria.hal.science/hal-05486295v2)): a forward label $L_f$ at $v$ not
extended further is taken along $a = (v, w)$ and joined with each backward
label $L_b$ at $w$, so every path is joined exactly once.

A forward label past $\mu$ is made only for that join. With `cross_join`
(on by default) an exact solve or an enumeration does not make it: when
$\max(q_0(L_f) + d_a, l_w)$ is past $\mu$, labeling leaves arc $a$ out and the
join takes $L_f$ across it, extended or not, to its partner at $w$. The first
main resource never falls, so a path crosses $\mu$ once and is still joined
once. "Past" here means by more than a small pad, over the $10^{-9}$ by which
the join lets two loads miss each other: with loads in tenths both halves of a
tour may land a rounding error past the middle, and each would otherwise wait
for the other. A label within the pad is made, and extended or joined one arc
on as without the option; so are the finished paths, at the sink, and labels
a cap left unextended. In untimed counts on the spprclib and roberti sets it
created 25% fewer labels in symmetric mode with ng sets of 8 and 36 to 38% fewer
with 24. In bidirectional mode, where the backward labels between $\mu$ and
their own cutoff are the partners and stay, it was 13% and 16 to 19%.

- The best cost is the same. With `max_paths` other than 1 the other paths
  returned may differ. In symmetric mode they are usually worse: without the
  option a tour is split one arc past the crossing, at a different place in each
  orientation, which gives it two chances that both its halves survive dominance.
- $c_{\text{best}}$ has no label past $\mu$ after such a solve. Elimination
  and, in symmetric mode, fixing bound the prefix there by the completion bound
  in any case.
- A complete enumeration, which has no dominance, returns the same paths.
  One that `max_paths` or a label cap cuts while labeling may return fewer: a
  label left unextended may have had its partner past $\mu$. With fewer labels,
  a label cap may not cut it at all.
- Warm labels are extended again only up to the arc that crosses $\mu$.
- `join_dominance` and, in bidirectional mode, `balance_midpoint` are refused with it,
  `join_skip_extended` has no effect, and `arrival_prune` next to none, as it
  drops labels this option does not make. So the default is off with one of them
  that acts in the mode: `balance_midpoint` in bidirectional mode, `arrival_prune`
  in a sequential bidirectional solve, the other two in symmetric mode too.

```{pcode}
\begin{algorithm}
\caption{Bidirectional labeling and concatenation}
\begin{algorithmic}
\State compute the completion bounds
\State label forward from $s$ and backward from $t$; store but do not extend a forward label with $q_0 > \mu$ or a backward one with $q_0 < \mu$
\State drop each backward label $L_b$ at $w$ with $c_{\text{best}}(v) + \bar c_{vw} + c(L_b) + m \ge \theta$ for every arc $(v, w)$, $c_{\text{best}}(v)$ the least over $v$'s buckets
\State $\mathcal C \gets$ the forward labels at $t$ of cost $< \theta$
\For{each arc $a = (v, w)$ with $v \ne t$ and $w \ne s$}
  \For{each forward label $L_f$ at $v$ not extended}
    \State $L'_f \gets \mathrm{ext}(L_f, a)$
    \For{each backward label $L_b$ at $w$ with $q'_f \le q_b$, only the start label if $w = t$}
      \State $c \gets c(L'_f) + c(L_b) + \sum_R \mathrm{conc}_R(s'_f, s_b)$
      \State add $L_f \oplus_a L_b$ to $\mathcal C$ if $c < \theta$
    \EndFor
  \EndFor
\EndFor
\State \Return the cheapest paths of $\mathcal C$
\end{algorithmic}
\end{algorithm}
```

When the two directions run one after the other (not symmetric mode), the
backward one goes first, and a forward label $L_f$ with $q_0 > \mu + 10^{-9}$,
one past $\mu$ by more than rounding, is dropped as it is made unless, for
some arc $a = (v, w)$,
$c(L_f) + \bar c_a + c_{\text{best}} + m < \theta$, with $c_{\text{best}}$ the cost
of the cheapest backward label at $w$. With the arrival prune on,
$c_{\text{best}}$ is taken only over the buckets of $w$ that can hold a label
with $q'_f \le q_b$, as the test of [Sadykov et al. (2021)](https://doi.org/10.1287/trsc.2020.0985) at the arrival bucket does, and an arc
that arrives past $w$'s window does not count. That keeps fewer labels, and
drops none the join would have used. It is off by default.

With the fraction 0, after an exact solve $\mu$ moves 5% of the way toward
the end of the side that made more than 1.2 times the other side's labels.

The arcs are split into chunks, one per thread. With `max_paths` set to $K$, a
chunk keeps only its $K$ cheapest joins, unless a 2D bucket has two jump arcs
for one arc (then it keeps every join, to return each path once). Outside
enumeration, a chunk that has $K$ also prunes what costs more than the costliest
of them. With the shared join bound on and more than one thread, the
chunks prune by the least of those bounds over all chunks as well. The paths
and their order are the same, but how many joins are kept may vary from run to
run. It is off by default.

An enumeration with `max_enum_paths` set to $K$ keeps every join, and the
chunks count them together, 256 at a time: once there are more than $K$ ($2K$ in
symmetric mode, where a tour is joined once an orientation), the forward labels
at the sink included, each chunk stops, and no path is returned. What the join
holds is then at most $K$ (or $2K$) candidates and 256 for each chunk. It
returns every path or none, so which joins came first does not matter, and the
result is the same at any number of threads. An enumeration whose labeling was
cut is not joined.

Outside enumeration a join that prunes to no $K$ keeps every path below $\theta$,
up to `max_join_candidates` of them. The chunks count them together in the
same way, and once there are more each turns what it holds into a heap of the $M$
cheapest and prunes by it from there on, as with `max_paths` $= M$. With $K$ paths
to build, $M$ is $K$ ($2K$ in symmetric mode). With no such limit $M$ is the
smaller of 65,536 and the bound (twice that in symmetric mode), and the solve
returns no more paths than that. Where a 2D bucket has two jump arcs for one arc
$M$ is the larger of the two, as one path may be among the $M$ more than once.
Every join below $\theta$ is counted until the bound is passed, so whether it is
does not depend on the number of threads, nor do the paths. The join holds at most
the bound and $M + 256$ more for each chunk.

A join is tested on the main resources and on cost first, and on the pack's
resources last, label by label. With the side join bound on, a chunk keeps for
each backward bucket it reads the least restrictive state of its labels, the
largest amount of each `SideResources` and `StandardResource` (the smallest in
symmetric mode), and skips the bucket for a forward label that even that state
refuses. It only skips joins that would be refused, so the paths and their
order are the same. It pays where a limit left out of the grid refuses most
joins, and costs a pass over the buckets read otherwise. It is on by default in
bidirectional mode; symmetric mode was not timed with it, and there it
is off.

The join bounds $L_b$'s cost from below before it reads any label: by the
least at $w$, then, walking $w$'s buckets, by the least over those left and by
each bucket's own. Outside symmetric mode the walk starts at the first bucket
that can hold a partner, so its first bound already covers partners only. In
symmetric mode, where the partners are forward labels read as their reverses,
it starts at $w$'s first bucket. With the arrival join bound on, $L_f$ is first
tested against $c_{\text{best}}$ of the last bucket that can hold a partner,
which covers every bucket below it, and most forward labels stop there. It
skips only joins the walk would refuse, so the paths and their order are the
same. It is on by default.

For each arc out of $v$ the join walks $v$'s buckets in full, though unless a
cap cut the labeling every label at or below $\mu$ was extended and is passed
over. With `join_skip_extended` (opt-in) a chunk notes how many labels at
the head of each bucket are extended, or dropped by join dominance, and starts
after them at the next arc. A label a cap left is still joined, and the paths
and their order are the same. It has no effect in an exact or enumerating solve
with `cross_join`, whose join takes extended labels too.

The paths of $\mathcal C$ are then sorted by cost and built, each from its two
labels. Paths of equal cost are ordered by their arcs: a path that is a forward
label at the sink first, then by the arc joined at, then by the arcs from there
back to $s$, then by those on to $t$. The chunks keep their cheapest joins by
the same order, and prune only what costs more than the last one kept. So which
paths a limit returns, and in what order, depends neither on the pruning nor on
the number of threads.

`max_built_paths` set to $K$ builds only the first $K$, for a caller that keeps
few of many. Enumeration ignores it, and `set_max_built_paths()` changes $K$
between solves. With `prune_to_built_paths`, on by default, the join and the
sort are pruned to that $K$ as well, as `max_paths` prunes them. Without it
every join below $\theta$ is gathered and sorted, for the same paths in the
same order, up to `max_join_candidates` joins. `path_candidates()` counts the
joins kept and the forward labels at the sink, which are sorted.

The sort is not polled for an interrupt. A solve stopped before it sorts only the
cheapest of the joins it has found and builds from those: `max_built_paths` or
4096 of them, whichever is smaller, and twice that in symmetric mode.

## Symmetric mode

Where a path and its reverse cost and consume the same, one direction of
labels is enough: a backward label is a forward label read in reverse. The
mode (`Options::symmetric`, `--symmetric`) labels forward only, up to the
middle of the main resource's range, and joins the forward labels with each
other. It is off by default.

**What it needs.** The source and the sink are one vertex, the depot; every arc
$(i, j)$ has an arc back with the same reduced cost and the same consumption;
and the side resources are symmetric too, as ng-paths and rank-1 cuts with a
symmetric memory are. In a pricing problem the arc into $j$ usually carries all
of $j$'s dual $\pi_j$ and demand $d_j$, which no arc back matches. If the
travel costs are symmetric, $c_{ij} = c_{ji}$, both can be halved instead:

$$
\bar c_{ij} = c_{ij} - \tfrac12(\pi_i + \pi_j), \qquad
q_{ij} = \tfrac12(d_i + d_j), \qquad d_0 = 0.
$$

A route enters and leaves each customer once per visit, so it keeps its cost and
its load. `bgspprc-solve --symmetric` does this for a `.sppcc`, `.vrp` or
`.sppg` file, and refuses one where a route and its reverse can differ.

**Join.** For forward labels $L_1$ at $v$ and $L_2$ at $w$ and an arc $(v, w)$,
$L_2$ is read backwards, with the resource $Q - q_2$ left before it:

$$
q_1 + q_{vw} \le Q - q_2, \qquad
c = c_1 + \bar c_{vw} + c_2 + \textstyle\sum_R \mathrm{concat}_R(s_1, s_2) < \theta.
$$

Each route is found in both orientations and returned in one.

**Bounds.** The backward completion bound is the forward one mirrored. A label
that returns to the depot is a finished route, so an arc into the depot ends the
completion bound there. Without that the bound goes on into further routes and
prunes little. In a graph with a loop at the depot the bound does go on, since a
path may take the loop first.

**What it saves.** The backward labels: time and memory on one thread, and a core
where two directions would run at once ([results](results.md#symmetric-labelling)).

## Completion bounds, fixing and elimination

The completion bound $\mathrm{fw}(b)$ of a bucket is the cheapest way on from
it to $t$ over the bucket graph, ignoring every resource but the main ones;
$\mathrm{bw}(b)$ is the same back to $s$. In symmetric mode $s$ and $t$ are one
vertex, the depot, and a path ends when it comes back there: an arc into the
depot counts its own cost and nothing after it, so no bound runs over a second
tour (not in a graph with a loop at the depot, which a path may take
before it leaves). With $g$ the gap given to
`fix_buckets` and `eliminate_arcs` (in column generation UB − LB + min(0, z)
with z the best reduced cost, eq. (16) of
[Sadykov et al. (2021)](https://doi.org/10.1287/trsc.2020.0985)), a bucket arc
is eliminated when lower bounds show that no path through it costs $g$ or less
(§4 there). Fixing asks the same of a whole bucket; that is
this library's own and not in that paper. In bidirectional mode
$c_{\text{best}}(b)$ bounds the cost from $s$ to $b$ only if $b$ lies at or
below $\mu$, and $c^{\text{bw}}_{\text{best}}(b)$ the cost from $b$ to $t$
only if it lies at or above. Symmetric mode has no backward labels, only the
mirror of $c_{\text{best}}$, so there fixing takes
$\min\lbrace c_{\text{best}}(b), \mathrm{bw}(b) \rbrace$ for
$c_{\text{best}}(b)$ past $\mu$, as elimination does. A symmetric solve
reads no backward bucket arc, so it lays none and computes $\mathrm{fw}$ alone;
the first elimination, fixing or path bounds after it lay the backward arcs and
compute $\mathrm{bw}$.

```{pcode}
\begin{algorithm}
\caption{Completion bounds, fixing and elimination}
\begin{algorithmic}
\State $\mathrm{fw}(b) \gets 0$ for the buckets of $t$, $\infty$ for the rest
\For{each SCC $C$ in reverse topological order}
  \Repeat
    \For{each bucket $b$ of $C$ and each move $(b, b')$: a bucket arc, $\gamma = \bar c_a$, or the step to the next bucket of $b$'s vertex, $\gamma = 0$}
      \State $\mathrm{fw}(b) \gets \min\lbrace \mathrm{fw}(b),\ \gamma + \mathrm{fw}(b') \rbrace$, with $0$ for $\mathrm{fw}(b')$ on an arc into the depot in symmetric mode (no loop there)
    \EndFor
  \Until{nothing changes, or after $|C| + 1$ passes: a negative cycle, bounded by how often the main resource lets a path lap it}
\EndFor
\State $\mathrm{fw}(b) \gets \min$ of $\mathrm{fw}(b')$ over the buckets $b'$ of $b$'s vertex with $b \preceq b'$
\State $\mathrm{bw}$ likewise from $s$, against the arcs
\For{each bucket $b$}
  \State fix $b$ if $c_{\text{best}}(b) + \mathrm{fw}(b) > g$; bidirectionally only if also $c^{\text{bw}}_{\text{best}}(b) + \mathrm{bw}(b) > g$ and $c_{\text{best}}(b) + c^{\text{bw}}_{\text{best}}(b) > g$
\EndFor
\For{each forward bucket arc $(b, a, b')$}
  \State $p \gets c_{\text{best}}(b)$ if $b$ lies at or below $\mu$ or labeling is forward only, else $\min\lbrace c_{\text{best}}(b), \mathrm{bw}(b) \rbrace$
  \State eliminate it if $p + \bar c_a + \mathrm{fw}(b') > g$
\EndFor
\For{each backward bucket arc $(b, a, b')$}
  \State $p \gets c^{\text{bw}}_{\text{best}}(b)$ if $b$ lies at or above $\mu$, else $\min\lbrace c^{\text{bw}}_{\text{best}}(b), \mathrm{fw}(b) \rbrace$
  \State eliminate it if $p + \bar c_a + \mathrm{bw}(b') > g$
\EndFor
\State close $b$ to forward labels if every $b' \succeq b$ of its vertex is fixed, to backward labels if every $b' \preceq b$ is
\State add jump arcs for the arcs a bucket lost and a later bucket of its vertex kept
\end{algorithmic}
\end{algorithm}
```

- **Label-based elimination** (`eliminate_arcs_label_based`, bidirectional):
  an arc $(b, a, b')$ crossing $\mu$ stays only if a label of a bucket
  $\preceq b$, taken along $a$, joins below $g$ an opposite label of a bucket
  $\succeq b'$ ([Sadykov et al. (2021)](https://doi.org/10.1287/trsc.2020.0985), §4.2); other arcs go by the bounds above.
- **Completion prune** (`completion_prune`, on by default). A solve
  drops a label $L$ of bucket $b$ when $c(L) + \mathrm{fw}(b) \ge \theta$ for a
  finite $\mathrm{fw}(b)$ (backward: $\mathrm{bw}(b)$), in every mode and stage.
  The bounds are the ones elimination uses: a solve takes them once, before
  labeling, whether it prunes or not, and the best cost of an exact solve is the
  same. Enumeration and `label_path_bounds()` prune by them whatever the option.
  With a bucket arc filter a bidirectional or symmetric solve keeps only the
  filter's promise: the bounds read the forward lists, and a join's other half
  and its arc may leave them.
  It saves labels only where θ is close to the optimum and the main resources
  bind. $c_{\text{best}}$ then covers only paths below $\theta$, so
  elimination or fixing at a larger gap needs labels at that gap first
  (`Solver` makes them; on `BucketGraph`, call `label_bounds()`).
- **Early completion prune** (`early_completion_prune`, on by default).
  Before $L$ is extended along a bucket arc $(b, a, b')$, it skips the arc when
  $c(L) + \bar c_a + \mathrm{fw}(b') \ge \theta$ for a finite $\mathrm{fw}(b')$
  (backward: $\mathrm{bw}(b')$). The new label lands in $b'$ or
  in a bucket of the same vertex with less resource left, where the bound is no
  lower, and no resource lowers a cost, so the prune above would drop it, or it
  is a dead end (an infinite bound), which the prune leaves. A jump arc takes
  the $b'$ its jump bucket's corner leads to.
- **Completion from backward labels** (`completion_from_backward`, on by
  default). Where a bidirectional solve labels backward first, the two
  prunes above hold a forward label against $T(b)$, the least it still adds
  before it is a finished path or joined with a backward label that exists.
  One more pass computes it as $\mathrm{fw}$, over the bucket and jump arcs
  that make a label, from other start values: 0 at the sink, and at $b$ the
  least $\bar c_a + c_{\text{best}}^{\mathrm{bw}}(b')$ over the arcs $a$ that the
  join may take a label of $b$ across, $b'$ being the first bucket its scan
  reads, plus the pack's `min_domination_cost()`, negative where a join may
  lower the cost. Where $\mathrm{fw}(b)$ is finite and
  larger, $T(b)$ is that. No label with $c(L) + T(b) \ge \theta$ is part of a path the solve
  returns. $T$ holds only for this solve's labels, so elimination and fixing
  read $\mathrm{fw}$; the forward $c_{\text{best}}$ they also read may rise, so
  they may remove more.
- **Path bounds**. `path_bounds()` returns the values above: per vertex
  $p$ and, towards the sink, its counterpart from the backward side, as steps
  over the buckets; per arc the least $p + \bar c_a + \mathrm{fw}(b')$ over its
  bucket arcs, bidirectionally the larger of the two directions' least. So an
  arc's value is over $g$ exactly when elimination at $g$ leaves it no bucket
  arc in some direction. `label_path_bounds(gap)` instead labels both
  directions with no midpoint, pruned by completion bound at $\theta$ = gap,
  and takes the labels' own costs and loads and, per arc, the cheapest join
  across it. Those are the least costs over ng-paths, which the completion
  bounds cannot be: they ignore the ng sets and round loads to buckets.
- **Closed buckets.** Labelling keeps out of a bucket only once it is closed
  to its direction. Fixing is proven at one solve's costs and kept at later
  ones, where a label may dominate one of a path that cost $g$ or less. The
  dominator lies in the same or an earlier bucket (backward: later), and so
  do its extensions along that path. If such a bucket could be fixed and shut
  while the path's own stays open, the dominator would be dropped there and
  the path lost with it. With closed buckets every dominator of the path's
  labels, in either direction, keeps an open bucket. So a later solve finds a
  path at most as costly as the best of those within every gap so far.
- **Jump arcs** do the same for eliminated arcs: the dominator jumps to a
  bucket that kept the arc. Without them (`no_jump_arcs`) elimination
  puts an arc back in a bucket while a later open bucket of its vertex
  (backward: an earlier one) keeps it, so it eliminates less.
- Closed buckets and eliminated arcs stay out of later solves; a change of
  costs keeps them but proves nothing new until the next exact solve.

Every solve returns only paths below the threshold θ.

## Stages

| Stage | Labels kept |
|---|---|
| Heuristic1 | one per bucket, the cheapest |
| Heuristic2 | dominance on cost and the main resources only |
| Exact | full dominance; an empty result, unless the label or memory cap cut the solve or its interrupt stopped it, proves no path below θ |
| Enumerate | no dominance: every path below the bound, up to the label limit; the bound is the gap of `enumerate(gap)`, or θ for `solve()` at this stage |

`Solver` moves from Heuristic1 to Heuristic2 after an empty solve or the 4th,
and from Heuristic2 to Exact after an empty solve or 11 more.

## ng-paths

Each vertex $v$ has an ng-set $N(v) \ni v$
([Baldacci et al. (2011)](https://doi.org/10.1287/opre.1110.0975)). The state is the set $M$ of
vertices the path may not return to:

$$
M' = (M \cap N(w)) \cup \lbrace w \rbrace, \quad \text{infeasible if } w \in M,
\qquad \mathrm{dom}(M_1, M_2) = 0 \text{ if } M_1 \subseteq M_2, \text{ else } \infty.
$$

$M$ is stored in 32 bits, one per member of the current vertex's $N(v)$,
remapped at each extension, and one for the destination mark
([Sadykov et al. (2026)](https://inria.hal.science/hal-05486295v2), §4.2.2), so
$|N(v)| \le 31$.

With `ng_reachability` (opt-in) dominance in an exact solve also counts
as visited what a label can no longer reach: $L_1$ passes the ng test at $v$ if
$M_1 \subseteq M_2 \cup U(L_2)$, where

$$
U(L) = \lbrace w \in N(v) : q_r(L) + d_r(v, w) > u^r_w \text{ for some main resource } r \rbrace
$$

and $d_r(v, w)$ is the least consumption of $r$ over the paths from $v$ to
$w$ (over the arc alone it would be wrong where consumptions break the
triangle inequality); backward labels mirror it, with $q_r(L) - d_r(w, v) <
l^r_w$. No completion of $L_2$ visits a vertex of $U(L_2)$, so what $L_1$ may
not do there is no loss, and the best cost is the same. $M$ itself does not
change: extension and the join read the visited vertices only. The bounds
$u^r_w - d_r(v, w)$ are computed once per grid and ng sets, one shortest path
search per vertex and main resource that stops once $N(v)$ is settled. A main
resource that some arc consumes a negative amount of rules out nobody. The
option stays off by default: it saves time where time windows bind and
costs some where a capacity is all there is, and a solve that returns several
paths may return fewer besides the best one with it.

## Rank-1 cuts

A limited-memory rank-1 cut $c$ ([Pecin et al. (2017)](https://doi.org/10.1007/s12532-016-0108-8)) has numerators $k_v$ over a denominator
$d \in [2, 8]$, a memory (arcs, or vertices) and a dual $\sigma_c \le 0$,
charged as $\beta_c = -\sigma_c \ge 0$. Its state is the running sum
$s \in \lbrace 0, \dots, d - 1 \rbrace$; an arc out of the memory resets it to
0, and arriving at $w$

$$
s' = (s + k_w) \bmod d, \qquad \delta = \beta_c \left\lfloor \frac{s + k_w}{d} \right\rfloor,
\qquad \mathrm{dom}_c(s_1, s_2) = \begin{cases}\beta_c & s_1 > s_2\\ 0 & \text{else.}\end{cases}
$$

The state's bit fields, the two cut forms and the two layouts are on the
[C++ reference](cpp.md#rank-1-cuts).

## References

- Baldacci, Mingozzi, Roberti (2011). *New route relaxation and pricing
  strategies for the vehicle routing problem*. Operations Research
  59(5):1269–1283.
  [doi:10.1287/opre.1110.0975](https://doi.org/10.1287/opre.1110.0975)
- Pecin, Pessoa, Poggi, Uchoa (2017). *Improved branch-cut-and-price for
  capacitated vehicle routing*. Mathematical Programming Computation
  9:61–100.
  [doi:10.1007/s12532-016-0108-8](https://doi.org/10.1007/s12532-016-0108-8)
- Pessoa, Sadykov, Uchoa, Vanderbeck (2020). *A generic exact solver for
  vehicle routing and related problems*. Mathematical Programming
  183:483–523.
  [doi:10.1007/s10107-020-01523-z](https://doi.org/10.1007/s10107-020-01523-z)
- Petersen, Spoorendonk (2025). *A parallel pull labelling algorithm for the
  resource constrained shortest path problem*.
  [arXiv:2511.01397](https://arxiv.org/abs/2511.01397)
- Roberti, Mingozzi (2014). *Dynamic ng-path relaxation for the delivery man
  problem*. Transportation Science 48(3):413–424.
  [doi:10.1287/trsc.2013.0474](https://doi.org/10.1287/trsc.2013.0474)
- Sadykov, Froger, Uchoa, Pessoa, Bulhões, de Araujo (2026). *Bucket graph
  meta-solver for the resource constrained shortest path problem*.
  [hal-05486295](https://inria.hal.science/hal-05486295v2)
- Sadykov, Uchoa, Pessoa (2021). *A bucket graph-based labeling algorithm
  with application to vehicle routing*. Transportation Science 55(1):4–28.
  [doi:10.1287/trsc.2020.0985](https://doi.org/10.1287/trsc.2020.0985)
- Salani, Basso, Giuffrida (2024). *PathWyse: a flexible, open-source library
  for the resource constrained shortest path problem*. Optimization Methods
  and Software, 1–23.
  [doi:10.1080/10556788.2023.2296978](https://doi.org/10.1080/10556788.2023.2296978)
- Seman, Munari, Bulhões, Camponogara (2024). *BALDES: a branch-cut-and-price
  bucket graph labeling algorithm for vehicle routing*.
  [github.com/lseman/baldes](https://github.com/lseman/baldes)
- Spoorendonk (2026). *bucket-graph-spprc: an extensible C++ library for the
  shortest path problem with resource constraints*.
  [arXiv:2606.30847](https://arxiv.org/abs/2606.30847)
