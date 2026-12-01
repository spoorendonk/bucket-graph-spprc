# C++ reference

The user-facing part of the library, in namespace `bgspprc`. Describe the
problem in a `ProblemView` over arrays the caller owns, bundle the resources
past the grid's main ones in a `ResourcePack`, and solve with a `Solver`; the
[README](index.md) has a first example. The headers are under
`include/bgspprc/`, and `bgspprc.h` includes all but three, which are included
on their own: `executor_thread.h` (`StdThreadExecutor`),
`resources/cumulative_cost.h` and `resources/pickup_delivery.h`.

## Build options

Add the library with CMake's FetchContent, `GIT_TAG` pinned to a release tag
(never `main`, so a build can be repeated), or with `add_subdirectory`, and
link the `bgspprc` target. Its options, with their default when bgspprc is the
top-level project and when it is embedded:

| Option | Top level | Embedded | Effect |
|---|---|---|---|
| `BGSPPRC_BUILD_CLI` | ON | OFF | build `bgspprc-solve` and `bgspprc-solve-nosimd` |
| `BGSPPRC_BUILD_TESTS` | ON | OFF | build the tests; configure downloads doctest |
| `BGSPPRC_BUILD_EXAMPLES` | ON | OFF | build `examples/` |
| `BGSPPRC_DISABLE_SIMD` | OFF | OFF | scalar paths only, also in targets that link `bgspprc` |
| `BGSPPRC_INSTALL_GIT_HOOKS` | ON | (ignored) | set this clone's `core.hooksPath` to `.githooks` |

This site describes the library as of its build; the v0.2.0 release lacks
parts of it (the rank-1 cut API of the next release, among others) and needs
workarounds after cost changes and rebuilds, listed under the
[CHANGELOG's known issues of 0.2.0](https://github.com/spoorendonk/bucket-graph-spprc/blob/main/CHANGELOG.md#known-issues-in-020).
To use what no release has yet, pin `GIT_TAG` to a commit of `main`.

The library passes your target no optimization or `-march` flags. This
repository's own CLI and tests build with `-O2`, and with `-march=native`
where the compiler has it; add the same to your own target for comparable
speed.

## Bucket steps

Bucket steps default to the rule of Sadykov et al. (2021, §6.3): a step left
at 0 is the main resource's range over ξ^(1/n), with n the number of main
resources and ξ = 25 buckets per vertex, doubled when dominance gets
expensive. Pass `.bucket_steps = {10.0, 1.0}` in the options to fix them.

## What an empty result proves

A solve returns only paths of reduced cost below `theta` (`Options::theta`,
default -1e-6), so no path may mean that none is cheap enough, not that the
optimum is 0: to learn the cheapest path whatever its cost, raise `theta`. And
it is proof only of an exact solve:

- One `solve()` runs one stage, the current one, and may advance it for the
  next call. A new solver starts at `Heuristic1`; it moves to `Heuristic2`
  once a solve finds no path, or after 4 of them, and from there to `Exact`
  once one finds none, or after 11. It never enters `Enumerate`, which only
  `set_stage(Stage::Enumerate)` or `enumerate(gap)` asks for. The heuristic
  stages' dominance ignores every resource but the main ones, and
  `Heuristic1` keeps one label per bucket, so an empty result of theirs proves
  nothing: call `set_stage(Stage::Exact)` first.
- `exact_complete()` says whether the last solve was exact and hit no label
  cap (`Options::max_scc_labels`). If it is false, a path below `theta` may
  have been missed. `label_cap_hit()` reports the cap alone.
- The proof covers the arcs and buckets not eliminated or fixed. Those stay
  out after `update_arc_costs()`, though they were ruled out at the costs of
  their own call; `reset_elimination()` brings them back, as a rebuild of the
  grid does. Unlike a rebuild, `reset_elimination()` does not clear
  `exact_complete()`.
- An exact solve that finds nothing may rebuild the grid by itself (the
  ξ-doubling) and solve again at the same costs; `exact_complete()` then
  describes the second solve.

## Cost changes

The solver copies arc costs into its bucket arcs, so after changing reduced
costs, even in place in the array it already has, call
`solver.update_arc_costs(reduced_costs)` before the next `solve()`. It stores
the pointer, so that array must stay alive too. Also call it after changing a
resource's data, such as an `R1CData`'s cuts or duals or a resource reached
through `resource<R>()`. Keep the reduced costs in an array of their own:
`arc_base_cost` gives a path's `original_cost` and is read when the grid is
built, so rewriting it after `build()` leaves `original_cost` wrong.

## Main and side resources

The bucket grid takes its one or two main resources (`n_main_resources`, at
most 2) from the view and never reads the rest. Resources past them are the
pack's to enforce: `SideResources` (`resources/side.h`) enforces view
resources `[first, first + n)` as standard resources, e.g.
`SideResources(pv, n_grid, pv.n_resources - n_grid)` with
`n_grid = std::min(pv.n_main_resources, 2)`; it throws `std::invalid_argument`
for more than `kMaxSideResources` of them. A view without a main resource
makes the constructor throw `std::invalid_argument`.

`solver.cost_of(arcs)` prices a given source-to-sink walk (arc ids in order)
as labeling would, under the current reduced costs and resource states: an
`optional` of its reduced and original cost, empty when the walk is
infeasible. Use it to reprice a column the solver did not generate.

## Executors

`Solver` and `BucketGraph` take an executor as their second template argument
(default `SequentialExecutor`). The two threaded ones differ on a nested
dispatch, which the parallel bidirectional solve makes: it runs
`parallel_invoke(bw, fw)`, and each side's label compaction calls
`parallel_for` on the same executor.

- `ThreadPoolExecutor` (`executor.h`, over a caller-owned `ThreadPool`) runs
  one dispatch at a time per pool; a nested one runs inline on its calling
  thread. So in a parallel bidir solve, compaction uses at most 2 threads
  however large the pool.
- `StdThreadExecutor` (`executor_thread.h`, a process-wide pool) lets a
  waiting thread run queued tasks, so a nested `parallel_for` fans out across
  the whole pool. It runs on a thread per CPU, the calling one included, or on
  as many as the system lets it start: one that cannot start is not an error,
  and `n_threads()` tells how many there are. Those that did start keep their
  stacks, so near an address-space limit a solve can still run out of memory;
  `SequentialExecutor` needs none. `ThreadPool` throws instead, since its
  caller chose the size.

Results are identical; only speed differs, so `StdThreadExecutor` timings
overstate what a `ThreadPoolExecutor` of the same size gives a bidir solve.

## Sharing a pool, an adjacency and ng/R1C data

A column-generation core that prices several s-t pricing problems over the
same graph can build the expensive parts once and lend them to every solver,
as the pricer contract shared with flowty's pricers lays out. Each piece is a
small non-owning handle over something the caller owns, so **the caller keeps
the owner alive, and unchanged except as said below, for as long as any solver
borrowing it lives**.

```cpp
#include <bgspprc/bgspprc.h>

using namespace bgspprc;

// Owned by the core, built once.
ThreadPool pool(8);                       // 8 threads, the calling one included
CsrAdjacency adj;
adj.build(pv);                            // CSR of pv's arcs
const NgPathData ng(pv.n_vertices, pv.n_arcs, pv.arc_from, pv.arc_to, ng_neighbors);
R1CData r1c;
r1c.set_cuts(cuts, pv.n_vertices, pv.n_arcs);  // again whenever cuts or duals change

// Borrowed by each solver: all three handles are 8 bytes or a few pointers.
using Pack = ResourcePack<NgPathView, R1CView>;
Solver<Pack, ThreadPoolExecutor> solver(
    pv, adj.view(), Pack(NgPathView(ng), R1CView(r1c)), {}, ThreadPoolExecutor(pool));
solver.set_stage(Stage::Exact);  // else an empty result proves nothing (see above)
solver.build();

// Every CG iteration, after changing reduced_costs or r1c's cuts or duals:
solver.update_arc_costs(reduced_costs);
auto paths = solver.solve();
```

- **Pool.** `ThreadPoolExecutor` is a handle to a caller-owned `ThreadPool`
  (`executor.h`); copies of it share the pool. The pool runs one dispatch at a
  time, so solvers that solve concurrently on one pool do not oversubscribe
  it: a dispatch that finds the pool busy runs inline on its calling thread.
- **Adjacency.** Pass an `AdjacencyView` after the `ProblemView` and the
  solver builds no CSR of its own (`owns_adjacency()` is false). It must
  describe the view's arcs (a vertex or arc count that differs throws
  `std::invalid_argument`) and may list a vertex's arcs in any order. A
  `CsrAdjacency` builds one; `view()` on a temporary does not compile. Without
  the argument the solver builds and owns its own.
- **ng and R1C data.** `NgPathData` and `R1CData` own the derived tables;
  `NgPathView` and `R1CView` are the resources that borrow them, and neither
  binds to a temporary. `NgPathResource` and `R1CResource` are the owning
  forms, for a solver that needs no sharing. Update `R1CData` (`set_cuts`)
  between solves, never while a solver borrowing it is solving, and then call
  `update_arc_costs()` on each of those solvers: their next solve uses the new
  cuts anyway, but until then they would take the last one as proof. A view
  with no cuts borrows an `R1CData` that has none.

## Rank-1 cuts

- **Denominators.** An `R1Cut`'s multipliers are k/d in (0, 1) over one
  denominator d ∈ [2, 8], so the subset-row family from SR12 to SR98 fits, not
  only the 3/2 cut. Each cut takes ⌈log2 d⌉ state bits (1 for d = 2, 2 for
  d ≤ 4, 3 above), so one word holds 64 3/2 cuts or 21 cuts with d ≥ 5.
  `BasicR1CData<Words>` and its view and resource hold `Words` words;
  `set_cuts` throws when the cuts need more.
- **Vertex memory.** `set_cuts` also takes pull-rcspp's cut form,
  `R1VertexCut` (`(vertex, numerator)` coefficients over one denominator, a
  vertex memory and a dual), with the `ProblemView` whose arcs it reads: with
  M' the memory and the coefficient vertices, arc (i, j) keeps the running sum
  iff i and j are both in M'. The denominator is taken as given, not reduced.
  Both forms throw `R1CError` (a `std::invalid_argument`) with a code,
  `InvalidCut` or `TooManyCounters`, and the offending cut and vertex.
- **Per-vertex layout.** `set_cuts(cuts, n_vertices, n_arcs)` lays the cuts
  out globally: every cut has its bits at every vertex, so all of them share
  `64·Words` bits. The `ProblemView` overloads, for `R1Cut` and `R1VertexCut`
  alike, lay them out per vertex: a cut has its bits only at the vertices of
  M' (for an `R1Cut`, its base set and the ends of its memory arcs), and
  `64·Words` bounds the cuts sharing a vertex, not all of them. Local cuts, as
  separation produces them, then fit many times over. `TooManyCounters` names
  the vertex that overflowed; `field(cut, vertex)` gives a cut's place at a
  vertex. [Method](internals.md#rank-1-cuts) describes the state and its fields.
- **Checking the room first.** `BasicR1CData<Words>::fit(cuts, view)`, for
  either cut form, tells a separator which cuts the per-vertex layout has room
  for without catching a throw. It packs as `set_cuts` does, greedily in cut
  order, and places a cut only if it fits at every vertex of its M'.
  `R1CFit::unplaced` lists the cuts that did not fit and `bit_fails[v]` counts
  those that found no room at vertex v (a vertex may refuse a wide field and
  still take a narrower one). `set_cuts` accepts the set iff `unplaced` is
  empty, and accepts the placed cuts alone, though possibly in other slots.

## Custom resources

Implement the `Resource` concept to define a resource of your own:

```cpp
struct MyResource {
    using State = double;

    bool symmetric() const;
    State init_state(Direction dir) const;
    std::pair<State, double> extend_along_arc(Direction dir, State s, int arc) const;
    std::pair<State, double> extend_to_vertex(Direction dir, State s, int vertex) const;
    double domination_cost(Direction dir, int vertex, State s1, State s2) const;
    double concatenation_cost(Symmetry sym, int vertex, State s_fw, State s_bw) const;
    double min_domination_cost() const;
};

// Bundle into a resource pack
using MyPack = ResourcePack<StandardResource, MyResource>;
Solver<MyPack> solver(pv, MyPack{std_res, my_res}, opts);
```

## Examples

[`examples/`](https://github.com/spoorendonk/bucket-graph-spprc/tree/main/examples)
holds two standalone programs, built at top level as
`build/examples/example_basic_spprc` and `build/examples/example_custom_resource`:
`basic_spprc.cpp` solves a 5-vertex SPPRC with time windows, and
`custom_resource.cpp` implements a capacity resource through the `Resource`
concept. The built-in resources are under
[`include/bgspprc/resources/`](https://github.com/spoorendonk/bucket-graph-spprc/tree/main/include/bgspprc/resources).

## API reference

The labeling engine behind `Solver` (`BucketGraph`, `bucket_graph.h`) is not
listed here.

### Solver

```{doxygenclass} bgspprc::Solver
```

`Solver::Path` and `Solver::WalkCost` are the engine's types, defined in
`bucket_graph.h`:

- `Path`, a path a solve returns: `std::vector<int> vertices` and
  `std::vector<int> arcs` in order from source to sink, and `double
  reduced_cost` and `double original_cost`.
- `WalkCost`, what `cost_of` returns for a feasible walk: `double
  reduced_cost` and `double original_cost`.

```{doxygenenum} bgspprc::Stage
```

```{doxygenenum} bgspprc::Direction
```

```{doxygenenum} bgspprc::Symmetry
```

```{doxygenvariable} bgspprc::INF
```

```{doxygenvariable} bgspprc::NEG_INF
```

```{doxygenvariable} bgspprc::EPS
```

### Problem data

```{doxygenstruct} bgspprc::ProblemView
```

```{doxygenstruct} bgspprc::AdjacencyView
```

```{doxygenclass} bgspprc::CsrAdjacency
```

```{doxygenstruct} bgspprc::Adjacency
```

### Resources

```{doxygenconcept} bgspprc::Resource
```

```{doxygenstruct} bgspprc::ResourcePack
```

```{doxygentypedef} bgspprc::EmptyPack
```

```{doxygenstruct} bgspprc::StandardResource
```

```{doxygenstruct} bgspprc::SideResources
```

```{doxygenvariable} bgspprc::kMaxSideResources
```

```{doxygenstruct} bgspprc::CumulativeCostResource
```

```{doxygenstruct} bgspprc::PickupDeliveryResource
```

#### ng-paths

```{doxygenstruct} bgspprc::NgPathData
```

```{doxygenclass} bgspprc::NgPathView
```

```{doxygenstruct} bgspprc::NgPathResource
```

#### Rank-1 cuts

```{doxygenstruct} bgspprc::R1Cut
```

```{doxygenstruct} bgspprc::R1VertexCut
```

```{doxygenclass} bgspprc::BasicR1CData
```

```{doxygenclass} bgspprc::BasicR1CView
```

```{doxygenstruct} bgspprc::BasicR1CResource
```

```{doxygentypedef} bgspprc::R1CData
```

```{doxygentypedef} bgspprc::R1CView
```

```{doxygentypedef} bgspprc::R1CResource
```

```{doxygentypedef} bgspprc::R1CState
```

```{doxygenstruct} bgspprc::R1CFit
```

```{doxygenstruct} bgspprc::R1CError
```

```{doxygenenum} bgspprc::R1CErrc
```

```{doxygenvariable} bgspprc::kR1CMaxDenominator
```

### Executors

```{doxygenconcept} bgspprc::Executor
```

```{doxygenstruct} bgspprc::SequentialExecutor
```

```{doxygenclass} bgspprc::ThreadPool
```

```{doxygenclass} bgspprc::ThreadPoolExecutor
```

```{doxygenstruct} bgspprc::StdThreadExecutor
```
