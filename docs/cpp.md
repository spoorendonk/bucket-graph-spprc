# C++ reference

The user-facing part of the library, in namespace `bgspprc`: describe the
problem in a `ProblemView` over arrays you own, bundle the resources past the
grid's main ones in a `ResourcePack`, and solve with a `Solver`.

Headers are under `include/bgspprc/`; `bgspprc.h` includes all but
`executor_thread.h` (`StdThreadExecutor`), `resources/cumulative_cost.h` and
`resources/pickup_delivery.h`.

## Using it from CMake

Header-only: link the target `bgspprc`, which brings the include root
(`include/`) and C++23. It needs CMake 3.25 and GCC 14, Clang 18 or Apple
clang 17 on; the example's `<print>` also needs libstdc++ 14 or libc++ 17. Fetch a release, `GIT_TAG` pinned to its tag so a build can be
repeated:

```cmake
cmake_minimum_required(VERSION 3.25)
project(app LANGUAGES CXX)

include(FetchContent)
FetchContent_Declare(bgspprc
    GIT_REPOSITORY https://github.com/spoorendonk/bucket-graph-spprc.git
    GIT_TAG        v0.3.0)
FetchContent_MakeAvailable(bgspprc)

add_executable(app main.cpp)
target_link_libraries(app PRIVATE bgspprc)
```

- **Clone or submodule** in your source tree: `add_subdirectory(bucket-graph-spprc)`
  replaces the `FetchContent` lines.
- **A release's known issues**: [Results](results.md#known-issues).
- **No optimization flags**: the library passes your target no `-O` or
  `-march`. The repository's CLI and tests build with `-O2`, and
  `-march=native` where the compiler has it; add the same for comparable speed.

A solve from arrays: a `ProblemView` over them, then `Solver`'s stage, build
and solve.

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

Its CMake options, by default:

| Option | Top level | Embedded | Effect |
|---|---|---|---|
| `BGSPPRC_BUILD_CLI` | ON | OFF | build `bgspprc-solve` and `bgspprc-solve-nosimd` |
| `BGSPPRC_BUILD_TESTS` | ON | OFF | build the tests; configure downloads Catch2 |
| `BGSPPRC_BUILD_EXAMPLES` | ON | OFF | build `examples/` |
| `BGSPPRC_DISABLE_SIMD` | OFF | OFF | scalar paths only, also in targets that link `bgspprc` |
| `BGSPPRC_NG_WORDS` | 0 | 0 | the CLI's ng memory: 0 the local remap, `W` (1 to 99) the global set of `W` words ([ng memory](#ng-memory-local-remap-or-global-set)) |
| `BGSPPRC_R1C_WORDS` | empty | empty | rank-1 cut state widths, as in `"1;2;4"` (words, 1 to 99 each): with any, the CLI also reads VRPSolver's pricing problems (`.json`), each at the narrowest width that holds its cuts; each width adds to the build's time and memory |

## Bucket steps

A step left at 0 is derived from `.xi`, the buckets per vertex (default 100,
25 up to v0.2.0; doubled when dominance gets expensive; [Method](internals.md#bucket-graph)).
To fix them: `.bucket_steps = {10.0, 1.0}` in the options.

## What an empty result proves

A solve returns only paths of reduced cost below `theta` (`Options::theta`,
default -1e-6, or `set_theta()`; [Cost changes](#cost-changes)): no path
means none is that cheap, not that the optimum is 0 (raise `theta` for the
cheapest path whatever its cost). It is proof only of an exact solve:

- **Stages.** One `solve()` runs the current stage and may advance it
  ([Method](internals.md#stages)). A new solver starts at `Heuristic1` and
  never enters `Enumerate` by itself: `set_stage(Stage::Enumerate)` does, and
  `enumerate(gap)` enumerates once without changing the stage.
- **Heuristic stages prove nothing**: their dominance ignores every resource
  but the main ones, and `Heuristic1` keeps one label per bucket. Call
  `set_stage(Stage::Exact)` first.
- **`exact_complete()`**: the last solve was exact, hit no label cap
  (`Options::max_scc_labels`, or the memory cap below) and was not stopped by
  its interrupt; when false, a path below `theta` may have been missed.
  `label_cap_hit()` reports the caps alone, `interrupted()` a stop.
- **Interrupt** (opt-in, #325): `set_interrupt()` takes a stop request that
  long searches poll, for a time limit or a cancel button
  ([Stopping a solve](#stopping-a-solve)).
- **Memory cap** (opt-in, #230): `Options::max_label_bytes` stops labelling
  once the label pools' blocks hold that many bytes, rather than leaving the
  kernel to kill the process. The solve then returns the paths it has, and
  `memory_cap_hit()` and `label_cap_hit()` are true, `exact_complete()` false.
  It is checked before each 32 labels of a bucket, so each direction may pass
  its share by what extending that many opens. It counts the pools only, by the blocks they open (`label_pool_bytes()`):
  with `grow_label_blocks` (on by default) a pool also holds the unused rest
  of its current slab, under 256 KB. The grid, the bucket label vectors and
  the join come on top: on the large DIMACS graphs of #230 the pools were
  45–66% of the peak with blocks of 64 labels (`grow_label_blocks` off), and
  are a smaller share with growing blocks, which took them to 0.36× on
  #229's rows (#235).
- **Every path within the gap, or none** (opt-in, #381):
  `Options::max_enum_paths`, or `set_max_enum_paths()` before an
  `enumerate(gap)`, caps the paths of an enumeration alone; the solves of the
  other stages do not read it. A gap that holds more paths than that ends the
  enumeration at the cap, with `enumeration_complete()` false and no paths
  returned; exactly that many are complete. So the cap bounds the memory of the
  join, over all its threads, where a wide gap can hold hundreds of millions of
  paths over few labels. With it set, an enumeration that `max_enum_labels`,
  another cap or the interrupt cut returns no paths either, and does not join.
  With `max_paths` set too the smaller is the cap. In symmetric mode it counts
  tours. With two main resources a path may be found more than once, and each
  time counts, so there fewer paths than the cap may end the enumeration.
- **A bound on the joins held** (on by default, #383):
  `Options::max_join_candidates`, 16,777,216 by default and 0 for none, bounds
  the memory of a bidirectional pricing join that keeps every path below
  `theta`: one with neither `max_paths` nor `max_built_paths`, or with
  `max_built_paths` and `prune_to_built_paths` off. A join takes 40 bytes, so
  the default holds 0.67 GB of them, over all threads together, and up to as much
  again while the threads' joins are merged. Up to the bound nothing changes. Past it the join keeps only the cheapest:
    - **With a limit on the paths** the same paths come back as without the
      bound.
    - **With no limit** only the 65,536 cheapest paths do (the bound, if that is
      smaller; in symmetric mode up to twice as many), and **`paths_cut()`** is
      true if that may leave any out. So a solve that finds one join more than the bound returns far fewer
      paths than one that finds as many. `exact_complete()` stays true, as the
      cheapest path is among them: test `paths_cut()` where you need them all.
    - After elimination on two main resources a path may be found more than
      once. There a solve may return fewer paths than its limit, and
      `paths_cut()` says so.

  Which of these holds does not depend on the number of threads. The paths
  returned take more memory than the joins, some 250 bytes each: without a limit
  about 4 GB just below the default bound. Set `max_built_paths`, or a lower
  bound, where that is too much. Enumeration does not read it (`max_enum_paths`
  above does that).
- **Pool reuse**: `Options::release_dominated` (on by default, #242) gives a
  label dominated before it was extended back to the pool, and
  `release_parents` (#240, on by default since #248) also one that was
  extended, once no child of it is left in a bucket. Neither changes paths,
  costs or label counts, unless `max_label_bytes` cuts the solve, which may
  then get further;
  `label_slots()` and `labels_released()` show what they saved.
  `grow_label_blocks` (#235, on by default since #250) gives a bucket blocks
  of 8, 16, 32, then 64 labels, so a bucket with few labels takes less room;
  it changes no label count either, and `label_pool_bytes()` shows the bytes.
- **Eliminated arcs and fixed buckets** are outside the proof. They stay out
  after `update_arc_costs()`, though ruled out at their own call's costs: a
  later solve finds a path at most as costly as the best of those that cost
  the gap or less then, not always the best of all. `n_fixed_buckets()`
  counts the buckets ruled out, `n_closed_buckets(dir)` those labelling
  keeps out of, which can be fewer.
  `reset_elimination()` or a grid rebuild brings them back; unlike a rebuild
  or `update_arc_costs()`, `reset_elimination()` leaves `exact_complete()` as
  it was.
- **ξ-doubling.** An exact solve that finds nothing may rebuild the grid and
  solve again at the same costs; `exact_complete()` then describes the second
  solve. It does not refine while any bucket is fixed or arc eliminated: call
  `reset_elimination()` first to allow it.

In symmetric mode a tour and its reverse are one path: it is returned once,
in the orientation whose vertex sequence is lexicographically smaller, and
counts once toward `max_paths` and enumeration (#268). The reverse takes
for each arc an arc back alike in resource use and original cost, with a
reduced cost within 1e-9 relative (rounding apart); for a tour over an arc
without one, symmetric data is not what the solver was given, and both
orientations may come back.

`Options::cross_join` (#333, #357, on by default since #347) makes an exact
bidirectional or symmetric solve create fewer labels, by joining across the arc
that crosses the midpoint. The best cost is the same, but with `max_paths` other
than 1 the other paths returned may differ, and in symmetric mode are usually
worse, so in column generation compare the number of rounds with it set to
`false` too. A complete `enumerate()`
returns the same paths with it; one that `max_paths` or a label cap cuts may
return fewer. In bidirectional mode only the forward direction makes fewer
labels, so where the two run on threads, try a `mid_frac` a little above 0.5
with it: at 0.5 the solve still waits for the backward one. Set to `true`, a
`std::invalid_argument` refuses it in mono mode, with `join_dominance` and, in
bidirectional mode, with `balance_midpoint`. Left unset, it is off in mono mode
and with `join_dominance` or `join_skip_extended`, and in bidirectional mode
also with `balance_midpoint`, or with `arrival_prune` unless the two directions
are labelled in parallel. This holds in every stage, so turning one of these on
may change the paths beside the best one: to compare with and without it, set
`cross_join` to `false` in both.

`cross_join`, `side_join_bound`, `drop_below_midpoint`, `scc_c_best` and
`skip_batch_sorts` are each a `std::optional<bool>`: left unset, they follow the
mode and the number of main resources (the table in
[the method](internals.md#features)), and a value set always wins.
`mode_options()` gives what is in force. As a `bool`, an option of these only
says whether it is set.

## Stopping a solve

One exact solve can take minutes. `set_interrupt()` gives the solver an
`Interrupt` (`executor.h`), a function it polls while it labels and joins, and
the first `true` stops the solve:

```cpp
const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
auto late = [&] { return std::chrono::steady_clock::now() >= deadline; };
solver.set_interrupt(Interrupt::of(late));  // holds `late` by address
auto paths = solver.solve();
if (solver.interrupted()) {
    // each path is feasible, but a cheaper one may be missing
}
solver.set_interrupt({});  // before `late` goes out of scope
```

- **A stopped solve proves nothing**: `exact_complete()` is false, and so is
  `enumeration_complete()` after an enumeration. `label_path_bounds()` returns
  an empty `std::optional`, and an elimination or fixing whose own labelling
  is stopped does nothing.
- **It leaves nothing behind**: the stage does not advance, and the next solve
  is the one it would have been without the stopped one. Arcs eliminated and
  buckets fixed before stay so. The exception is an exact solve that found no
  path, refined its bucket grid and was stopped solving again: the finer grid
  stays.
- **Threads**: with a parallel executor the function may be called from several
  threads at once. An exception from it leaves `solve()`.
- **How soon**: each thread calls the function about every 0.1 s, and once at
  the start of each solve; `set_interrupt()`'s second argument sets another
  interval. The interval is a target, not a guarantee: with large ng sets, in
  solves of minutes, 0.36 s was measured between two calls. The solver looks at
  the clock between groups of 32 labels and between arcs of the join, so where
  extending one label takes long, a stop waits for the rest of its group.
  Building the grid, the setup before the first label, bounding a negative
  cycle by its laps for the completion bounds, removing dominated labels
  between groups of buckets, pruning backward labels before the join, sorting,
  elimination, fixing and `path_bounds()` are not polled, so a stop waits for
  them to end.

## Cost changes

- After changing reduced costs, even in place, call
  `solver.update_arc_costs(reduced_costs)` before the next `solve()`: the
  solver copies arc costs into its bucket arcs and stores the pointer, so keep
  that array alive until you pass another. `build()`, `adapt_bucket_steps()` and
  `reset_elimination()` do not read it, so it may be gone by then if you pass a
  new one before the next solve. With `Options::arc_costs_at_build` (off by
  default) these three read it too, to lay the bucket arcs at its costs rather
  than at `arc_base_cost`.
- Call it too after changing a resource's data, such as an `R1CData`'s cuts or
  duals or a resource reached through `resource<R>()`.
- `solver.set_theta(theta)` moves the cutoff for the next `solve()`, without a
  rebuild (`Options::theta` is where it starts; `theta()` reads it). With a
  column generation subproblem's dual `π`, a path's reduced cost is its arcs'
  sum less `π`: keep `π` off the arcs and set the cutoff to `theta0 + π` each
  iteration. Every gap argument (`eliminate_arcs`,
  `eliminate_arcs_label_based`, `fix_buckets`, `enumerate`) is a cutoff on
  the same arc sum, so add `π` to each. A path's `reduced_cost`, and
  `cost_of()`, are that arc sum too: subtract `π` for the column's reduced
  cost. A change of cutoff keeps what the last solve proved; `set_theta()`
  refuses a NaN with `std::invalid_argument` (`Options::theta` and the gaps
  are not checked).
- When one direction of an exact bidirectional solve makes most of the labels
  (`non_dominated_labels(Direction)`), `Options::balance_midpoint` (#328, off
  by default) lets the solve choose the midpoint while it labels, with the
  same best cost; `labelled_midpoint()` tells which it took. It
  replays warm paths only up to the first fifth of the resource's range.
  With `mid_frac` 0 it does not move the midpoint of the other stages.
- With a cutoff close to the optimum, `Options::completion_prune` (#318, on by
  default) can save a solve many labels: it drops each label that cannot
  reach a path below `theta`, in every mode and stage. An exact solve returns
  the same best cost (with a
  bucket arc filter, a bidirectional or symmetric solve keeps only the filter's
  promise: the bounds read the forward lists, which a join's other half may
  leave). Elimination and fixing at a gap above `theta` then need labels at
  the gap: `Solver` makes them first, `BucketGraph` does nothing until
  `label_bounds()`.
- `Options::early_completion_prune` (#374, on by default) tests that bound
  before a label is built as well, from its parent's cost and the arc's. It
  saves building labels that would be dropped at once, over the bucket arcs a
  filter leaves as over whole arcs. An exact solve returns the same paths (with
  a bucket arc filter, as above; with `balance_midpoint`, or in a later solve
  with `mid_frac` 0, it may take another midpoint, and a `Solver` may refine its
  grid at another solve, and so return other paths beside the best); a heuristic
  stage may return others. `labels_created()` counts the labels built, so it falls.
- `Options::completion_from_backward` (#376, on by default) tightens that bound
  for the forward labels of a bidirectional solve that labels backward first
  (one thread, no `balance_midpoint`): it takes it from the backward labels,
  which respect ng sets, cuts and dominance, not from the arcs alone. An exact
  solve returns the same paths, with the exceptions above; one that a label or
  memory cap cuts, or a heuristic stage, may return others.
  `completion_bounds()`, elimination and fixing keep the bounds from the arcs,
  but with fewer forward labels the last two may remove more buckets and arcs,
  none of them on a path below the gap.
- `Options::scan_index_from` (#369, 64 by default, 0 turns it off): from that
  many labels on, a bucket keeps its label columns a second time, by the size of
  the ng set, and an exact solve finds sooner whether a new label is dominated.
  It acts while no rank-1 cut is active. The labels and paths are the same, with
  one exception: where another resource of the pack takes part in dominance,
  `dominance_checks()` may differ, and with it a midpoint or a grid chosen by
  count, and then the labels, their counts and the paths beside the best. It pays
  with long routes and large ng sets: at ng 24, six of seven such solves were 1.5
  to 4.3 times as fast with it. The price is memory: the label columns take about
  twice as much, which raised the peak of the process by up to about 24% where it
  was measured, and `max_label_bytes` does not count it. An instance may pay that
  and gain nothing: F-n45-k4_a at ng 24 took 11% more memory and the same time.
  Set it to 0 to get that memory back.
- Keep the reduced costs in an array of their own: `arc_base_cost` is read at
  `build()` and gives a path's `original_cost`, so rewriting it after `build()`
  leaves `original_cost` wrong until the next `build()`.

## Path bounds

A caller that fixes variables itself can read lower bounds on path costs, per
vertex and per arc (#302). Two calls return a `PathBounds`:

- `solver.path_bounds()` labels nothing. It gives the bounds elimination and
  fixing work with, as the last exact solve left them. They are not least
  costs: past the midpoint, and towards the sink in a forward-only solve, they
  ignore every resource but the main ones and take loads by bucket.
- `solver.label_path_bounds(gap)` labels both directions over the whole window,
  in every mode, and gives the least costs themselves. It costs the time and
  memory of a forward and a backward solve without a midpoint, needs no solve
  before it, and returns no paths. `INF` prunes nothing; a smaller `gap` prunes
  every label that cannot be on a path below it.

```cpp
if (const auto b = solver.label_path_bounds(gap)) {
    for (int a = 0; a < problem.n_arcs; ++a) {
        if (b->through[a] >= gap) {
            // no path below gap takes arc a
        }
    }
    const std::array q{load};              // one entry per main resource
    const double to_v = b->prefix(v, q);   // source to v, arriving with at most q
    const double from_v = b->suffix(v, q); // v to the sink, leaving with q
}
```

What the values hold for:

- **Paths below `valid_below`**, the cutoff the labels were pruned at (`INF`
  when none were): such a path's part up to `v` costs at least `prefix(v, q)`
  at the loads `q` it has at `v`, its part from `v` on at least `suffix(v, q)`,
  and the whole path at least `through[a]` for each of its arcs. A value of
  `valid_below` or more says only that no such path is there. A path within
  rounding of `valid_below` may be missed.
- **The arcs and buckets left.** What was eliminated or fixed before is not in
  the values, as with `exact_complete()`; `reset_elimination()` brings it back.
  A bucket arc filter counts as in a solve, but `label_path_bounds()` does not
  read its backward lists in forward-only mode, which only lowers a value.
- **The costs at the call.** The result is a copy, and does not follow a later
  `update_arc_costs()`.
- **Loads within `EPS`.** A load may pass its window's bound by `EPS`, as in a
  solve, and `prefix` and `suffix` compare loads within it too, so a load that
  is inexact in binary, such as a sum of tenths, still finds its own step. The
  limits of that tolerance are under
  [Main and side resources](#main-and-side-resources).

`prefix(v, q) + suffix(v, q)` bounds every path through `v` at load `q`, but
the halves need not fit together in the other resources, and a resource that
charges where two halves meet (rank-1 cuts) is in `through` only.
`prefixes.at(v)` and `suffixes.at(v)` list the steps of the bound over the
loads.

Both calls return an empty `std::optional` when the labels prove nothing.
`path_bounds()` does so until the next exact solve or labelling after
`update_arc_costs()`, `build()`, `reset_elimination()`, a heuristic or capped
solve, or one that threw or was stopped by its interrupt; `label_path_bounds()`
when a label cap cut it or the interrupt stopped it. Both
throw `std::invalid_argument` for a pack whose `min_domination_cost()` is
negative, which no built-in resource's is. After `label_path_bounds(gap)` the
per-solve statistics describe that labelling, and elimination and fixing up to
`gap` need no further one.

## Changed consumptions and windows

The solver borrows the `ProblemView`, so one solver can price the same
network with other numbers, such as the tighter windows of a branch: change
the view, then call `solver.build()` before the next solve.

- **What may change**: the numbers in `arc_resource`, `vertex_lb`,
  `vertex_ub`, `arc_base_cost` and `resource_nondisposable`. Overwrite them
  in place, or point the view at other arrays; the old arrays may be freed
  once the view no longer names them.
- **What needs a new solver**: another number of vertices, arcs or resources,
  other arc ends, another source or sink.
- **Resources that keep a pointer of their own** do not follow the view to
  another array. `StandardResource`, `CumulativeCostResource` and
  `PickupDeliveryResource` keep the arrays they were given. `SideResources`
  keeps the view's tables of arrays: it sees another array put in a table
  (`arc_resource[r]`), but not another table, nor another
  `resource_nondisposable`, whose array it keeps. Assign such a resource anew
  through `solver.resource<R>()` before the `build()`, or overwrite its
  numbers in place. `CumulativeCostResource` also keeps its `W_max` and
  `T_max`: they must bound a path's weight and time over the new numbers too
  (wider windows may let a path run longer), or a solve can miss the best
  path.
- **What `build()` does**: it reads all these numbers again, decides again
  whether the search runs in both directions (forward only while an arc
  consumes a negative amount of the first main resource;
  `solver.bidirectional()` tells), and brings back eliminated arcs and fixed
  buckets. Labels kept by `save_warm_labels()` stay, and are extended again
  over the new numbers. Reduced costs stay as last given.
- **Bucket steps** stay as they are, also those the constructor derived from
  the windows (`xi`) or the consumptions (`acyclic_steps`). Results are exact
  all the same, but after a large change a new solver may be faster.
- **If `build()` throws**, the solver has not taken the change in. Let a
  `build()` succeed before the next solve, or put the old numbers back.

## Main and side resources

- The bucket grid takes one or two main resources (`n_main_resources`, at most
  2) from the view and never reads the rest. A view without a main resource
  makes the constructor throw `std::invalid_argument`.
- The rest are the pack's to enforce. `SideResources` (`resources/side.h`)
  enforces view resources `[first, first + n)` as standard resources, e.g.
  `SideResources(pv, n_grid, pv.n_resources - n_grid)` with
  `n_grid = std::min(pv.n_main_resources, 2)`; more than `kMaxSideResources`
  throws `std::invalid_argument`.
- A load may pass its window's bound by `EPS` (1e-9), since sums of numbers
  inexact in binary, such as 0.1, round: 0.1 + 0.2 fits a window ending at
  0.3. The tolerance is absolute. Loads so large that their rounding exceeds it
  (fractional ones from about a million on) can still make the search miss a
  path that fills its window exactly, and windows meant to differ by less than
  it are the same. Whole numbers do not round: scale consumptions and windows
  to them where you can, e.g. tenths by 10.
- `solver.cost_of(arcs)` prices a source-to-sink walk (arc ids in order) as
  labeling would, under the current reduced costs and resource states: an
  `optional` of its reduced and original cost, empty if the walk is
  infeasible. Use it to reprice a column the solver did not generate.

## Executors

`Solver` and `BucketGraph` take an executor as their second template argument
(default `SequentialExecutor`). An exact solve that no cap or stop cuts returns
the same paths in the same order with each, at any number of threads, as paths
of equal cost are ordered by their arcs. What goes by label counts may differ: a
midpoint that moves (`mid_frac` 0) and when a `Solver` refines its grid, and
with them the paths beside the best one and which of equal-cost ones come back.
So may the paths with `arrival_prune`, which turns `cross_join` off where the
two directions are not labelled in parallel. With a bucket arc filter they may
differ too, each within the filter's promise, as `completion_from_backward` acts
only where one thread labels backward first.
The parallel bidirectional solve dispatches nested: `parallel_invoke(bw, fw)`, and
each side's label compaction calls `parallel_for` on the same executor.
In bidirectional mode `build()` and a solve's setup call `parallel_invoke` too,
one direction a task (`Options::concurrent_setup`, on by default); in symmetric
mode only `label_path_bounds()` does.

| Executor | Pool | Nested dispatch |
|---|---|---|
| `ThreadPoolExecutor` (`executor.h`) | a caller-owned `ThreadPool`, one dispatch at a time | runs inline on its calling thread: bidir compaction uses at most 2 threads, however large the pool |
| `StdThreadExecutor` (`executor_thread.h`) | process-wide | a waiting thread runs queued tasks, so it fans out across the whole pool |

- `StdThreadExecutor` timings therefore overstate what a `ThreadPoolExecutor`
  of the same size gives a bidir solve.
- `StdThreadExecutor` runs a thread per CPU, the calling one included, or as
  many as the system lets it start (`n_threads()`); one that cannot start is
  not an error. `ThreadPool` throws instead, since its caller chose the size.
- Started threads keep their stacks, so near an address-space limit a solve
  can still run out of memory; `SequentialExecutor` needs none.

## Sharing a pool, an adjacency and ng/R1C data

A column-generation core that prices several s-t problems over one graph can
build the expensive parts once and lend them to every solver as small
non-owning handles. **The caller
keeps each owner alive, and unchanged except as said below, for as long as any
solver borrowing it lives.**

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

- **Pool.** Copies of a `ThreadPoolExecutor` share its `ThreadPool`. Solvers
  solving concurrently on one pool do not oversubscribe it: a dispatch that
  finds the pool busy runs inline on its calling thread.
- **Adjacency.** With an `AdjacencyView` after the `ProblemView`, the solver
  builds no CSR (`owns_adjacency()` is false); without one, it builds and owns
  its own. The view must describe the `ProblemView`'s arcs (another vertex or
  arc count throws `std::invalid_argument`), a vertex's arcs in any order.
  `CsrAdjacency` builds one; `view()` on a temporary does not compile.
- **ng and R1C data.** `NgPathData` and `R1CData` own the derived tables;
  `NgPathView` and `R1CView` borrow them and bind to no temporary.
  `NgPathResource` and `R1CResource` are the owning forms, for a solver that
  shares nothing. A view with no cuts borrows an `R1CData` that has none.
- **Updating R1C data.** Call `set_cuts` between solves, never while a solver
  borrowing it is solving, then `update_arc_costs()` on each such solver: its
  next solve uses the new cuts anyway, but until then it takes the last solve
  as proof.

## ng memory: local remap or global set

Two ng resources give the same memories, and so the same paths at the same
costs:

- **`NgPathResource`** (`NgPathData`/`NgPathView`), the default, keeps a
  label's memory in a `uint32_t`, remapped to the vertex's ng set (Meta-Solver
  2026 §4.2.2). Its size does not grow with the graph, and it keeps the first
  31 entries of an ng set.
- **`NgSetResource<W>`** (`NgSetData<W>`/`NgSetView<W>`, `ng_set.h`) keeps it
  as a bit set over all vertex ids in `W` 64-bit words: an extension tests one
  bit and ANDs `W` words, with no remap, and dominance is a `W`-word subset
  test. It takes views of up to `64·W` vertices (the constructor throws
  `std::invalid_argument` past that) and keeps every entry of an ng set.

Which is faster depends on the instance; the CLI keeps the local remap unless
it is built with `-DBGSPPRC_NG_WORDS=W`, and then falls back on it, with a note
on stderr, for an instance of more than `64·W` vertices. Such a build's
`--ng K` keeps up to `K` entries a set, as many as the instance has vertices;
on the local remap `K` is cut to 31.

With either, `Options::ng_reachability` (#338, off by default) lets dominance
in an exact solve count a customer that a label can no longer reach, within the
main resources' windows, as visited by it. It creates fewer labels where the
windows bind and returns the same best cost, though another path of that cost
may come back, and fewer paths beside the best one. A custom ng resource takes
part if it has the `for_each_ng_member` of these two, and is left alone
otherwise.

## Growing ng sets

An ng-path optimum may visit a vertex twice, and is then only a lower bound
on the elementary optimum. `solve_dynamic_ng` (`dynamic_ng.h`, opt-in) grows
the sets until it is not, the dynamic ng-path relaxation of Roberti and
Mingozzi (2014): after a solve whose best path has a cycle `v … v`, it adds
`v` to the ng set of every vertex strictly inside it, and solves again. The
grid is kept between rounds; the new sets go into the pack's ng resource, and
`resources_changed()` drops the last solve as proof.

```cpp
#include <bgspprc/dynamic_ng.h>

std::vector<std::vector<int>> sets = /* N(v) for each vertex, may start empty */;
using Pack = ResourcePack<NgSetResource<2>>;
Solver<Pack> solver(pv, Pack(NgSetResource<2>(pv.n_vertices, pv.n_arcs, pv.arc_from,
                                              pv.arc_to, sets)));
solver.set_stage(Stage::Exact);  // every round runs at the stage it finds
auto res = solve_dynamic_ng(solver, sets, {.max_rounds = 50, .time_limit_seconds = 30});
// res.status: Elementary, NoPath, CannotForbid, RoundLimit, TimeLimit or Interrupted
```

It grows the pack's first `NgPathResource` or `NgSetResource<W>`
(`growable_ng_t`), on the cycles of every path the solve returns, and leaves
`sets` as the last solve used them. `Elementary` and `NoPath` answer the
elementary problem, when that solve was exact (`exact_complete()`). An
elementary path that ties with a cyclic best one is enough for `Elementary`,
and comes back first.
`Interrupted`, when the solver's interrupt [stopped a solve](#stopping-a-solve),
proves nothing. The other
statuses leave a cycle on the best path, whose cost is then a lower bound:
`CannotForbid` when every cycle of the best path needs a full set
(`NgPathResource` keeps 31 entries a set, `kNgSetCapacity`), `RoundLimit` and `TimeLimit` at a limit of
`DynamicNgOptions`. The CLI's `--dynamic-ng` runs it, with
`--dynamic-ng-rounds` and `--dynamic-ng-seconds` for the limits.

With `elementary_cutoff` (`DynamicNgOptions`, off by default) each round solves
at a cutoff just above the cheapest elementary path known: from a heuristic
solve before the first round, over the sets filled to their capacity, and from
the rounds, whose cyclic best path is repriced with its repeated visits cut
out. The optimum is the same and the rounds make fewer labels, as
`Solver::Options::completion_prune`, on by default, prunes by the cutoff. It
gives up every path costing more than the known one, so with `max_paths` other
than 1 the solve returns fewer paths. `res.theta` is the last round's cutoff;
the solver gets its own `theta` back. The CLI's option is
`--dynamic-ng-cutoff`.

Each round asks the solver for `grow_paths` paths (`DynamicNgOptions`, 100 by
default) and grows the sets by the cycles of them all, while the caller still
gets no more than `max_paths` and `max_built_paths` allow. That takes fewer
rounds over larger sets to the same optimum; which of equal-cost paths come
back may differ. A set of `NgPathResource` may reach its 31 entries sooner and
end in `CannotForbid`. `grow_paths = 0` turns it off: a round then learns from
the paths the caller gets alone, at `max_paths = 1` the best one. The CLI's
option is `--dynamic-ng-paths`.

## Rank-1 cuts

- **Denominators.** An `R1Cut`'s multipliers are k/d in (0, 1) over one
  denominator d ∈ [2, 8]: subset-row cuts SR12 to SR98, not only 3/2.
- **Bits.** A cut takes ⌈log2 d⌉ state bits (1 for d = 2, 2 for d ≤ 4, 3
  above), so one word holds 64 3/2 cuts or 21 with d ≥ 5.
  `BasicR1CData<Words>`, its view and its resource hold `Words` words.
- **Vertex memory.** `set_cuts` also takes pull-rcspp's form, `R1VertexCut`
  (`(vertex, numerator)` coefficients over one denominator, a vertex memory, a
  dual), with the `ProblemView` whose arcs it reads. With M' the memory and the
  coefficient vertices, arc (i, j) keeps the running sum iff i, j ∈ M'. The
  denominator is taken as given, not reduced.
- **Refusals.** `set_cuts` throws when the cuts need more than `Words` words.
  Both forms throw `R1CError` (a `std::invalid_argument`) with a code,
  `InvalidCut` or `TooManyCounters`, and the offending cut and vertex.

| `set_cuts` overload | A cut has its bits | `64·Words` bits bound |
|---|---|---|
| `(cuts, n_vertices, n_arcs)`, `R1Cut` only: global | at every vertex | all cuts |
| `(cuts, view)`, `R1Cut` or `R1VertexCut`: per vertex | at the vertices of M' (an `R1Cut`'s base set and the ends of its memory arcs) | the cuts sharing a vertex |

- Local cuts, as separation produces them, fit the per-vertex layout many
  times over. There `TooManyCounters` names the vertex that overflowed, and
  `field(cut, vertex)` gives a cut's place at a vertex.
  [Method](internals.md#rank-1-cuts) has the state and its extension.
- **Checking the room first.** `BasicR1CData<Words>::fit(cuts, view)`, for
  either form, tells which cuts the per-vertex layout has room for, without a
  throw. It packs as `set_cuts` does: greedily in cut order, a cut placed only
  if it fits at every vertex of its M'.
  - `R1CFit::unplaced` lists the cuts that did not fit; `bit_fails[v]` counts
    those that found no room at v (a vertex may refuse a wide field and take a
    narrower one).
  - `set_cuts` accepts the set iff `unplaced` is empty, and accepts the placed
    cuts alone, though possibly in other slots.

## Custom resources

Implement the `Resource` concept:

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

No resource may lower a label's cost: the second value `extend_along_arc` and
`extend_to_vertex` return is never negative, in either direction, and `INF`
refuses the extension. The completion bounds count the arcs' costs alone, so
with a negative one `completion_prune` (on by default), elimination and bucket
fixing can lose paths below the cutoff. Put a gain in the arcs' reduced costs
instead. The rank-1 cut resource keeps to this, as a cut's dual is at most 0.
The engine does not check it.

Nor may a join lower a path's cost: `concatenation_cost` is never negative, and
`INF` refuses the join. The bounds that skip joins and the completion bounds
leave it out, so a negative one can lose paths below the cutoff, with or without
a limit such as `max_paths`. The library's resources keep to this, and the
engine does not check it either.

A resource may also define `bool refuses_self_loop(int vertex) const`,
true when it refuses every move along an arc vertex → vertex out of any
state at that vertex. The engine then leaves such arcs out of its completion
bounds, where a negative self-loop would otherwise count as a cycle and
weaken elimination and fixing, down to nothing when the loop consumes no
main resource. The ng resources define it, true when the vertex is in its
own ng set. It must never be true for a loop the resource can take. It is
read each time the bounds are computed, but arcs eliminated and buckets
fixed on earlier bounds stay: after reconfiguring a resource so that a
loop it refused becomes allowed, call `reset_elimination()` as well as
`update_arc_costs()`.

A resource may also define `void relax_for_join(Symmetry sym, State& acc,
const State& s) const`, which widens `acc` so that it refuses a join only
where both states did: when `concatenation_cost(sym, v, s_fw, acc)` is `INF`,
so must that of every state merged into `acc` be. With `side_join_bound`, on
by default in bidirectional mode, the join then asks it about a whole backward bucket before the
bucket's labels. `SideResources` and `StandardResource` define it. A type
derived from one of them with another `concatenation_cost` must keep that
promise or hide the function.

A resource whose domination cost is a long sum may overload it with a limit,
`double domination_cost(Direction dir, int vertex, const State& s1, const
State& s2, double c, double limit) const`, and stop adding up once `c` and its
sum are over `limit`. With `d` what the four-argument form returns, it returns
`d` where `c + d <= limit`, else any value `e <= d` with `c + e > limit`. The
rank-1 cuts define it. The engine gives a limit below `INF` only if no resource
in the pack has a negative `min_domination_cost()`, so that must be a true
lower bound. Once the sum is over the limit it does not ask the resources after
it.

## Examples

Two standalone programs in
[`examples/`](https://github.com/spoorendonk/bucket-graph-spprc/tree/main/examples),
built at top level under `build/examples/`:

| Program | Source | Shows |
|---|---|---|
| `example_basic_spprc` | `basic_spprc.cpp` | a 5-vertex SPPRC with time windows |
| `example_custom_resource` | `custom_resource.cpp` | a capacity resource through the `Resource` concept |

The built-in resources are under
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

```{doxygenstruct} bgspprc::PathBounds
```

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

```{doxygenstruct} bgspprc::NgSetData
```

```{doxygenclass} bgspprc::NgSetView
```

```{doxygenstruct} bgspprc::NgSetResource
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

```{doxygenstruct} bgspprc::Interrupt
```
