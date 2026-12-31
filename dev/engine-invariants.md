# Engine invariants

What must stay true when you change the labelling engine
(`include/bgspprc/bucket_graph.h`, `solver.h`, `label.h` and the resources): read
this before you change any of them.

Breaking one of these gives a wrong result or a memory blow-up. This page has the
invariants that span several functions. One that belongs to a single function or
member is in the comment there (for example `ViewSetup`, `lay_bucket_arcs`,
`eliminate_and_repair`, `push_entry`, `BucketLabels::at`, `closed_`,
`min_dom_cost_`, `eager_dominance_active`): read the comments of everything you
change or call. Check a change to `bucket_graph.h` against both.

## Structure

- `Solver<Pack, Exec>` (`solver.h`) wraps `BucketGraph<Pack, Exec>`
  (`bucket_graph.h`) with stage control: one stage per `solve()`, Heuristic1 →
  Heuristic2 → Exact across calls, Enumerate only on request. A `Solver` starts
  at `Stage::Heuristic1`, whose empty result proves nothing: a test or
  benchmark that needs a proven result calls `set_stage(Stage::Exact)`.
- The engine finds an ng resource by duck-typing `compress_state`, so a view
  type keeps it. R1C views keep the `is_r1c_resource` tag, which the engine does
  not read but flowty's `has_r1c` does.
- An R1C state is in the layout of the vertex it is at: read its bits only
  through `field(cut, vertex)`
  ([rank-1 cut layout](development.md#rank-1-cut-layout)).
- **Defaults by mode** (#347). An option whose default goes by the mode or the
  number of main resources is a `std::optional<bool>` in both `Options`,
  resolved in one place (`resolve_mode_options`) each time a build finds the
  mode in force (#277). Read `mode_opts_`, never `opts_`: as a `bool` an
  optional says only whether it is set. A default never makes a constructor
  throw or takes the effect from an option the caller turned on: one that would
  goes into `excludes_cross_join`, or its like, with a case in
  `tests/test_mode_options.cpp`.
- `Label` has no padding (64 B for an ng or single-standard label, one cache
  line) and a `VertexArc` is 32 B. `static_assert`s hold both: keep them when
  adding a member.
- **A vertex holds its arcs once a direction, each bucket a mask of them**
  (`BucketArcTable`, #368), with a 2 B target for each bucket and arc, the
  target's offset in its vertex. `arc_target` is the one rule for targets: the
  build writes the column by it, jump arcs use it, and so does a grid with over
  65,536 buckets at a vertex, which has no column. A bucket's arcs come in
  adjacency order: label counts depend on it.
- Keep these in step, each pair being one rule written twice:
  - `cost_of(arcs)`, which reprices a walk, and `extend_label`;
  - `arc_bound_exceeds` and `least_arc_bounds` (#302);
  - the join's tests in `collect_concat_candidates` and those of `least_join`
    (#302), and its first bucket `k_lo` and `arrival_bw_c_best` (#351);
  - the labels and arcs the join takes, and those `least_partner_join` counts
    (#376): a join it leaves out makes the bound too high and loses paths;
  - the `EPS` of `past_mid`, of the join and of `drop_below_midpoint`'s
    `under_window` (#350);
  - `over_bound` in `process_scc`, before a label is built, and `pre_filter`'s
    completion test after it (#374): the first may be true only where the second
    is or the label's bucket has bound `INF`, in rounding too, so it adds the
    costs up in `extend_label`'s order.

- **One setting at every thread count** (#371). What a solve does by default
  never goes by the thread count or the executor, but where the order of the
  work forces it: a direction reads the other's labels (`prune_past_mid`,
  `arrival_prune`, `completion_from_backward`) only once that one is done.

## What a solve proves

- **Proof holds per cost and `theta`.** `c_best`, the completion bounds and the
  labels prove something only for the costs and `theta` they were made at.
  `update_arc_costs()` clears `exact_complete()` and `bounds_cover_gap()` (#160),
  and elimination and fixing at a gap above the solve's `theta` wait for
  `label_bounds(gap)` (#116). After changing a resource through `resource<R>()`
  or borrowed data, call `update_arc_costs()` or `resources_changed()`.
- **An inexact solve proves nothing.** One cut by a label cap (`passes_must_end`)
  or run at a heuristic stage leaves `exact_complete()` false, and elimination
  and fixing skip it (#115). Clear `memory_cap_hit_` and `interrupted_`
  wherever `label_cap_hit_` is cleared.
- **A stopped solve leaves nothing** (#325). Once `stop_asked()` is true it
  stays so for the solve, on every thread, and what labelling and the join were
  making is left half done: read only the labels at the sink after it. Whatever
  a solve newly keeps for the next one, drop in `forget_stopped_solve()`. A new
  phase that can run long asks `stop_asked()` with its thread's `PollPace`, in
  its outermost loop that turns often enough.
- **No stop check in the label loop** (#325). `process_scc` asks
  `passes_must_end()`, the caps and the interrupt, before each `kLabelChunk`
  labels of a bucket. Polls inside the loop cost 1–2% of a GCC build's time
  even with no interrupt set.
- **Nor does a throw** (#183, #186). Reset what a solve sets up in
  `abandon_solve()` or at the next solve's start, change bucket or jump arcs
  after `build()` only inside `change_arcs`, and rebuild from `Solver` only
  through `rebuild()`, except inside `solve()`, which has dropped the last
  solve's claims already (`try_refine_buckets`).

## Labelling and labels

- **Windows.** A load may pass its window's bound by `EPS`, everywhere (#348):
  a new window check asks `over_window` or `under_window` (`types.h`).
- **Dominance.** In every scan `q` compares exactly, never within `EPS` (#114;
  the bidirectional join keeps `EPS` on `q`), and cost within
  `cost_slack()` of the victim's cost, as in `dominates()` (#247; only
  Heuristic1's single-label replacement keeps `EPS`). The pack stops adding up
  domination costs once the dominator's cost and the sum are over that limit
  (#373), which must give the whole sum's verdict: ask with the last compare's
  own expression, as a difference rounds another way, and give a limit only
  while no resource's cost can be negative (`dom_costs_only_add_`).
- **Releasing labels.** Release only a label nothing points to: never one that
  was extended (but through `release_parents`' cascade, once childless), one in
  a bucket vector or from `live_bi`, or a warm parent (`warm_parents_`,
  `holding_releases_`); and into the pool it came from (`bw_own_pool_`). Every
  insert path counts its parent's child (`count_child`), and a counted label is
  freed only through `free_childless`. A parallel compaction task frees
  nothing: `free_compacted_tails` does, on the direction's own thread.
- **Dominance keys.** The ng column and `dominates()` read `label_ng_bits()`,
  which with `ng_reachability` adds the customers out of reach (#338). Extension
  and the join read the label's state, never the column.
- **Scan index** (#369). While a bucket's `indexed` is set, its `ScanIndex` holds
  the same entries as its columns, by `size_group` and then by cost: whatever
  adds, moves or drops an entry updates both or calls `drop_index()`. Only
  `dominated_in_bucket` reads it, for a yes or no. Code that needs the cost order
  or an entry's place reads the bucket.
- **Several passes.** With `balance_midpoint` `process_scc` runs over an SCC
  once a step (#328): what it keeps per solve must survive that, as
  `scc_labels_` does. Its cutoff is `label_limit(dir)`, never `midpoint_`. The
  next direction is picked by counts, never times, or the labels would depend on
  the threads.
- **Dropped labels.** Dominated labels leave their bucket at insertion
  (`place_label`, #215), but never the bucket `process_scc` is walking
  (`live_bi`), where they stay marked until `compact_labels`.
- **Each path once.** On a 2D grid one path can have two labels at incomparable
  `q` (two jump arcs for one arc, `multi_jump_front_`): keep both, since each
  admits paths the other does not, and let `select_distinct` drop the repeat
  (#164). Symmetric mode reaches each tour once per orientation:
  `select_distinct` turns it to its canonical one (`canonicalize_tour`, #268)
  and the caps take `max_path_copies`; don't filter one orientation's candidates
  instead. `canonicalize_tour` reverses by `paired_arc`, never `mirror_arc`.
  The join takes only forward labels never extended, but for `cross_join`
  (below), and warm injection leaves one label per warm walk (`warm_extended`,
  #266, #275).
- **One order of paths** (#361). `CandidateOrder` settles every tie, in the join's
  heaps and in the sorts, by what the paths are, never by when they were found.
  So the paths a limit returns are the first of the unlimited solve's, at any
  thread count (`tests/test_tie_order.cpp`) but for the exceptions
  `docs/cpp.md`, Executors, lists. A search that prunes by a kept
  path's cost must still reach a join of that very cost: prune only above it,
  with a pad for the rounding of the bound (`set_bound` in the join). The pad
  assumes that no `concatenation_cost` is negative; none in the library is.
- **All paths or none under `max_enum_paths`** (#381). Whatever cuts such an
  enumeration clears `enum_complete_` or sets `interrupted_`, and
  `enumeration_void()` then empties the result. Never return some of them: which
  joins came before the cap depends on the threads. Count candidates against
  `enum_candidate_cap()`, which allows a tour both its orientations, and
  distinct paths against `enum_path_cap()`.
- **`max_join_candidates` cuts by the count of joins alone** (#383). Whether a
  solve is past it is decided by the exact number of joins below theta, so every
  chunk that kept them all adds its last ones to `gathered` as it ends. Decide it
  by anything a chunk saw on the way, and the paths depend on the threads.
  Whatever leaves out a path the caller asked for sets `paths_cut_`: never drop
  one silently. The flag is cleared wherever `interrupted_` is.
- **Joining across the midpoint** (`cross_join`, #333, #357). Labelling and the join
  both ask `crosses()`: an arc neither takes loses a path, one both take joins it
  twice. Warm injection asks it too, and leaves such an arc to the join (#356).
  Read `crossing_`, set per solve, never the option: `label_path_bounds()`
  is `Stage::Exact` too and must leave no arc out. The join may skip the
  buckets below the crossing only when no cap cut the labelling, and the caps of
  an enumeration clear `enum_complete_` alone. The join takes a label across
  each arc that crosses, extended or not, and an unextended one across every arc.
  In bidirectional mode only forward labels are left out: a backward one is the
  partner, complete at or above the midpoint (`least_consumption_in`), and a
  head whose window opens past the midpoint is crossed into from any load.
  `c_best` then has no label past the midpoint, so nothing may read it there as
  proof: elimination falls back on the completion in any case
  (`fw_prefix_bound`), and `bucket_bound_exceeds` in symmetric mode, where even
  without the option no label is two arcs past the midpoint (#355, #358).
  The best cost hides a mistake here, and `select_distinct` drops a second
  join's path: test with dominance off, the paths against a brute force's and
  the joins (`path_candidates()`) against one per orientation of a tour
  (`tests/test_cross_join.cpp`, and `test_cross_join_bidir.cpp`, one per path
  unless an arc has several jump arcs out of a bucket). Nor does such a solve enter a wrongly fixed
  bucket, an enumeration included: look the buckets up on the brute force's
  tours, and ask `label_path_bounds()`, which labels every load.

## Bounds and directions

- **Bidirectional bounds.** `c_best` is a bound only at or below the midpoint
  the last solve labelled with (`labelled_mid_`), `bw_c_best` only at or above
  it; elsewhere use `fw_prefix_bound` and `bw_suffix_bound` (#111). Fixing needs
  the forward, backward and concatenation bounds all above `theta`.
- **Backward labels may be missing below the midpoint**
  (`drop_below_midpoint`, #350). Anything new that reads them or `bw_c_best`
  after labelling takes the completion bound there, as `bw_suffix_bound` does.
- **Both directions at one bucket.** A path's forward and backward loads at a
  vertex may round to either side of a bucket edge (#348). Fixing reads
  `c_best_bound_` and `bw_c_best_bound_`, which count a label across the edge
  too and are saved before the backward post-pass prune (`save_c_best_bounds`).
  In symmetric mode only `c_best_bound_` counts so, as `label_path_bounds()`
  labels backward there. `bw_c_best_bound_` is the mirrored `c_best`, which
  misses the partner of a load on a bucket edge, whole loads too: it proves
  nothing alone, and fixing rests on the prefix and `suffix_completion` (#358).
  A search for join partners by bucket widens its range by `join_pad`.
- **A bucket is [lb, ub)**, closed only as its vertex's last: backward code
  takes its largest load from `bucket_top`, never from `ub` (#344), but for the
  two places whose comments say why.
- **`c_best_` and `bw_c_best_` are cumulative** over a vertex's earlier (later)
  buckets on both axes. `arrival_prune` and `arrival_join_bound` read one value
  for a whole range of buckets on that ground, and `scc_c_best` also needs
  `reset_c_best()` before each solve, and no bucket's bound to change outside
  its own SCC while a direction is labelled (#339, #349, #351).
- **With a caller's bucket arc filter**, elimination and fixing read the opposite
  direction's completion through `prefix_completion` and `suffix_completion`,
  never at the bucket itself (#317).
- **Switching direction modes.** A build may switch between bidirectional and
  forward-only (#277). Backward state must not
  outlive a switch to forward only, nor `label_path_bounds()` there: what a build
  adds per backward direction, `drop_backward()` drops (#302). Read the mode
  from `opts_.bidirectional`, never from `opts_.symmetric`.
- **Symmetric mode lays its backward side on demand** (#372): arcs, SCCs and
  `bw_completion_` are empty after a build and a solve, but for the arcs and
  SCCs under a caller's filter with `no_jump_arcs`. Whatever reads them
  outside a solve calls `need_backward_bounds()` first, before it changes an
  arc, and counts take `unlaid_bucket_arc_count()` along. That leaves out a
  filter's backward jump arcs, so what decides by a count calls
  `lay_filtered_backward()` first, as the A+ refinement does.
- **Parallel directions.** Under parallel bidir and `concurrent_setup` a
  direction writes only its own state (its pool, `completion_scratch(dir)`,
  label columns). A member of the graph that it writes for every label or look
  is aligned so that the directions share no 64-byte cache line: `DirCounters`
  and `PollPace` to 64 bytes, `BucketLabelPool` to 128 (#366).
- **Completion bounds** cover every move a label can make, the jump to a later
  bucket of its vertex included (`for_each_completion_edge`), and no more: an
  arc into the depot in symmetric mode ends the path (`kPathEnd`), as nothing
  extends a label that is back there (#123, #388). Not in a graph with a loop at
  the depot: a label that took only loops has not left yet and goes on, and
  mirrored in the join it has them after the way back. Read the bound past an
  arc through `rest_after`, never at the depot's bucket: that one is over the
  tours a label yet to leave can make. The labelling's SCCs keep the arcs into
  the depot, for its order; `split_at_path_ends` takes them out before the lap
  bound prices a component (#390).
  They count no resource's cost, so none may be negative on extension (the
  `Resource` concept, #374).
  `completion_bounds()` holds nothing that labelling makes: a solve computes
  these bounds once, before labelling, in every mode (#365). The forward ones
  `completion_from_backward` takes from the backward labels are kept apart, in
  `fw_partner_completion_` (#376): they hold for one solve's labels and `theta`,
  and only `process_scc` may read them. A `NEG_INF` completion
  makes bound sums NaN: compare through `bound_exceeds`.
