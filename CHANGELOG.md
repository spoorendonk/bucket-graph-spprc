# Changelog

## Unreleased

### Added

- **Memory cap, opt-in** (#230): `Options::max_label_bytes` (`BucketGraph` and `Solver`; CLI `--max-label-mib N`) stops labelling once the label pools' blocks hold that many bytes (half for each direction of a bidirectional solve), so a large graph ends its solve with the best paths found so far instead of being killed by the kernel. A solve it cuts sets `memory_cap_hit()` and `label_cap_hit()`, `exact_complete()` is false, and the CLI warns "the memory limit stopped the solve" on stderr. It counts only the pools, which made up 45–66% of the peak on #230's DIMACS graphs; the grid, the bucket label vectors and the join come on top. Off (0) by default.

- **Per-solve cutoff** (#228): `Solver::set_theta(theta)` moves the reduced-cost cutoff for the next `solve()` without a rebuild, and `theta()` reads it; `Options::theta` is where it starts. A column generation caller keeps its subproblem dual π off the source arcs, sets the cutoff to `theta0 + π`, adds π to every gap it passes to elimination, fixing and `enumerate`, and subtracts π from a returned path's `reduced_cost`. `set_theta()` refuses a NaN with `std::invalid_argument`.

- **Global ng sets** (#223): `NgSetData<W>`, `NgSetView<W>` and `NgSetResource<W>` (`resources/ng_set.h`) keep a label's ng memory as a bit set over vertex ids in `W` 64-bit words, an alternative to `NgPathResource`'s local remap with the same memories and paths, for views of up to 64·W vertices. Unlike the local remap it keeps ng sets of more than 31 entries whole. The CLI uses it when built with `-DBGSPPRC_NG_WORDS=W` (default 0, the local remap), falling back on the local remap past 64·W vertices.

- **Rank-1 cuts with denominators 2-8** (#142, part of #86): `R1Cut` multipliers may be any k/d in (0, 1) over one denominator d ≤ 8 (SR12, SR32, SR52, SR43, SR53, SR54, SR55, SR65, SR76, SR87, SR98), not only 1/2. Each cut keeps its running sum mod d in a field of 1-3 bits. A vertex listed twice in a base set adds both multipliers, as pull-rcspp's cuts do.
  - `BasicR1CData<Words>`, `BasicR1CView<Words>` and `BasicR1CResource<Words>` hold the fields in `Words` 64-bit words; `R1CData`, `R1CView` and `R1CResource` are the one-word forms, with `State = uint64_t` as before, and a 3/2 cut is still bit c.
- **Rank-1 cuts with vertex memory** (#144, part of #86): `R1VertexCut` is pull-rcspp's cut form, `(vertex, numerator)` coefficients over one denominator with a vertex memory, set through `set_cuts(std::span<const R1VertexCut>, const ProblemView&)`. An arc keeps a cut's running sum iff both its ends are in the memory or the coefficient vertices. The denominator is taken as given, not reduced.
- **Per-vertex R1C layout** (#146, part of #86): the `ProblemView` overloads of `set_cuts` (the new `set_cuts(std::span<const R1Cut>, const ProblemView&)` and the `R1VertexCut` one) give each cut state bits only at the vertices of its M', so `64·Words` bits bound the cuts sharing a vertex rather than all of them. A cut takes the lowest place free at every vertex of its M' where there is one, so most arcs keep it in place by a mask, and otherwise each vertex's own lowest free place, which an arc moves to its place at the other end (#150). Which cuts fit is still decided by packing each vertex in cut order without gaps, and that packing is the layout wherever the shared places would leave a cut out. Each vertex stores its field masks and its own fields' β and d, not a table of `64·Words` entries. `field(cut, vertex)` reads a cut's place at a vertex. On the per-vertex layout `field(cut)` gives only the width and denominator (`word == -1`), so code reading state bits through it after an `R1VertexCut` `set_cuts` (#144) must switch to `field(cut, vertex)`. The `(cuts, n_vertices, n_arcs)` overload keeps the global layout unchanged.
- **`R1CFit` and `fit`** (#147, part of #86): `BasicR1CData<Words>::fit(cuts, view)`, a static for both cut forms, packs the cuts as the per-vertex `set_cuts` would without throwing for lack of room: `unplaced` holds the cuts with no room at some vertex of their M', and `bit_fails[v]` counts them per vertex. Unplaced cuts take no room, so the placed ones are what `set_cuts` accepts, though possibly in other slots. A malformed cut still throws `R1CError` (InvalidCut).
- **`R1CError`** (#144): `set_cuts` throws it, for either cut form, with `code` (`R1CErrc::InvalidCut` or `TooManyCounters`), `cut` and `vertex`. It derives from `std::invalid_argument`, so existing handlers keep catching it.
- **`bgspprc-solve --help`** prints the usage on stdout and exits 0; without a path the CLI prints the same usage on stderr and exits 1, as before.
- **`compute_means.py summary` and `--check`**: the README's results table, and a check, run by ctest, that the README and the docs' results page show the tables the committed CSVs give. A benchmark smoke runs two committed spprclib instances through `run_benchmarks.sh` in ctest. The summary gives the PathWyse ratio's 95% paired-bootstrap CI and bgspprc's faster / tied / slower instance counts, and bolds the better solver's sgm and solved count in each row (#191). The pull labelling and modes tables bold the best sgm, mean and solved count per ng, and per set and ng (#198). The README's ranges against PathWyse and pull labelling (between inline marks) and the results page's coverage lines (a block mark) are written by the script too, and `--check` covers them; and `--write` rewrites every marked table and claim after a rerun (#195).
- **The CLI says when a label cap made the result inexact** (#174): `bgspprc-solve` prints a warning naming the instance file on stderr after a solve the cap cut. The stdout format, the CSV columns and the exit status are unchanged. `--max-scc-labels N` sets the cap (`Options::max_scc_labels`, still 500000 by default).
- **Shared join bound, opt-in** (#210): `Options::shared_join_bound` (`BucketGraph` and `Solver`; CLI `--shared-join-bound`) has the bidirectional join's arc chunks prune by one shared `max_paths` bound, the least of their K-th cheapest joins, rather than each by its own. Off by default: the best cost and the path count are the same, but which of equal-cost paths come back may vary from run to run. It needs `max_paths` > 0 and two or more threads, and does nothing in enumeration.
- **A fixed bidir midpoint** (#209): `Options::mid_frac` (`BucketGraph` and `Solver`) and `bgspprc-solve --mid-frac F` fix the midpoint at fraction F in (0, 1) of the first main resource's range for every solve. 0.5 is the default (#224, under Breaking changes); 0 keeps the old midpoint, which starts in the middle and moves between exact solves. Symmetric mode takes only 0 and 0.5, both the middle, and the CLI refuses a nonzero `--mid-frac` with `--mono`.
- **Acyclic steps, opt-in** (#221): `Options::acyclic_steps` (`BucketGraph` and `Solver`; CLI `--acyclic-steps`) sets main resource 0's step a hair under the least consumption of an arc off the source and sink (`BucketGraph::acyclic_step()`), so the bucket graph has no cyclic SCC and labelling sweeps each bucket once. The CLI takes a second step (`--steps 0,S2`) or the ξ rule's. It needs `bucket_steps[0]` left at 0 and no symmetric mode, and throws `std::invalid_argument` for an arc off the source and sink that consumes nothing. New counters `scc_passes`, `dominated_after_extension` and `n_cyclic_sccs` (per direction, on both classes; CLI `--stats`) show the passes labelling made and the labels dominated after their extension.
- **Eager dominance, opt-in** (#222): `Options::eager_dominance` (`BucketGraph` and `Solver`; CLI `--eager-dominance`) checks a new label at insertion against every bucket of its vertex that may hold a dominator, not only its own, and takes the labels it dominates out of the buckets on the far side. Labels past the bidirectional midpoint, which skipped the check before extension, then reach the join filtered; the check before extension is skipped. Off by default: the optimal costs are the same, the label and dominance counts change. No effect in enumeration or `Stage::Heuristic1`.
- **Eager dominance's default follows the grid** (#226): `Options::eager_dominance` is a `std::optional<bool>`, and left unset it is off with one main resource and `kEagerDominanceOn2d` with two, still off, so nothing changes yet; a value set always wins. `eager_dominance()` (`BucketGraph` and `Solver`) gives the setting in force, which Heuristic1 and Enumerate still skip, and the CLI's `--no-eager-dominance` turns it off (the last of the two flags wins). Designated initializers such as `.eager_dominance = true` compile as before; code reading the option as a `bool` must take `eager_dominance()` or the optional's value.
- **Release dominated labels** (#231, on by default since #242): `Options::release_dominated` (`BucketGraph` and `Solver`; CLI `--release-dominated`) gives a label that dominance takes out of its bucket before it was extended back to the label pool, where the next label of that bucket reuses its slot. Such a label is no label's parent. The paths, costs and label counts are the same, and only the pool's footprint changes, unless the memory cap (`max_label_bytes`, #230) cuts the solve, which then may get further with it. `label_slots()` (`BucketGraph` and `Solver`; CLI `--stats`: `n_label_slots`) gives the slots the pools carved in the last solve, and `BucketLabelPool::slots()` one pool's: each bucket's arena reuses only its own slots, so this is the sum of the arenas' peaks, an upper bound on the labels held at once. `--csv` has it as its last column.
- **Shrink label columns, opt-in** (#234): `Options::shrink_label_columns` (`BucketGraph` and `Solver`; CLI `--shrink-label-columns`) has compaction give back a bucket's label column room when a column holds less than half its capacity of at least `kShrinkColumnFloor` (8) entries, so a bucket that once held many labels does not keep that room. Off by default: the paths, costs and label counts are the same; each vector of a trimmed column is reallocated at every compaction that trims it, in every solve, and grows again in the next solve, by doubling, so a later solve may end with a little more room than without it. `label_column_bytes()` (`BucketGraph` and `Solver`; CLI `--stats`) gives the bytes the columns hold, by capacity.
- **Release dominated parents, opt-in** (#240): `Options::release_parents` (`BucketGraph` and `Solver`; CLI `--release-parents`), with `release_dominated`, also gives back a dominated label that was extended, once none of its children is left in a bucket: each label counts its children, and freeing one may free its parent in turn. The same paths, costs and label counts, fewer label slots, unless the memory cap (`max_label_bytes`) cuts the solve, which then may get further with it. Nothing changes in enumeration or without `release_dominated`, and it is off by default. `labels_released()` (`BucketGraph` and `Solver`) and `BucketLabelPool::released()` count the labels given back in the last solve.

### Breaking changes

- **`Label`'s flags are 1-bit fields** (#240): `extended`, `dominated`, `at_start` and the new `dropped`, which leaves room for `release_parents`' child count in the label's 16-byte header, so an ng or single-standard label is still 64 bytes. They read and assign as before, but code that takes one's address, binds a `bool&` to it or uses it as a member pointer (`&Label<P>::dominated`, a ranges projection) no longer compiles.
- **`R1CData::set_cuts` refuses malformed cuts** (#142): it throws `std::invalid_argument` on a multiplier that is not k/d with d ≤ 8, a base-set vertex or memory arc out of range, or a NaN multiplier or dual, and when the fields need more bits than the words hold; it keeps the previous cuts. Before, an out-of-range vertex or memory arc was skipped and a NaN dual priced as β = 0, without error.
- **A vertex listed twice in an `R1Cut` counts twice** (#142): its multipliers add up. Before, a 3/2 cut counted it once.
- **The CLI refuses malformed `.sppcc`, `.vrp` and `.graph` data** (#176): a field that is missing, extra or not a finite number within double's range, an id out of range or given twice, a section that is missing or incomplete, or a `.graph` whose records are not as many as its `p` line says. Before, such data could be skipped, solved wrongly or crash the run. The multi-capacity (`MULTICAP`) variants of `.sppcc` and `.vrp`, which are not supported, are refused too. A file's error, also one of the file system, is reported on stderr and no longer ends the run, and neither does `--ng-metric distance` on a `.graph`.
- **The CLI refuses a `.sppg` whose `p` line declares counts its lines do not bear out** (#179), with memory that follows the lines read. Vertices that `w` lines and arc ends cannot account for may have up to 2^20 windows between them (vertices × resources), plus one per `l` line. `--write-sppg` writes every `w` line where leaving the unbounded ones out would get the file refused. Before, a file of a few bytes could take all the machine's memory.
- **A `.graph` without ng sets and with k = 0 is solved with sets of size 8** (#176), as was meant. Before, nothing was restricted; `--ng 0` still does that.
- **`--auto-steps` overrides `--steps` on `.graph`** too, where it did nothing, and a `--steps` with both steps negative is there the same as giving none, as `0,0` was (#176).
- **`--write-ng` writes at most 31 entries per set** (#176), the sets a solve keeps, rather than all K.
- **New defaults in the library, which the CLI takes** (#219, #220, #224): `Options::xi` is 100 (was 25), `Options::mid_frac` 0.5 (was 0, the moving middle), and the bidirectional search stops backward labels at the midpoint by a symmetric rule, with no option to turn it off: a forward label's first main resource at a vertex counts the arc into it and a backward label's does not, so at one midpoint the backward search extended suffixes one arc (one customer's demand) further. A backward label at v now stops once its resource, less the least consumption of an arc into v, is below the midpoint; where a labelled arc consumes a negative amount it stops at the midpoint itself, as before. Every path is still joined once. `bgspprc-solve` passes `--xi`, `--steps` and `--mid-frac` only when given, so `.sppcc`, `.vrp` and `.sppg` take ξ = 100 (`.sppcc` and `.vrp` took steps 10,1), `.graph` keeps its per-vertex steps, and every type takes the midpoint 0.5. On #205's 11 instances (mini, #224) the new defaults take the geometric-mean solve time to 0.28× of the old library defaults at ng = 24 and 1.38× at ng = 8; xi 100 with a midpoint of 0.55 and the old rule gives 0.37× and 1.52×. Costs are unchanged; among equal-cost optima another path may be returned. `--xi 25 --mid-frac 0` (library: `.xi = 25, .mid_frac = 0`) and `--steps 10,1 --mid-frac 0` give the old steps and midpoints back, under the new stopping rule; `--mono` takes `--mid-frac 0`. A step given as `nan` counts as none, as 0 does. Symmetric mode refuses a `mid_frac` but 0 and 0.5.
- **`NgPathData::ArcInfo` holds two `ArcRemap`s** (#216), `fw` and `bw`, each a check mask (0 for no check) and a from-bit → to-bit table under a mask of the bits that survive the arc. It replaces `fw_check_bit`, `fw_shift_pairs` and `fw_n_pairs` and their `bw_` forms, so code reading those fields, also through an `NgPathResource`, no longer compiles; the resource methods of `NgPathView` and `NgPathResource` are unchanged. A neighbor list that repeats an entry so often that the old list ran past 32 pairs no longer loses the remap of its vertex's own bit.
- **`Bucket` no longer has `c_best` and `bw_c_best`** (#218): `BucketGraph::c_best(i)` and `bw_c_best(i)` read them by bucket index, where code read `buckets()[i].c_best`.
- **`Bucket` no longer holds its arcs** (#237): `BucketGraph::bucket_arcs(i, dir)` and `jump_arcs(i, dir)` give them as a `std::span` of const arcs, where code read `bucket(i).bucket_arcs`, `bw_bucket_arcs`, `jump_arcs` and `bw_jump_arcs`. The arcs live in one array per kind and direction, so `Bucket` is 40 B, down from 136, with no heap block per bucket; arcs and their order are unchanged.

### Performance

- **Dominated labels are released by default** (#242): `Options::release_dominated` (#231, under Added) is on in `BucketGraph`, `Solver` and the CLI, after #231's ablation: time unchanged (SGM 0.996-0.999), peak RSS geo mean 0.994 on ng 8, 0.914 on ng 24 and 0.924 on 2D, label slots down 35-49%. Paths, costs and label counts are unchanged, unless the memory cap (`max_label_bytes`, #230) cuts the solve, which then may get further. `release_dominated = false`, or the CLI's new `--no-release-dominated` (the last of the two flags wins), turns it off.
- **The ng remap visits only the state's set bits** (#216), through the arc's bit table, where it tested every pair with a branch that mispredicted. States are unchanged, but for the repeated-entry lists under Breaking changes. Its share of a profile at `--xi 100 --ng 24` fell from 11-18% to 4.5-8%.
- **An insertion takes the labels it dominates out of the bucket** (#215) in the pass that opens its slot, where they stayed until the SCC's end, and finds them through SIMD q and ng filters before it reads a label. The q1 SoA is no longer kept with one main resource. On B-n67-k10-26 at ng 24 the dominated entries in the scans' range fell from 23% to 0.9% (`--xi 25`) and from 19% to none (`--xi 100`), and the insert path's profile share from 18% to 13% and from 10% to 9%. Results are unchanged; `n_dominance_checks` is lower, since the insertion and the scalar tail of the scan now skip the labels the q filter rules out.
- **An SCC is passed over again only when a pass put a label back into it** (#221), where an SCC whose pass inserted a label anywhere took one more pass, which found nothing to do when the labels had all left the SCC. Results are unchanged.
- **The check of a label against its vertex's other buckets uses the SIMD scan** (#218) of its own bucket, where it ran a scalar loop that prefetched every label before the ng test, and reads each bucket's c_best skip from one array by bucket index. Results are unchanged, and so is `n_dominance_checks` with one main resource; with two it can be lower, since the scan's q filter skips labels that could not dominate.

### Fixed

- **`StdThreadExecutor` no longer hangs when a worker thread cannot start** (#181): its pool goes on with the workers that did start, possibly none, where everything runs on the calling thread and `n_threads()` is 1. Before, the failure destroyed the pool under the workers already waiting on it. A dispatch whose task queue cannot grow (`std::bad_alloc`) now takes back the tasks it had queued.
- **Elimination or label memory running out no longer gives wrong solves or a crash** (#186): when `eliminate_arcs()`, `eliminate_arcs_label_based()` or `reset_elimination()` throws, `exact_complete()` and `bounds_cover_gap()` are false, and the next solve first drops all elimination and fixing. Before, arcs could stay eliminated without their jump arcs, and the next solve miss paths while claiming to be exact. A label block that cannot be allocated throws `std::bad_alloc`; before, a build with `NDEBUG` used the null block.
- **A build, bucket fixing or label-based elimination that runs out of memory no longer leaves wrong counts or claims** (#190): `fix_buckets()` whose executor throws counts the buckets it fixed in `n_fixed_buckets()`, so Enumerate still warns of them; `is_bucket_fixed()` and `non_fixed_arc_count()` read within the grid after a `build()` that threw; `Solver::build()` and `adapt_bucket_steps()` that throw anything but a refusal leave `exact_complete()` false; `solve()` without a whole first `build()` builds first, where it ran on no grid; and label-based elimination sizes its scratch in `size_t`, where an `int` could wrap and size it short.
- **A negative self-loop no longer leaves completion bounds too high** (#244): an arc i → i that consumes less than the bucket step makes a bucket with an edge to itself, and its completion bound got a single relaxation pass, so it counted at most one lap of a negative loop. Enumerate's completion prune, `fix_buckets()` and `eliminate_arcs()` could then cut paths below the cutoff that lap it more often. Such a bucket is now relaxed like any cycle, with the lap bound of #121, or `NEG_INF` where no main resource limits the laps.
- **A negative cycle gaining under 1e-9 a lap no longer leaves completion bounds too high** (#245): the relaxation counted only gains over `EPS`, so such a cycle never showed and kept the bound of no laps, while a path lapping it thousands of times costs far less. Enumerate's completion prune and `eliminate_arcs()` could then cut paths below the cutoff. A gain now counts once it is over the rounding a lap can make (2 |SCC| machine epsilons of the values involved, at most 1e-9), so a cycle whose arc costs cancel is not taken for a negative one, and a cycle gaining less than that a lap is still taken for none. Dominance still takes such gains for none, so an exact solve can miss these paths (#247).
- **The CLI reports a read error when built with libc++ too** (#182; macOS): it reads its files with stdio. Before, an error part-way looked like the end of the file there, and an instance missing its last lines could be solved.

### Documentation

- The README follows the standard of the spoorendonk repositories: problem, method, results, usage, citing. The library guide moved to the docs site's C++ reference, the CLI reference to `--help` and its options page, the benchmark results to its results page, and the method, with its math, pseudocode, features and references, to its method page, whose pseudocode is typeset with MathJax, from scripts the site serves itself. The site's pages are for users: the development notes and instance grammars moved to `dev/`. Off a release tag the site's version reads `v0.2.0+ (<commit>)`. `--help` states more of the defaults. The README has an italic subtitle and no logo above its title, and its Usage is a build, a tested solve and a line of links: the FetchContent snippet and the C++ example moved to the C++ reference, whose `GIT_TAG` a `version_sync` test keeps equal to the project version. The quick reference lists every command, the options page the instance formats. The site's bash blocks mark command names and options.
- The PathWyse in the results is named by its release tag, 0.2.0 (commit `d53c01b`), where it was called 1.0 (#189). `run_pathwyse.sh --pathwyse 0.2.0` runs it; `--pathwyse 1.0` still does, with a deprecation note on stderr.

### Tooling

- **A Ninja job pool for the heaviest compiles** (#225): `tests/test_stress.cpp` and `cli/main.cpp`, which take 1.4-2.2 GB each at -O2, compile at most `BGSPPRC_HEAVY_COMPILE_JOBS` at a time (by default one per 6 GiB of the host's memory), so a `-j` build does not run them all at once.

## 0.2.0 (2026-11-11)

bucket-graph-spprc 0.2.0 carries the shared pricer contract (flowty/flowty#58) and a round of correctness fixes since 0.1.0.

### Known issues in 0.2.0

The documentation on the site and on `main` describes the code after 0.2.0; the README at the [v0.2.0 tag](https://github.com/spoorendonk/bucket-graph-spprc/tree/v0.2.0) describes the release. Fixed after it:

- `update_arc_costs()` does not drop the last solve as proof: call `solve()` after it before eliminating arcs or fixing buckets.
- A solve prices at the base costs once the bucket arcs are rebuilt (#175): call `update_arc_costs()` again after `build()`, `adapt_bucket_steps()` and `reset_elimination()`. A `solve()` that changed `xi()` rebuilt the grid by itself: call `update_arc_costs()` and solve again, until a `solve()` leaves `xi()` unchanged, before using its paths or `exact_complete()`, eliminating arcs, fixing buckets or enumerating.
- A grid too large to index is not refused.
- The rank-1 cut API of the Unreleased section (denominators past 2, vertex memory, the per-vertex layout, `fit`, `R1CError`) is missing.

### Breaking changes

- **Default bucket steps come from ξ** (BG2021 §6.3, #106): a step left at 0 is range/ξ^(1/n_main), ξ = 25 by default. Explicit steps are kept.
  - The new `xi` field follows `bucket_steps` in `BucketGraph::Options` and `Solver::Options`, so every later member moves. Positional aggregate initialisation from 0.1.0 still compiles but fills the wrong fields: use designated initialisers.
  - `BucketGraph::halve_bucket_steps()` is gone. `double_xi()` replaces it, and it divides 2D steps by √2, not 2.
- **One s-t path, outside symmetric mode**: a path ends at its first arrival at the sink and leaves the source once (#124, #125). `source == sink` is the empty path there (#110). Symmetric mode needs `source == sink`, and the constructor throws otherwise (#126). Its depot tours are single (#123).
- **A view the grid cannot read is refused** (#119). `BucketGraph` throws `std::invalid_argument` in three cases:
  - the view has no main resource;
  - `n_resources` is smaller than the number of main resources;
  - `arc_resource`, `vertex_lb` or `vertex_ub` is null.

  A view's non-main resources are enforced by `SideResources`.
- **The rank-1 cut sign is corrected**: R1C domination, extension and concatenation now charge a non-negative penalty, and `precompute_betas` clamps β ≥ 0. Pricing with active rank-1 cuts gives different results from 0.1.0.
- **`Stage::Fixing` is removed** from the `Stage` enum. It was unused, but the stages after it are renumbered: `Exact` goes from 3 to 2 and `Enumerate` from 4 to 3. A stage stored or sent as an integer must be mapped again.
- **The `.graph` reader throws on malformed lines** where it used to skip them, and it keeps `:` in names (#127).
- **`parallel_sort` is no longer reachable from `executor.h` alone**: include `parallel_sort.h`. `ThreadPool` and `ThreadPoolExecutor` are new names in the `bgspprc` namespace.
- The CLI, tests and examples need `<print>` (libstdc++ ≥ 14, libc++ ≥ 17), and configure checks for it (#131). The header-only library does not.

### Pricer contract (flowty/flowty#58)

- `executor.h`: the `Executor` concept, `SequentialExecutor`, and `ThreadPoolExecutor` over a caller-owned `ThreadPool`.
- `AdjacencyView` / `CsrAdjacency`. `BucketGraph` and `Solver` can borrow a caller's CSR (#133).
- Borrowing split: `NgPathData`/`R1CData` own the tables, and the 8-byte `NgPathView`/`R1CView` borrow them.
- The README shows how to share one pool, one adjacency and one set of ng/R1C data across solvers (#138).
- A nested dispatch fans out on `StdThreadExecutor` but runs inline on `ThreadPoolExecutor`, so parallel bidir's compaction there uses at most 2 threads (#136). A test now runs a `Solver` on a `ThreadPoolExecutor` through elimination, fixing and enumeration (#135).
- The contract headers carry the shared reference comments, which read correctly in every copy (#137). `ProblemView`'s stale adjacency comment now points at the `AdjacencyView` constructor arguments (#134).

### Features

- `cost_of(arcs)` reprices a walk by the same extension that labelling uses (#105).
- `label_cap_hit()` reports when an SCC label cap cut the solve (#96).
- CLI: reads and writes `.sppg` instance files (#107).

### Correctness

- Main resources are compared exactly in dominance (#114).
- Completion bounds stay lower bounds through jump arcs and negative cycles. A negative cycle is bounded by its laps, not by `NEG_INF` (#115, #121).
- Elimination and fixing stay safe at a gap above the solve's θ (#116). Truncated solves are reported and skipped (#115).
- Bidirectional fixes:
  - A path whose first arc crosses the midpoint is found (#108), and the mono-optimal path is found at the default θ (#112).
  - Each path is returned once (#109).
  - Enumerate buckets are sorted for the join (#117).
  - Elimination stays sound when the midpoint moves (#104), and label-based elimination decides only arcs that cross the midpoint (#111).
- Warm-started solves return paths that start at the source (#113).
- `StdThreadExecutor` no longer starts a chunk past the end of a short range, and a waiting thread runs queued tasks (#99).
- Fixing and elimination no longer read out of range after a solve with an infeasible source or sink (#118).

### Performance

- Jump arcs are built per arc in linear time (#128).
- Completion Bellman-Ford stops at a negative cycle (#129).
- `dominates()` inlines again (#130).

### Tooling

- Local CI is the gate: clang-format and clang-tidy 22.1.8 as ctest lint tests, with pre-push running the build and test fences. There are no GitHub Actions.
- ruff, mypy `--strict` and shellcheck run as lint tests too, at versions pinned in `requirements-dev.txt` (#140). Configure holds clang-format and clang-tidy to the full 22.1.8 pin, as the hooks do (#139).

Full list: https://github.com/spoorendonk/bucket-graph-spprc/compare/v0.1.0...v0.2.0

## 0.1.0 (2026-06-23)

First release, archived on Zenodo (10.5281/zenodo.20819209).
