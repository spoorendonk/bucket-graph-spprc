<!-- wcp: CLAUDE.md base=e6cb8efde227 type=cpp -->
<!-- wcp-declined: 996da8f2cf7d Communication Style -->
<!-- wcp-declined: 0c56c7b46579 Code Navigation -->
<!-- wcp-declined: aa64ca55c171 Development Workflow -->
<!-- wcp-declined: b95d9e68df99 Git Workflow -->
<!-- wcp-declined: 058a3f5e0313 Issue Tracking -->
<!-- wcp-declined: 2b4541d688e6 Commit Messages -->
<!-- wcp-declined: a6e5ec6d33d8 CLAUDE.md Discipline -->
<!-- wcp-declined: 6e3ad83d1cb5 Complexity -->
<!-- wcp-declined: 1a2483f6e234 Plan Adherence -->
<!-- wcp-declined: e1a2b49b4c80 Reference Correctness -->
<!-- wcp-declined: 027569c8a6fc Common Mistakes -->
<!-- wcp-declined: e9feadcddcb5 Testing (GoogleTest) -->
<!-- wcp-declined: 913ba5bd4d6f LSP -->
<!-- wcp-declined: 52f74794c76e Git Workflow -->
<!-- wcp-declined: 40f7d86bc594 Issue Tracking -->
## Quick reference

From a fresh clone (GCC 14+ or Clang 18+, CMake 3.25+; details under Build & Test):

```bash
uv venv && uv pip install -r requirements-dev.txt     # lint tools and pytest, into .venv
uv pip install --group docs                           # Sphinx; the site also needs doxygen on PATH
cmake -B build -G Ninja && cmake --build build -j"$(nproc)"
ctest --test-dir build --output-on-failure -j"$(nproc)"   # the gate's tests; -LE lint skips lint
./build/bgspprc-solve --ng 8 tests/fixtures/spprclib/B-n45-k6-54.sppcc   # cost=-135225.000 paths=1
./build/bgspprc-solve --help                          # every option; docs/options.md shows it
.venv/bin/python -m sphinx -W -E -q -b html docs build/docs/html        # the docs site
ctest --test-dir build -R 'benchmark_smoke|results_tables'              # benchmark smoke, tables
python3 benchmarks/compute_means.py pathwyse11-summary  # the README's results table
```

Results live in `benchmarks/bgspprc.csv`, `pathwyse.csv`,
`pull_algo_runtimes.csv` and `pathwyse-1.1.0/` (the PathWyse table since
#156); the README and `docs/results.md` show them, and
`benchmarks/README.md` has the full runs, which take hours. `docs/` holds
only user-facing pages; tests, macOS, the docs build and the instance
grammars are in `dev/`.

# Project: bucket-graph-spprc

Header-only C++23 template library implementing the bucket graph labeling algorithm for SPPRC (Shortest Path Problem with Resource Constraints) and vehicle routing variants. Based on Sadykov/Uchoa/Pessoa 2021, with extensions from Meta-Solver 2026.

## Build & Test

Needs a C++23 compiler: GCC >= 14 or Clang >= 18. If the default `g++` is older
than that, CMake picks up an installed `g++-15`/`g++-14` automatically — stock
Ubuntu 24.04 defaults to GCC 13 but packages 14, and the commands below are run
verbatim by `pre-push`, so they have to work there unattended. Setting `CXX` or
passing `-DCMAKE_CXX_COMPILER=` always overrides. Anything still too old fails
with an explicit message rather than a wall of template errors. The CLI, tests
and examples also need `<print>` (libstdc++ >= 14, libc++ >= 17), which
configure checks for when it builds any of them: Clang 18 on a libstdc++ 13
passes the compiler check and fails this one.

On macOS the Xcode Command Line Tools' Apple clang does (Apple clang 21 and
its libc++ are tested). Apple numbers its clang on its own scale, so configure
checks `AppleClang` apart: Apple clang 16 is LLVM 17 and refused, 17 (Xcode
16.3 on) is LLVM 19 and the minimum; its libc++ is left to the `<print>`
check. The rest comes from `brew install cmake ninja uv`. macOS has no `nproc`,
so the fences fall back on the first number of `OMP_NUM_THREADS` when it is a
positive integer (pre-push and `wcp build` put their jobs cap there for GNU
`nproc` to read), and else on `getconf _NPROCESSORS_ONLN`. libc++
has no `<experimental/simd>`, so Apple clang builds only the scalar paths (see
Testing).

```clean
rm -rf build
```

```build
cmake -B build $(command -v ninja >/dev/null && echo -G Ninja) && cmake --build build -j"$(nproc 2>/dev/null || echo "${OMP_NUM_THREADS:-}" | cut -d, -f1 | grep -x '[1-9][0-9]*' || getconf _NPROCESSORS_ONLN)"
```

```test
ctest --test-dir build --output-on-failure -j"$(nproc 2>/dev/null || echo "${OMP_NUM_THREADS:-}" | cut -d, -f1 | grep -x '[1-9][0-9]*' || getconf _NPROCESSORS_ONLN)"
```

The three fenced blocks above are not just documentation — `.githooks/pre-push`
extracts and runs them verbatim, in a fresh worktree of the pushed commit.
Without a `build` fence the push runs **no local CI at all, silently**, so do
not rename or drop one. Keep them runnable.

pre-push counts these Markdown paths (one regex a line) as code, since
`docs_build` builds the site from them:

```ci-code
^README\.md$
^docs/
```

Other useful commands:

```bash
# Run a specific test by name (Catch2)
./build/test_runner "Bucket construction"

# Run tests matching a pattern
./build/test_runner "*NgPath*"

# List all test cases
./build/test_runner --list-tests

# Fetch benchmark instances (once)
benchmarks/fetch_instances.sh

# Run benchmarks
benchmarks/run_benchmarks.sh
```

Options `BGSPPRC_BUILD_CLI` and `BGSPPRC_BUILD_TESTS` default ON at top-level, OFF as submodule.

A version bump changes `project(VERSION)`, `CITATION.cff`'s `version`, the
FetchContent `GIT_TAG` in `docs/cpp.md` and the README software BibTeX's
`version` together: the `version_sync` test (`cmake/check_versions.cmake`)
fails otherwise.

## Architecture

### Core Types (include/bgspprc/)

- **`Solver<Pack, Exec>`** (`solver.h`) — Top-level entry point. Wraps `BucketGraph` with multi-stage control: one stage per `solve()`, Heuristic1 → Heuristic2 → Exact across calls, Enumerate only on request. Borrows the `ProblemView` (a reference: it must outlive the solver); owns `Pack` and options (bucket_steps, bidirectional, theta; `set_theta` moves the cutoff per solve, #228). `Exec` defaults to `SequentialExecutor`.
- **`BucketGraph<Pack, Exec>`** (`bucket_graph.h`) — Core labeling engine. Manages the bucket grid, label pools, SCC topology, c_best/completion bounds, bucket fixing, and arc elimination. Runs mono or bidirectional labeling. `Exec` controls parallel dispatch (see `executor.h`). `cost_of(arcs)` reprices a given walk by the same forward extension as `extend_label` (no grid, no elimination); keep the two in step — the `cost_of` tests in `test_stress.cpp` compare them on every returned path.
- **`Label<Pack>`** (`label.h`) — Per-label state: vertex, bucket, cost, main resource values (q[0], q[1]), parent chain, and a compile-time tuple of all resource states. Its member order leaves no padding, so an ng or single-standard label is 64 B, one cache line (#217, held by a test): keep it so when adding a member. `BucketLabelPool` provides cache-line-aligned per-bucket arena allocation: blocks of 8, 16, 32, then 64 labels (`grow_label_blocks`, #235, on by default since #250; off, every block holds 64), carved from pool-owned slabs (16 KB doubling to 256 KB); `bytes()` is a running total of the blocks opened (not the current slab's rest), which the memory cap reads.
- **`Bucket`** (`bucket.h`) — Grid cell: vertex, SCC, resource interval [lb,ub) (40 B). c_best is `BucketGraph`'s, by bucket index (`c_best_`, `bw_c_best_`; #218), so a vertex's buckets' bounds are contiguous. So are its bucket and jump arcs (#237): one `detail::ArcTable` per kind and direction, a bucket's arcs a range of one array (begin offset and live count), read through `BucketGraph::bucket_arcs(bi, dir)`/`jump_arcs(bi, dir)`. A build counts, lays out, then fills, in the order one vector per bucket had (jump arcs through a per-vertex buffer in push order); elimination lowers a count. The backward tables have no buckets outside bidir. A `BucketArc` (`arc.h`) is 16 B: `to_bucket`, `arc_id` and the reduced `cost` (#259; the only layout since #260, which dropped the 48 B one). Its head, base cost and main resource consumption come from the view through `arc_to_vertex(ba, dir)`, `arc_real_cost`, `arc_resource(ba, r)` and `arc_resources`. `JumpArc` keeps every field inline.
- **`ProblemView`** (`problem_view.h`) — Non-owning view of problem data (vertices, arcs, costs, resource bounds). Caller retains ownership.
- **`AdjacencyView`** / **`CsrAdjacency`** (`problem_view.h`) — Non-owning CSR topology and its owning builder, from the shared pricer contract (flowty/flowty#58). `Adjacency` (`vector<vector<int>>`) is bgspprc's own and stays as is, but the engine no longer uses it. `BucketGraph` and `Solver` take an optional borrowed `AdjacencyView` after the `ProblemView` (#133): with one they build no CSR and the caller keeps it alive; without one `BucketGraph` builds and owns a `CsrAdjacency`. Both paths read through `detail::EngineAdjacency::view()`, and a borrowed CSR may list a vertex's arcs in any order.
- **Executors** — `executor.h` is the shared contract text (flowty/flowty#58), kept byte-identical to the reference modulo namespace: the `Executor` concept, `SequentialExecutor`, and `ThreadPoolExecutor`, an 8-byte handle over a caller-owned `ThreadPool`. Don't edit it alone; change the reference and every copy. `StdThreadExecutor` (`executor_thread.h`) uses a process-wide pool, of as many workers as could start, possibly none (#181). A nested dispatch (parallel bidir's `compact_labels` inside `parallel_invoke`) fans out on `StdThreadExecutor` but runs inline on `ThreadPoolExecutor`, so there compaction uses at most 2 threads (#136; docs/cpp.md "Executors"). `parallel_sort` lives in `parallel_sort.h`.

### Resource System

Resources are defined by the `Resource` concept (`resource.h`) with 7 functions: `symmetric`, `init_state`, `extend_along_arc`, `extend_to_vertex`, `domination_cost`, `concatenation_cost`, `min_domination_cost`. `ResourcePack<Rs...>` bundles resources at compile time and dispatches all operations via index_sequence.

Built-in resources:
- **`StandardResource`** (`resources/standard.h`) — Single double state (time windows, capacity).
- **`NgPathResource`** (`resources/ng_path.h`) — uint32_t state, local k+1 bit remapping with destination marking per Meta-Solver §4.2.2.
- **`NgSetResource<W>`** (`resources/ng_set.h`, #223) — the same memories as a global bit set over vertex ids in `W` 64-bit words; refuses views of more than 64·W vertices. The engine's ng key column (`detail::NgColumn`, `NgKeyTraits`) holds `uint32_t` or `std::array<uint64_t, W>`, one SoA vector per word. The CLI picks it with `-DBGSPPRC_NG_WORDS=W` (default 0, the local remap); `bgspprc-solve-ng2` and `cli_integration_ng2` keep that build tested, and `cli_ng_fallback` its fallback past 64·W vertices; such a build's banner names its words. There `--ng K` keeps up to K entries a set, not 31 (`ng_set_entries`, #310; `compute_ng_neighbors`' `max_entries`).
- **`R1CResource`** (`r1c.h`) — rank-1 cuts k/d, d ∈ [2, 8] (#142): each cut's sum mod d is a ⌈log2 d⌉-bit field packed into `Words` 64-bit words; `set_cuts` takes `R1Cut` (arc memory) or `R1VertexCut` (vertex memory), refusals throw `R1CError` (#144). Global layout from `set_cuts(cuts, n_vertices, n_arcs)`, per-vertex from the `ProblemView` overloads (#146, #150), so read a state's bits only through `field(cut, vertex)`; `fit(cuts, view)` (#147) packs without throwing for room. The CLI uses it only with `-DBGSPPRC_R1C_WORDS="1;2"` (default empty, #281), the widths to build, for VRPSolver's pricing `.json` (`cli/pricing_io.h`, [dev/formats.md](dev/formats.md#json)); `bgspprc-solve-r1c` and `cli_pricing` keep that build tested. Field layout, packing and `fit`: [dev/development.md](dev/development.md#rank-1-cut-layout).
- **Borrowing split**: `NgPathData`/`R1CData` own the derived tables; `NgPathView`/`R1CView` are 8-byte resources borrowing them, so a caller can build the data once and share it across solvers. `NgPathResource`/`R1CResource` derive from the data and forward to `view()`. BucketGraph finds ng by duck-typing `compress_state`, so the view keeps it. The R1C views keep the `is_r1c_resource` tag, which the engine no longer reads (its R1C pre-filter only repeated the cost check, since R1C's `min_domination_cost()` is 0) but flowty's `has_r1c` does.
- **`SideResources`** (`resources/side.h`) — a `ProblemView`'s resources past its main ones, enforced from the view as standard resources (up to `kMaxSideResources`). The grid never reads them: a view's non-main resources are enforced only by the pack. `BucketGraph`'s constructor throws `std::invalid_argument` for a view without a main resource (#119).
- **`CumulativeCostResource`** (`resources/cumulative_cost.h`) — struct{S, T_or_W} for CCVRP.
- **`PickupDeliveryResource`** (`resources/pickup_delivery.h`) — struct{P, D} for PDVRP.

### Key Algorithms

- **Bucket arcs / Jump arcs**: Bucket arcs connect buckets across vertices; jump arcs connect same-vertex buckets with resource boost.
- **c_best**: Min forward label cost at bucket, used for dominance pruning. `min_domination_cost()` handles resources with negative domination costs (R1C). The opt-in `scc_c_best` (#339) updates it and the vertex minimum after an SCC from that SCC's buckets alone (`propagate_scc_c_best`): it rests on `reset_c_best()` putting both back to `INF` before each solve, and on no bucket's bound changing outside its own SCC while a direction is labelled.
- **fw_completion / bw_completion**: Cost-to-go DP lower bounds computed in reverse topo order on bucket arc graph. Used for arc elimination and bucket fixing.
- **Completion prune** (`completion_prune`, #318, opt-in; always on in parallel bidir and Enumerate): `process_scc` drops a label whose cost + completion at its own bucket reaches θ. Exact solves only (`completion_prune_active()`). With the option and in Enumerate the bounds are computed before labelling and not again after it (parallel bidir still does both): `completion_bounds_pass` reads arcs, costs and self-loop refusals, nothing labelling makes; anything that makes it read labels must bring the later pass back. A bucket with an `INF` bound is never pruned, so a pruned label's victim there lives on and is extended: one search may create more labels; with a bucket arc filter a bidirectional or symmetric solve keeps only the filter's promise, since a join's other half may leave the forward lists the bounds read.
- **Arrival prune** (`arrival_prune`, #351, opt-in): in sequential bidir `has_compatible_opposite` bounds a fw label past the midpoint by `bw_c_best_` at the bucket where the join's scan would start (`arrival_bw_c_best`), not by the vertex's least. It rests on `bw_c_best_` being cumulative over the buckets above on both axes, as every `update_c_best` leaves it, and on the join's own pad: without `join_pad` it drops labels whose partner lies a rounding error under a bucket edge. Keep its bucket in step with `k_lo` in `collect_concat_candidates`.
- **Reach in ng dominance** (`ng_reachability`, #338, opt-in; Exact only): `detail::NgReachability` (`ng_reach.h`) holds, per vertex v, member w of N(v) and main resource, the value past which no path from v meets w's window (a least-path search, never the arc alone: consumptions need not satisfy the triangle inequality), widened by a margin over the join's `EPS`. `label_ng_bits()` adds those customers' bits to the visited ones, so the ng SoA columns and `dominates()` read visited or out of reach; `visited_ng_bits()` is the state's own key, and extension and the join read the state, never a column. The limits are kept between solves: `build()` drops them, and `prepare_ng_reachability()`, before each solve's first label, rebuilds them when the ng sets changed. An ng resource takes part through `for_each_ng_member`.
- **Path bounds** (`path_bounds.h`, #302): `path_bounds()` reads what elimination compares (`fw_prefix_bound`/`bw_suffix_bound`, and `least_arc_bounds`, which must stay in step with `arc_bound_exceeds`). `label_path_bounds(gap)` labels both directions with `label_limit_` at ±INF and `parallel_` set, so each has its own pool, half the memory cap and the completion prune, then joins every forward label, extended ones too, with the backward ones per arc (`least_join`: the join's tests, so change them together). Forward only lays the backward tables for it and drops them in `drop_backward()`: whatever a build adds per backward direction must be dropped there too. ng reach is off in it.
- **Bucket fixing** (BG2021 §4.2): A bucket b is fixed when all paths through it are non-improving. Mono: `c_best(b) + fw_completion(b) > θ`. Bidir: additionally requires `bw_c_best(b) + bw_completion(b) > θ` AND `c_best(b) + bw_c_best(b) > θ` (all three must hold). θ = UB − LB + min{0, z} per eq (16).
- **2D bucketing**: `n_main_resources=2` activates 2D grid with `nb[0]*nb[1]` buckets per vertex.
- **Bucket steps from ξ** (BG2021 §6.3): ξ = max buckets per vertex, default 100 (25 up to v0.2.0, #224). A step left at its default 0 is range_r/ξ^(1/n_main) rounded to 0.1 (1D: horizon/ξ; 2D: W/√ξ and horizon/√ξ). Explicit steps are kept.
- **Acyclic steps** (#221, opt-in `acyclic_steps`): step[0] = d_min less max(1e-9·d_min, 64 ulp-scale of the largest window bound), d_min the least resource-0 consumption of an arc off the source and sink (`acyclic_step()`), so every SCC is one bucket, passed once. Exactly d_min is cyclic: a vertex's last bucket is closed, so its largest load less d_min can stay in the last layer. `process_scc` repeats a pass only when a label lands back in its own SCC (`in_scc`).
- **Growing ng sets** (`dynamic_ng.h`, #310, opt-in; CLI `--dynamic-ng`): `solve_dynamic_ng` solves, adds v to N(u) for each u strictly inside each cycle v … v of the returned paths (`grow_ng_sets`), puts the sets in the pack's first owning ng resource (`growable_ng_t`, `set_ng_sets`: a new resource assigned through `resource<R>()`, then `resources_changed()`, which drops the proof and keeps the grid) and solves again, until the best path is elementary, or each of its cycles needs a full set (`kNgSetCapacity`: 31 for `NgPathResource`; one forbidden cycle refuses the path), or a round or time limit. Each round runs at the caller's stage. Elimination and fixing from an earlier round stay sound: larger sets only remove paths. The opt-in `elementary_cutoff` (#337) solves the rounds at θ just above the cheapest elementary path known (a Heuristic1 solve over filled sets, then the rounds' paths, cycles cut out) and returns that path when a round finds none cheaper; it needs `completion_prune` in a sequential solve, and puts the caller's θ back.
- **A+ ξ-doubling**: Auto-triggers on CG convergence (avg ratio > 500 AND arcs/vertex < 10000) — doubles ξ (`double_xi`: steps ÷2 in 1D, ÷√2 in 2D) and rebuilds.
- **Concatenation**: Across-arc only (Meta-Solver style). For arc (i,j): extend fw@i through arc, check concatenation_cost at j with bw@j. The extension runs once per fw label and arc, at the first bw label that passes the filters (#335); its cost stays out of the scan's break, since `min_dom_cost_` bounds it only together with the concatenation cost. Only fw labels never extended (past the midpoint, or left by a label cap) are joined, so each path is joined once; warm injection extends a label along its warm arc without marking it extended, so the join skips it across that arc (`warm_extended`, #266), by address, so a warm walk must have one label: the injection inserts every label it makes, saved or only a prefix, and `process_scc` does not extend a warm parent along its warm arc again (#275; on a multi-jump front it still takes the jump arcs, and `select_distinct` drops the repeats); arcs into the sink join with the bw start label only, and fw sink labels cover paths that never pass the midpoint before the sink. The opt-in `side_join_bound` (#336) skips a bw bucket whole when the pack refuses fw against the least restrictive of its labels' states (`relax_for_join`, concept `RelaxesForJoin`: `SideResources`, `StandardResource`): an INF there must mean INF for every label merged in, so keep that when changing either one's `concatenation_cost`, or in a resource derived from them. The opt-in `arrival_join_bound` (#349, symmetric mode only) tests fw once, before the bucket loop, against `c_best_` at `k_hi`, which bounds the loop's whole rectangle because `c_best_` is cumulative over the buckets below on both axes; it changes no path and no counter, so only a scan count shows it at work.
- **Cross join** (`cross_join`, #333, opt-in; symmetric `Stage::Exact` only, `cross_join_active()`): labelling makes no label for an arc that `crosses(label, a)`, and the join takes the label, extended or not, across it. An unextended label (past the midpoint within the pad, or left by a cap) still joins across every arc. Labelling and the join read `crossing_`, set per solve, never the option: `label_path_bounds()` is `Stage::Exact` too and must leave no arc out. Elimination and fixing do nothing after such a solve (`completion_ready_` stays false), and one refuses a graph with eliminated arcs, fixed buckets or a bucket arc filter.

### Tests (tests/)

| File | Coverage |
|------|----------|
| `test_resource.cpp` | All resource types: extend, domination, concatenation |
| `test_scc.cpp` | `detail::tarjan_scc` (`scc.h`): numbering vs. the old recursive Tarjan, partition, topo order, deep chain |
| `test_bucket_graph.cpp` | Bucket construction, arcs, labeling basics |
| `test_cross_join.cpp` | `cross_join` (#333): with dominance off, the tours without it and of a brute force, each joined once per orientation; rounding at the midpoint, caps, refusals |
| `test_grid_size.cpp` | Grid sizing checks (#161): axis, vertex and total counts, refusal, boundary mapping; its own file because the UBSan targets build it alone |
| `test_thread_start.cpp` | `StdThreadExecutor`'s pool when a thread cannot start or memory runs out (#181); its own executable because it replaces `pthread_create` and `operator new` |
| `test_small_instance.cpp` | End-to-end solver on 5-10 vertex instances |
| `test_stress.cpp` | Larger instances, 2D buckets, bidir, ng-paths, elimination, fixing, enumeration |
| `test_benchmarks.cpp` | Solver vs benchmark instances, checks optimal values |
| `test_dynamic_ng.cpp` | Growing ng sets (#310): cycle helpers, and `solve_dynamic_ng` against a brute-force elementary optimum on random digraphs, both ng resources, mono and bidir |
| `test_ng_reach.cpp` | Reach in ng dominance (#338): the limits worked out by hand, and solves with and without the option on random graphs without the triangle inequality, both ng resources, sets up to 69 |
| `test_path_bounds.cpp` | Path bounds (#302): `NgOracle` (`ng_oracle.h`), the exact DP over ng-paths of a small graph with whole-number loads, against a list of every walk; `path_bounds()` and `label_path_bounds()` against both, in every mode, with a gap, elimination, a filter, rank-1 cuts and a falling resource; its random graphs are `ng_graph.h`, shared with `test_ng_reach.cpp` |
| `test_instance_io.cpp` | CLI parser tests: `.sppcc`, `.vrp`, `.graph`, `.sppg` (read, write, errors) |
| `test_pricing_io.cpp` | `JsonReader`, the pricing `.json` reader's errors, and its problems with rank-1 cuts against a brute force (#281) |
| `test_fuzz.cpp` | Randomized instances and solve sequences against a brute-force oracle (#262); its own executable with a `main` (`--seeds A:B`, `--replay FILE`), ctest runs 300 seeds; see [dev/development.md](dev/development.md#randomized-harness) |

## C++

- Target C++23. Use modern features (`std::expected`, concepts, ranges, `constexpr`).
- Style: Google-based, enforced by `.clang-format` and `.clang-tidy`.
- Use `#pragma once` for include guards.
- Minimize includes in headers. Forward-declare where possible.

Naming, as enforced by `.clang-tidy`:

- `lower_case` functions, `CamelCase` classes and structs, `lower_case` namespaces.
- `lower_case` variables, with a trailing `_` on private members.
- Short capitals are allowed where they mirror the reference papers — `L`/`L0` for labels, `P`/`D` for pickup and delivery loads, `N`/`W`/`A` for set sizes and SIMD widths. Prefer the paper's symbol over a paraphrase; the point is that the code can be checked against the paper.
- Constants are deliberately not case-checked. `types.h` uses `UPPER_CASE` for the numeric limits (`INF`, `EPS`, `NEG_INF`) and internal tuning knobs use k-prefixed `CamelCase`. Follow whichever the surrounding file already uses.

## CMake

- `set(CMAKE_EXPORT_COMPILE_COMMANDS ON)` for clang-tidy — top-level only, so a consumer embedding us doesn't get its compile db clobbered.
- Use FetchContent for dependencies (Catch2 is fetched this way).
- The root `CMakeLists.txt` covers the library, CLI, tests and the docs figure's dump program (`docs/figures/bucket_graph.cpp`); `examples/` has its own. Sources under `cli/` and `tests/` are listed from the root file.

## Testing (Catch2 v3.7.1)

- Test files: `test_<module>.cpp` in `tests/`.
- Name test cases descriptively: `TEST_CASE("solver returns optimal for feasible input")`. Catch2 refuses two test cases of one name in an executable.
- A test executable links `Catch2::Catch2WithMain` and is registered with `bgspprc_discover_tests(<target> <name>)`, which makes each test case a ctest test `<name>: <case>`, labelled `<name>` (#300).
- Compare doubles with `approx(x)` (`tests/approx.h`), not `Catch::Approx`: it gives the tolerance of doctest's `Approx` as near as Catch2 can, 100 float epsilons of 1 + the expected value's magnitude (doctest took the larger of both sides'; this is never looser), where `Catch::Approx` is exact at 0. Catch2's assertions are not thread-safe (doctest's were): never `CHECK` or `REQUIRE` inside a task an executor may run on a worker thread, a resource's hooks under parallel bidir included; collect what the task saw and check it after.
- Every test target is built twice — once normally and once with `BGSPPRC_DISABLE_SIMD` — so a SIMD path that diverges from its scalar fallback fails the suite. Keep both registered when adding a target. SIMD needs libstdc++'s `<experimental/simd>`: on libc++ (macOS, Apple clang) both builds take the scalar path, so only a libstdc++ gate checks the SIMD code.
- `test_grid_size.cpp` is also built alone with `-fsanitize=float-cast-overflow,signed-integer-overflow -fno-sanitize-recover=all` (`grid_ubsan`, `grid_ubsan_nosimd`) where the compiler has it; configure warns and drops them otherwise.

## Python

The Python here is benchmark tooling under `benchmarks/`, `docs/conf.py`,
`docs/figures/make_bucket_graph.py` and `docs/figures/make_card.py`, not a packaged project; there is no venv by default. `pyproject.toml` holds
only the `docs` group (Sphinx), which `uv pip install --group docs` adds to
`.venv`; never `uv sync`, which drops `requirements-dev.txt`'s tools.

- Full type annotations on all functions, held by `mypy --strict`.
  `docs/conf.py` types Sphinx objects as `Any` and imports pygments (for its
  bash lexer) through `types-Pygments`, so mypy checks it without the docs
  group.
- Built-in generics (`list[int]`, `dict[str, Any]`) and `|` unions.
- `ruff` for format and lint (rules in `ruff.toml`); `test_<module>.py` for
  tests, run with pytest.
- ctest runs the pytest suite as `python_tests` when it finds a Python with
  pytest (`.venv/bin` first: `uv venv && uv pip install -r requirements-dev.txt`); without one
  configure warns and the gate skips it. Likewise `docs_build` (label `docs`)
  builds the documentation site with `sphinx-build -W` when configure finds
  `doxygen` and that Python with the `docs` group (dev/development.md), and
  `docs_figure` checks the site's figure against the engine's bucket graph.
  ruff and mypy run as lint tests
  (`ruff_check`, `ruff_format`, `mypy`; see Tooling and Gates), so the gate
  holds them; `ruff format` and `ruff check --fix` fix most of what they find.

## Tooling and Gates

Git hooks live in `.githooks/` and are tracked; they came from
[wcp](https://github.com/spoorendonk/wcp) (`wcp init`), see the sections below.
`core.hooksPath` is per-checkout and cannot be committed, so **a fresh clone has
no gates until it is set**. Here either `wcp init` or configuring the build
once sets it: CMake points it at `.githooks` whenever it is anything else
(`-DBGSPPRC_INSTALL_GIT_HOOKS=OFF` opts out). The wcp sections below name
only `wcp init`; the CMake route gates a clone just as well.

- **pre-commit** — `clang-format --dry-run -Werror` over every tracked C++ file. It checks, it does not reformat: run `clang-format -i` and commit again. No tests at commit.
- **commit-msg** — Conventional Commits, subject ≤72 chars. `fixup!`/`squash!`/`amend!` pass through so `git rebase --autosquash` works (pre-push stops them at the trunk), and `type!:` marks a breaking change. For an `amend!` it judges the replacement message after the blank line.
- **pre-push** — refuses merge commits and unsquashed `fixup!`/`squash!`/`amend!` commits on the trunk and a HEAD without a review receipt (`## Self-Review`), then runs the clean/build/test fences above in a fresh worktree of the pushed commit, inside the host's build budget (`wcp build`) where wcp is installed. Docs-only pushes skip the build, except those the `ci-code` block names (the README and `docs/`).
- A `build/` configured with another generator makes the build fence abort with "generator does not match": run the `clean` fence first.
- **Lint as ctest tests** (`cmake/Lint.cmake`, label `lint`) — `clang_format` checks every tracked C++ file, and `clang_tidy:<path>` tidies one translation unit with warnings as errors, one test per unit in `BGSPPRC_LINT_UNITS` (every test, CLI and example source, and `docs/figures/bucket_graph.cpp`; headers are reached through them, all but the umbrella `bgspprc.h`, which only includes the others). The script lint is `ruff_check` and `ruff_format` (`ruff.toml`) and `mypy` (`--strict`) over every tracked `*.py`, and `shellcheck` (`.shellcheckrc`) over every tracked `*.sh`; not `.githooks/`, which is wcp's and fixed upstream. Their versions are pinned in `requirements-dev.txt` and a tool at another version, like a missing one, is a configure warning that drops its tests. pre-push runs the suite with every test but the `clang_tidy:` ones (so `clang_format` and the script lint run in full), then only the `clang_tidy:` tests the push reaches, through its cached runner; the build fence uses Ninja when it is installed (`ninja-build`; stock Ubuntu lacks it, and then the gate falls back to running every `clang_tidy:` test uncached), which gives it the dependency log it needs for that. A missing clang tool is a configure warning and drops its tests. `ctest -LE lint` skips them while iterating. A changed header is tidied at push only through a one-line stub unit, not through its includers, and there is no scheduled full lint: **after a header change, run the whole lint yourself** (`ctest --test-dir build -L lint -j4`), since a finding that shows only when a template is instantiated surfaces there and nowhere else.
- **Local CI is the gate.** A change lands on its review plus a green pre-push, run under the machine lock where one is shared (`xk lock -- git push …`). Nothing waits on GitHub: the one workflow, `docs.yml`, deploys the docs site to Pages on `workflow_dispatch`, `v[0-9]*` tags and pushes to main that touch what the site is built from (its `paths` filter; keep it in step with `CPP_HEADERS` in `docs/conf.py`), and runs no tests. Any added later runs only on `workflow_dispatch` and a `schedule` at most weekly — never on push or pull request. A `--no-verify` push is therefore caught by nothing; don't make one.

On a host with wcp, pre-push takes its CPUs and jobs from the host's build
budget (`wcp build`), and `wcp doctor` shows that budget. Without wcp, or to
narrow it for one clone, `git config hooks.localCiCpus 0-3` makes the fences'
`nproc` see four CPUs; inside a wcp admission that narrows the CPUs wcp
placed the run on, so set it per clone only to differ from the host. It pins
through `taskset`, which macOS lacks: there pre-push says so and runs on the
CPUs it inherited, and the fences' fallback follows only the jobs cap.

Disabling a check is a decision, not a way out of a finding. `.clang-tidy`
records a reason per disabled check, and there are only two acceptable ones:
the check fights a convention this codebase holds on purpose, or it is a defect
in clang-tidy itself (one currently is — see the notes above `Checks:`).
On macOS the lint passes the SDK to clang-tidy (`-isysroot`, from
`xcrun`), since LLVM's clang-tidy does not find it as Apple's clang does.

Use clang-format and clang-tidy **22.1.8**, the group toolchain (one version
on every machine and in every repo; a bump is made for all of them together).
`.clang-format-version` pins it and `requirements-dev.txt` installs it from
PyPI: `uv venv && uv pip install -r requirements-dev.txt`. The hooks and
`cmake/Lint.cmake` look in `.venv/bin` (the worktree's, then the main
checkout's) before PATH. The version must match the pin in every component
it names (22.1.8 exactly, not 22.1.7): pre-commit skips the format check,
loudly, for any other clang-format, pre-push skips each `clang_tidy:` test
run by another clang-tidy, and configure warns and drops that tool's lint
tests, so a push from such a machine is not linted.

There are deliberately **no Claude Code hooks**. The rules they used to enforce
are now conventions, stated here:

- **Branch from main, never from another feature branch.** `git checkout main && git pull` first.
- Prefer the built-in `Grep` tool over shelling out to `grep`/`rg`.

## Hooks Are Files In This Repository

The git hooks live in `.githooks/` as ordinary shell scripts, committed like any other file. `wcp init` copies them there and points `core.hooksPath` at them; it puts no Claude Code hooks in the project (the `wcp hook` entries wcp installs go into each machine's own Claude settings, not this repository). The gate is those files and nothing else, so a clone without wcp installed is still gated — including the review receipt, which is a line of plain git the Self-Review section documents rather than anything wcp runs.

- **They are yours to read, and yours to edit.** Each hook carries a `# wcp:` line recording the digest of the bytes wcp wrote. That is what lets `wcp doctor` tell an edit you made from a version wcp has moved past: an untouched hook is refreshed silently, an edited one is left alone, and one that moved on both sides is reported rather than overwritten. Edit them when the project needs something different — and say so upstream if the default was wrong for everyone.
- **A clone is not gated until someone runs `wcp init` in it.** git clones neither a hooks directory nor local config, so the files arriving with the clone is not the same as git running them. `wcp doctor` reports an unset `core.hooksPath` as an error for exactly this reason.
- **They need no wcp.** A hook that shelled out to a missing tool would exit 127, which git reads as a refusal — so a machine without wcp could not commit, and could not commit the fix either. The one call is pre-push's: where wcp is on PATH, it asks `wcp build` for room in the host's build budget before its local CI; without wcp, or when that call fails to start, the local CI runs as it is and says so. What the hooks otherwise call is the project's own toolchain, and there they fail open and say so on stderr.
- **Never use `git push --no-verify` or `git commit --no-verify`** unless explicitly asked. A failing hook is a signal — fix the root cause, or change the hook deliberately and commit that.

## This Document Carries A Provenance Line

The comment at the top of this file is wcp's record of the bytes it wrote, in the same scheme the hooks use. `wcp doctor` reads it to tell an edit you made from a version wcp has moved past, and it is where this project's type is recorded — there is no `.wcp/` directory and no config file beside it.

**The prose is yours.** wcp writes this document once and never rewrites it unasked; edit it freely. When wcp adds or changes a section you have not edited, `wcp doctor` names it and `wcp init --interactive` offers it, one section at a time; answering `n` declines that version for good. Without a terminal, `wcp init --plan` lists them, and `wcp init --take-section HEADING` or `--decline-section HEADING` settles each. Leave the top line in place, and the tooling stays able to tell your changes from its own.

## Running wcp

wcp is a command-line tool installed once per machine, outside any repository. The hooks need it nowhere (pre-push asks `wcp build` for room only where it is installed), so a machine without it is still gated.

```sh
uv tool install git+https://github.com/spoorendonk/wcp   # once per machine; @vX.Y.Z for a release
uv tool upgrade wcp                                       # to update an install without a tag
uv tool install --force git+https://github.com/spoorendonk/wcp@vX.Y.Z   # to move a tagged one
wcp --help                                                # the commands; `wcp <command> --help` for each one
```

- **Run `wcp doctor`** after pulling, after updating wcp, and before editing the hooks or this file. It changes nothing, and every finding names the command that fixes it. It exits 1 only when the gate does not work, e.g. `core.hooksPath` is unset, which is how every fresh clone starts until someone runs `wcp init` in it.
- **Files wcp wrote carry a `wcp:` provenance line**: `# wcp:` in each hook, and the comment at the top of this file. Edit the files when the project needs to, but leave that line in place. It is how `wcp doctor` tells your edits apart from a newer wcp version.
- **If `wcp` is not on PATH**, say so rather than installing it unasked. Installing it is a machine-wide change.

## Working Through Issues

A session's goal is often a list of issues (`wcp goal`). Work through them in the order given, one at a time: the first is your active issue and the rest are queued (`next:<name>`), so `wcp claim <num>` makes each active as you start it, and an issue split into sub-issues has them claimed `--next --parent <parent>`, which links each to the parent as a GitHub sub-issue, so the pull stops offering the parent.

1. **Issue check.** Read the issue and what it links. If it is clear and implementable, say so in one line and go on; this should be fast. If not, write a plan as a comment on the issue (plans go on issues, never in git) and work from it. If a later issue's plan changes an earlier one, re-plan then.
2. **Implement.**
3. **Gate and commit.** Run the project's gate (`## Build & Test`) and commit: a review reads commits, never uncommitted changes (`## Self-Review`).
4. **Review by one cold reviewer**: a fresh teammate or subagent running `/code-review` on the commits not yet pushed, never several reviewers in parallel. On findings, fix, gate, commit, and review again with a fresh reviewer. **At most two rounds**; the fix after the second is confirmed, not reviewed again (`## Self-Review`). Anything real left after that, or found out of scope, becomes its own issue. The bar for filing is a concrete failure scenario or a missing acceptance criterion; nits are fixed within the round or dropped.
5. **Record, push, close.** Record the review on a clean tree, push it with the commit (`## Self-Review`), and close the issue.

Without agent teams, implement in the session itself and review with a fresh subagent; the caps and the bar are the same.

**A hygiene goal** (`/goal Hygiene round …`, set by `wcp hygiene`) is a task, not a list of issues: work it from its note. Its findings are edits to existing issues or new issues labelled `tech-debt`; nothing is fixed inside the round, one cold reviewer checks the findings (at most two rounds), and the task ends with the summary comment its note specifies, whose first line is the marker wcp looks for.

## Self-Review

**Code you produced gets reviewed before it lands on main.** Run `/code-review`
on your own changes and act on what it finds; the review is not a formality you
report having done. The pre-push hook is the backstop, not the review.

**Then record the review, and push it with the commit**, or `pre-push` will
refuse the push:

```sh
git update-ref "refs/reviews/$(git rev-parse HEAD)" HEAD
git push --atomic origin HEAD "refs/reviews/$(git rev-parse HEAD)"
```

The receipt is a ref named by the reviewed commit, `refs/reviews/<sha>`, and it
travels with the push. wcp's README has a CI step that checks it on every push;
this repo deliberately has none (#122: no CI on push; the only workflow on push is the docs deploy, which runs no checks), so pre-push
is the only check and a `--no-verify` push or an ungated clone gets past it.
`--atomic` lands the branch and its receipt together or not at all.

Plain git, on purpose. No wcp, no harness, nothing installed — so a reviewer on
any machine can write it, and a clone that has never heard of wcp is still able
to record a review and push. Every worktree of a clone sees the same receipts,
and each names one commit, so a review counts for that commit wherever it is
checked out and for nothing else.

**What it means, and what it does not.** It records that a review happened at
this commit — not what was reviewed. It carries exactly the trust of whoever ran
it, and it is a line anybody can write by hand; what it buys is that nobody can
push work no one has looked at *without noticing they are doing it*.

A later commit has no receipt, and the next push is refused again. That is
deliberate: a new commit is work nobody reviewed, including the commit that
fixes what the review found.

**The fix after the last round.** Reviews stop after two rounds, so the commit
that fixes the second round's findings gets no third review. That round's
reviewer reads the fix commit alone (`git show <sha>`) against its own
findings, and the receipt is recorded for the fix once it confirms they are
addressed. It looks for nothing new. What it does not confirm is taken out of
the fix, which makes a new commit: the same reviewer confirms that one before
its receipt is recorded, and what was taken out becomes its own issue.

**Record it only when the tree is clean.** With nothing new committed, a review
falls back to reading uncommitted changes — so a record written then names a
commit that does not contain what was read, and the push it clears is of work
nobody reviewed. Commit first, then review, then record. Untracked scratch files
do not matter; staged and unstaged changes to tracked files do.

## Working Agreements

**Communication.** Be terse. No preamble, no filler.

**Code navigation.** Prefer narrow queries over full-file reads: LSP for symbol
questions (`goToDefinition`, `hover`, `documentSymbol`), then `Grep` with a small
`head_limit` to locate lines, then `Read` with `offset`/`limit` for a slice.
Full-file `Read` is fine for files under ~200 lines or when structure matters.
`.clangd` points at `build/compile_commands.json`, so LSP needs a configured build.

**Workflow.** plan (non-trivial) → implement → test → review → push to main.
Trunk-based, linear history: commit directly to main, record the review
(`## Self-Review`) and push when the gates pass. Feature branches are optional for larger changes; keep them short-lived
and rebase or squash — no merge commits on main. After a push, close any gh
issue the work resolved (`gh issue close <num> -c "..."`) and delete the branch.

**Commit messages.** Conventional Commits, enforced by the hook. `type: description`
or `type(scope): description`; types `feat`, `fix`, `refactor`, `test`, `docs`,
`style`, `perf`, `chore`, `build`, `ci`. Focus on **why**, not what.

**Issue tracking.** GitHub Issues via the `gh` CLI; default to HTTPS remotes.
Read with `gh issue view <num> --json title,body,labels,state,comments`. Issues
get picked up cold in fresh sessions, so write them self-contained: problem,
motivation, acceptance criteria, repro. No local paths or machine-specific
locations, and prefer stable external links. Don't open an issue just to defer
something small — fix it inline or leave it.

**Plan adherence.** Follow the agreed plan. If you think it should change, stop
and discuss rather than silently diverging — same outside a written plan: if the
current approach isn't working, say so. Implement everything specified; no TODO
placeholders or stub implementations unless asked.

**Reference correctness.** When implementing from papers or reference code, match
the algorithm exactly. No early exits, iteration limits, size caps or
"optimization" shortcuts that change behavior, and no simplifying away edge
cases. Introduce heuristic approximations only when asked. When in doubt, be
faithful to the reference and let tests verify.

**Complexity.** When a complexity warning fires, don't extract methods
mechanically. Ask what the independent responsibilities are and split along those
boundaries. If the function is genuinely complex because the domain is, say so in
a comment.

**Performance matters.** Most of this code is solver hot paths — profile before
micro-optimizing, but don't trade real throughput for tidiness. Look hard at
allocations, copies, and asymptotics in labeling and dominance loops.

**Keep this file honest.** When Claude gets something wrong, fix CLAUDE.md in the
same commit. Don't invent APIs — verify a function or flag exists before using
it. Don't suppress a type error or a clang-tidy finding; fix the cause.

## Reference Papers

See [References](docs/internals.md#references) for full citations. Key papers:
- BucketGraph 2021 (Sadykov/Uchoa/Pessoa) — core algorithm
- Meta-Solver 2026 (Sadykov et al.) — resource interface, ng-path destination marking, across-arc concatenation
- VRPSolver 2020 (Pessoa et al.) — broader context

## Known Pitfalls

- `extend_label` must compute actual bucket from label's q values, not use bucket arc's `to_bucket`.
- A bucket is [lb, ub), closed only as its vertex's last, so backward code takes the largest load of a bucket from `bucket_top(bi, r)`, never from `ub` (#344): from `ub` an arc consuming nothing leads one bucket up, and with the jumps down the whole backward graph is one SCC. Two reads stay at `ub`, since a join accepts loads up to `EPS` apart: whether a backward bucket arc fits at all, and `compute_arrival_bucket`, which also moves the arrival load by `join_pad` towards the opposite labels, because a partner may lie a rounding error past the bucket edge. Any new search for join partners by bucket needs that pad too.
- Labelling must check `closed_to(dir).test(actual_bi)` (label's actual landing bucket), not that of `ba.to_bucket`.
- Fixing is proven at one solve's costs but kept at later ones, where dominance may pick a label of a path never within the gap (#273). So labelling never reads `fixed_` (the buckets ruled out so far) but `closed_to(dir)`: those whose component-wise later buckets (backward: earlier) are all fixed too, recomputed by `close_buckets()`. Elimination has the same gap: jump arcs fill it, and with `no_jump_arcs` `restore_needed_arcs` puts back the arcs a later open bucket keeps (#274), so run any new elimination inside `eliminate_and_repair`.
- A caller's bucket arc filter (`set_bucket_arc_filter`, #288) drops arcs right after each `build_bucket_arcs(dir)`, in `build()` and `reset_elimination()`, through `eliminate_and_repair` (`filter_bucket_arcs`): a new place that lays bucket arcs must filter them too, or it brings the refused arcs back. It runs before `initial_bucket_arc_count_` is taken, so `eliminated_bucket_arcs()` counts only the engine's own. In symmetric mode (#317) a label's path also stands for its reverse, so each direction's table keeps the buckets of its own intervals and of the other direction's over every arc back, mirrored (`with_mirrored_intervals`): the backward table too, since the bounds read it. Filtering either by one list alone loses routes the caller allowed. A filtered table covers a route only at the route's own load in that direction, and the two differ by the capacity it leaves unused, so elimination and fixing read the opposite direction's completion through `prefix_completion`/`suffix_completion` (the vertex's least with a filter), never at the bucket itself: reading it there lost allowed routes at the second elimination. A returned path may still leave the lists at a jump arc or the join's arc, in any mode.
- Bidir fixing requires AND logic — fix only if ALL path types (fw, bw, concatenation) exceed theta.
- In bidir, `c_best` bounds the cost to a bucket only at or below the midpoint the last solve labelled with (`labelled_mid_`), and `bw_c_best` only at or above it; elsewhere it is too high (often `INF`). Elimination must fall back on the opposite completion bound there (`fw_prefix_bound`/`bw_suffix_bound`), and label-based elimination decides only arcs crossing the midpoint (#111). The bw post-pass prune also raises `bw_c_best`, so fixing reads `bw_c_best_bound_`, saved before it.
- While labelling, a direction's cutoff is `label_limit(dir)`, never `midpoint_`: with `balance_midpoint` (#328, opt-in, `Stage::Exact` only) `label_balanced()` runs `process_scc` over every SCC of each direction that takes a step, each time to a later limit, and `labelled_mid_` is set only when the two limits meet. So per-solve state in `process_scc` must survive several passes over an SCC (`scc_labels_` carries the label count `max_scc_labels` caps). Such a solve takes the parallel path on one thread too (`interleaved`), and picks the direction from counts, never times, or the labels would depend on the threads.
- With `drop_below_midpoint` (#350, opt-in; `drop_below_midpoint_active()`) an exact bidirectional solve keeps no backward label with `q[0]` below the midpoint (`under_window`): the forward load of such a label's path is at most `EPS` over it, and `past_mid` extends a forward label up to `EPS` past the midpoint, so keep the three to one tolerance. So anything new that reads backward labels or `bw_c_best` after labelling must take the completion bound below the midpoint, as `bw_suffix_bound` does. Those at or above it, past the midpoint by `bw_mid_offset_` or not, must stay: label-based elimination and fixing read them. A solve a cap cut also joins forward labels left unextended below the midpoint, so there the option can lose paths.
- Bidir rests on main resource 0 never falling along a path: the join's arc, `fw_prefix_bound`/`bw_suffix_bound`, `labels_cover_arc` and `fix_buckets` all read labels by their side of the midpoint. So `read_view_setup()` turns `opts_.bidirectional` off, in symmetric mode too, when an arc a label can take (`never_labelled`) consumes a negative or NaN amount of it (#271): read the mode from `opts_.bidirectional`, never infer it from `opts_.symmetric`. Resource 1 may fall.
- With `cross_join` (#333) labelling and the join must ask the one predicate, `crosses()`: an arc neither takes loses a path, one both take joins it twice. It reads the plain landing value, never a jump arc's raised one, against `cross_limit_`, which lies `join_pad` past the midpoint because the join accepts a miss of `EPS`: at the midpoint itself both halves of a tour can land a rounding error past it, and then neither label is made. The limit is `INF` where the partner need not have been made (`lb + ub > 2 mid`) and at the depot. The best cost hides both, and `select_distinct` drops the second join's path: only a solve with dominance off shows them, its paths against a brute force's and its joins (`path_candidates()`) against one per orientation of a tour.
- A caller may change the view's numbers (consumptions, windows, base costs, `resource_nondisposable`), or point it at other arrays, and call `build()` again (#277), and a build may switch the mode either way. So whatever the engine derives from them goes in `ViewSetup`, which `build_buckets` reads with the new grid and puts in force with it (a build that throws before that keeps the old one), never in `init()` alone; the mode asked for stays in `bidir_asked_`. Backward state must not outlive a switch to forward only.
- Dominance cost early-exit (`existing->cost > cost_slack(L->cost)`) is unsafe when resource domination_cost can be negative. Use `c_best + min_dom_cost_ > cost_slack(L->cost)`.
- A load may pass its window's bound by `EPS`, everywhere (#348): ask `over_window`/`under_window` (`types.h`) in any new window check, never a strict compare, or with loads inexact in binary one direction refuses a path the other, elimination or fixing takes. `past_mid` allows the same `EPS`, since a bucket whose `ub` is the midpoint counts as fully labelled. A path's fw and bw loads at a vertex may also round to either side of a bucket edge, so code that reads both directions at one bucket must count a label in the bucket across the edge too: fixing does through `c_best_bound_`/`bw_c_best_bound_` (`save_c_best_bounds`), skipped where `whole_loads_` says nothing rounds, or whole-number fixing would get weaker.
- Dominance compares main resources (`q`) exactly, never within `EPS`: a window cuts at one load, so a dominator a rounding error past its victim can be cut where the victim is not (#114). The bidir join keeps its `EPS` on `q`, since fw and bw arithmetic round apart. Cost compares within `cost_slack(victim cost)` = c + `kCostSlackK`·u·|c|, 32 ulps of the would-be victim's own cost, not `EPS`, in `dominates()` and every scan's cost filter (#247): a fixed `EPS` of slack per dominance chains, and on a cycle gaining under `EPS` a lap every lap was cut. A global tolerance from max|c| let one unused big-M arc bring that back, and exact compare kept up to 14% more labels on rcspp that differed by rounding alone (32 ulps keeps them within 0.1% of the old counts, 8 ulps up to 0.14% more). Only Heuristic1's single-label replacement keeps its `EPS`. Apply `cost_slack` to the victim's side in a new dominance site, as `dominates()` does; it is increasing, so a sorted cost column is searched by it (`first_victim`).
- On a 2D grid one bucket can have two jump arcs for one arc (its Pareto front), so one path gets two labels at incomparable q. Both can survive dominance (they often meet again at a window's lower bound, where one dominates the other), and Enumerate always keeps both. `obtain_jump_arcs` flags such a front (`multi_jump_front_`), and then `select_and_realize` returns each arc sequence once (`select_distinct`, #164). Don't drop either label instead: each admits paths the other does not.
- Symmetric mode reaches each tour once per orientation, so `select_and_realize` always goes through `select_distinct` there, which turns each tour to its canonical orientation (`canonicalize_tour`, #268) before the repeat check, and the join heap and Enumerate's sink cap take 2·`max_paths` (`max_path_copies`). Don't filter one orientation's candidates instead: dominance may keep either one's labels. The reverse takes `paired_arc`, an involution over alike parallel arcs, never `mirror_arc`, which gives them all the lowest id and so merged distinct walks.
- Labeling extends every feasible move and rejects most at insertion, so `process_scc` gives a fresh label that is not inserted back to its pool (`release_label`, `BucketLabelPool::release`); the pool otherwise kept tens of millions of them (#197). Release only a label nothing points to: never one that was extended (but through `release_parents`' cascade, below, once childless), since it may be a parent even after it leaves its bucket vector (Heuristic1's replacement, compaction), nor one still in a bucket vector, nor one used as a parent, as warm injection does with labels it did not insert. `release_dominated` (#231, on by default since #242) releases a label that leaves its bucket before it was extended (`release_dropped`, at `place_label`'s and `erase_entries`' drops, Heuristic1's replacement and `compact_bucket`): never from `live_bi`, where the label being extended is not yet marked, never a warm parent (`warm_parents_`) or during the injection (`holding_releases_`), and into the pool it came from (`bw_own_pool_`, since `parallel_` is off by the bw post-pass compaction). `release_parents` (#240, on by default since #248) counts each label's inserted children (`count_child`, in `place_label`, `push_entry` and `set_entry`: every insertion goes through one of them) and frees a dropped label once childless, then its parents up the chain (`free_childless`); a counted label is freed only through that cascade, never released directly, and a new insert path must count. It frees nothing in a parallel compaction task: `compact_bucket` only partitions, and `free_compacted_tails` frees the tails on the direction's thread, marking each `dropped` only at its own entry so a cascade cannot free an entry still to be visited; `shrink_label_columns` (#234, on by default since #249) then trims a column there, only once its tail is gone. Heuristic1's replacement in `live_bi` leaves its label unmarked, so it and its ancestors stay. The concatenation keeps only the `max_paths` cheapest joins (a heap per chunk, pruning by its worst outside Enumerate, or by the least worst over all chunks with the opt-in `shared_join_bound`, #210; the count is `path_limit()`, which the opt-in `prune_to_built_paths` takes from `max_built_paths` outside Enumerate, #332, so read it there and never `max_paths` alone) unless a multi-jump front needs every copy for `select_distinct`; collecting every join under θ ran to tens of GB (#197).
- Bucket label vectors are kept sorted by cost, and the concatenation breaks on that. Enumerate inserts without dominance by appending, so `process_scc` sorts each bucket at the SCC boundary; a new insert path that skips `place_label` must do the same (#117).
- A bucket's label column is made on its first insert (`BucketLabels::col`, #236); until then `at(bi)` gives a shared empty column. So don't read a reference taken from `at(bi)` after anything that may insert into `bi`: it still names the empty one. Columns live in fixed chunks, so a reference to an existing column stays valid while other buckets get theirs. Only the thread labelling a direction makes its columns. With `shrink_label_columns` (#234, on by default since #249) `compact_labels` may reallocate a column's vectors (in `compact_bucket`, or in `free_compacted_tails` with `release_parents`), so hold no pointer into a column's data across a compaction.
- An insertion takes the labels it dominates out of the bucket in the pass that opens the new label's slot (`place_label`, #215), but never from the bucket `process_scc` is walking by index (`live_bi`): its walk keeps a count and an index, so there they stay marked until `compact_labels`. A dropped extended label may be a parent, so it is freed only once childless, with `release_parents` (#240); with `release_dominated` an unextended one is released as it is dropped (`release_dropped`, #231), so read nothing from a dropped label after the drop. `eager_dominance` (#222; on by default with two main resources since #294, off with one) also drops victims from the vertex's other buckets (`drop_dominated_at_vertex`, under the same `live_bi` rule) and then skips the lazy `dominated_in_adjacent_buckets`; gate any new site on `eager_dominance_active()`, which is off in Heuristic1 and Enumerate, never on the option alone: that is a `std::optional<bool>`, unset by default and resolved by the grid through `eager_dominance()` (#226), so testing it as a bool asks whether it was set. With one main resource the `q1` SoA stays empty: read or write it only when `n_main_ == 2`. The opt-in `join_dominance` (#321) runs the lazy check on the join's forward labels where eager dominance is not active, `Stage::Exact` only: it marks them `dominated` in place after labelling and releases none, since a label's children, `c_best` and the pool must stay as labelling left them.
- Completion bounds must cover every move a label can make: bucket arcs, and the jump to a later bucket of the same vertex, relaxed inside the SCC pass (the SCC graph has those edges: `compute_sccs` reads `completion_edges`, the same set `for_each_completion_edge` walks, through the iterative `detail::tarjan_scc`, #162), since after elimination a bucket may reach an arc only by a jump arc. An SCC still changing after `|SCC| + 1` passes holds a negative cycle (#115; a lone bucket counts as cyclic when one of its edges leads back to it, a self-loop arc under the step, #244; `for_each_completion_edge` leaves out a self-loop the pack refuses at its vertex, `refuses_self_loop`, refreshed per `compute_completion_bounds`, #246, while `compute_sccs` keeps it, which at most makes an SCC coarser). A change is a gain over the rounding a lap can make (`2 |SCC| DBL_EPSILON` of the edge's magnitudes, at most `EPS`), never one only over `EPS`, or a cycle gaining under `EPS` a lap goes unseen, and never any gain, or rounding drifts a zero-cost cycle down an ulp a lap until the pass limit takes it for a negative one; a predecessor cycle also counts only when its arc costs do not sum to 0 or more (#245). The SCC gets a finite bound from how often the main resource lets a path lap it (`lap_bounded_completion`, #121), and `NEG_INF` only where no main resource bounds the laps (an arc inside it consuming none at negative cost, or a negative consumption). The opt-in `concurrent_setup` (#257) runs the two directions' `compute_sccs` and `completion_bounds_pass` under one `parallel_invoke`: a direction's pass writes only its own vectors and its `completion_scratch(dir)`, and reads the self-loop refusals `compute_completion_bounds_both` refreshes once before; keep new state of either so, per direction.
- A solve that hits `max_scc_labels` with labels left to extend in that SCC is not exact, and neither is a heuristic one: `exact_complete()` turns false and elimination and fixing skip it, since its `c_best` misses labels (#115). `label_cap_hit()` reports the cap alone (#96); enumeration's own caps clear `enumeration_complete()` instead. The opt-in `max_label_bytes` (#230) cuts the same way, checked in the same `at_label_cap`, and sets `memory_cap_hit()` besides: clear `memory_cap_hit_` wherever `label_cap_hit_` is cleared. Each direction checks only its own pool, against its base in `dir_pool_base_` (`start_label_memory`), and in a non-symmetric bidirectional solve against half the cap, so parallel bidir never reads the other direction's pool. A `NEG_INF` completion makes bound sums NaN; compare through `bound_exceeds`, which keeps an `INF` part exceeding.
- `c_best`, completions and labels are proof only for the costs they were labelled at: `update_arc_costs()` (on `BucketGraph` and `Solver`) clears `exact_complete()` and `bounds_cover_gap()`, so elimination and fixing do nothing until the next solve (#160). Arcs and buckets already eliminated or fixed stay. A resource reconfigured through `resource<R>()` (or a kept reference to it, or a view's borrowed data) is not seen: call `update_arc_costs()` after it. The accessor itself drops nothing, so reading a resource between solve and elimination is safe. Bucket arcs are built at the base costs, so `build_bucket_arcs()` sets `arc_costs_dirty_`: without it a rebuild or `reset_elimination()` solves, eliminates and fixes at the base costs (#175). The opt-in `arc_costs_at_build` (#258) lays them at the current costs instead, and besides `refresh_arc_costs()` only `build()` clears the flag, once every table is laid so (its jump arcs are all gone); anything else that lays arcs leaves it set.
- A solve that throws proves nothing (#183): `BucketGraph::solve()` catches once around both solves, and `abandon_solve()` clears the proof, `parallel_` and the label vectors (their pools may be freed already). State a solve sets up must be reset there or at the next solve's start. A `build()` that throws past its sizing checks leaves `grid_whole_` false, and the next solve builds again. `Solver` forgets its last solve's flags before it solves, not after. Elimination and `reset_elimination()` run in `change_arcs` (#186): while one runs, and after one that threw, arcs may be gone without the jump arcs that stand in for them (`arcs_whole_` false); a throw drops the proof (`Solver`'s too), and the next solve resets elimination and fixing before it labels. Anything else that changes bucket or jump arcs after `build()` must run in it too. `grid_whole_` starts false, so `solve()` builds a graph never built, or whose first `build()` threw anywhere (#190). `build_buckets` sizes `fixed_` for the whole grid before adding buckets, so the bitmap always covers `buckets_`. A dispatch that throws partway (parallel `fix_buckets`) must still count what its tasks did. `Solver::build()`/`adapt_bucket_steps()` go through `rebuild()`, which keeps the claims on a refusal and drops them on any other throw.
- Labels are pruned against the solve's `theta` (the completion prune of parallel bidir, Enumerate and `completion_prune` (#318), the bw post-pass prune), so `c_best` and label-based partners cover only paths below it. Elimination and fixing at a larger gap do nothing on `BucketGraph` (`bounds_cover_gap`) until `label_bounds(gap)` labels at the gap without concatenating; `Solver` does that first (#116).
- Outside symmetric mode a path ends where it first reaches the sink (#124) and leaves the source once (#125): no bucket arc, forward or backward, is built for an arc out of the sink or into the source (a label otherwise walks back through the terminal, and mono and bidir disagree), the join skips those arcs, and `cost_of` refuses a walk that leaves the sink or comes back to the source. So `source == sink` there is only the empty path (#110, decided for every pricer). A depot tour needs the depot split into a source and a sink copy, as the CLI's readers do; symmetric mode needs `source == sink` (the constructor throws `std::invalid_argument` otherwise, #126) and keeps its depot tours, single ones only (#123): a label back at the depot is not extended again, and `cost_of` refuses a walk that returns before its last arc.
- Grid counts are taken in double and int64 before any `int` conversion (`detail::grid_axis_count`, `grid_add_vertex`): `build()` sizes the grid before touching it, and a step that is not positive and finite, a non-finite window, or more than `INT_MAX` buckets on an axis, at a vertex or in total throws `std::invalid_argument` and keeps the old grid (#161). Steps are changed before the build that may refuse them (`set_vertex_bucket_steps`, `double_xi`, `adapt_bucket_steps`), so the refusal, or any throw before the old grid is cleared (`bad_alloc`, #192), puts the steps, ξ and `derived_step_` back to the kept grid's (`built_request_`; its restore copies in place and allocates nothing, so going back to uniform steps clears `per_vertex_steps_` and keeps `vertex_bucket_steps_` at all its pairs), and the built grid reads its own `grid_steps_`, never `step_for_vertex` (the request). `Solver`'s A+ refinement takes a refusal as no refinement. `vertex_bucket_index` clamps the offset in double before its cast.
- Solver starts at `Stage::Heuristic1` by default. Benchmarks should call `set_stage(Stage::Exact)` for deterministic results.
- F-class Roberti instances with large capacity windows are inherently slow with step=10 bidir — filter them from benchmarks.
- Benchmark tables come solely from `benchmarks/compute_means.py`, joined in memory from the source CSVs: don't commit a materialized join CSV, it goes stale. Its sets, joins and exclusions: [dev/development.md](dev/development.md#benchmark-tables).
