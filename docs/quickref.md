# Quick reference

## Entry points

| Task | How |
|---|---|
| Build the CLI | `cmake -B build && cmake --build build -j` (CMake 3.25, GCC 14, Clang 18 or Apple clang 17 on) |
| Solve a file | `./build/bgspprc-solve --ng 8 tests/fixtures/spprclib/B-n45-k6-54.sppcc` |
| Solve every file in a directory | `./build/bgspprc-solve DIR` (`.sppcc`, `.vrp`, `.graph`, `.sppg`; subdirectories not entered) |
| Machine-readable output | `./build/bgspprc-solve --csv FILE...`: a header, then one row per instance |
| Convert a file | `./build/bgspprc-solve --write-sppg DIR FILE...` |
| Use from C++ | FetchContent with `GIT_TAG` at a release tag, link `bgspprc`, include `<bgspprc/solver.h>`; see [C++ library](cpp.md) |
| Solve from arrays | a `ProblemView` over your arrays, then `Solver<EmptyPack>`, `set_stage(Stage::Exact)`, `build()`, `solve()` |
| Options and output | [Command-line options](options.md), or `bgspprc-solve --help` |
| File formats | [Instance formats](formats.md) |
| Benchmark tables | `python3 benchmarks/compute_means.py summary`; [Results](results.md) |
| API reference | [C++ library](cpp.md#api-reference) |
| All pages as text | [llms.txt](https://spoorendonk.dk/bucket-graph-spprc/llms.txt), [llms-full.txt](https://spoorendonk.dk/bucket-graph-spprc/llms-full.txt) |

## Output

On stdout, per instance:

```text
B-n45-k6-54                     sppcc  n=46    arcs=1980    theta=-1e-06  cost=-135225.000  paths=1    54.4ms
  0 17 24 17 36 17 24 17 36 10 36 17 24 17 36 17 24 45
```

name, file type, vertices (`n`, the depot's sink copy included), arcs, θ, the
best path's reduced cost, the number of paths returned and the wall clock of
building and solving; then the best path's vertices. The version banner,
warnings and errors go to stderr.

## Exit status

| Status | When |
|---|---|
| 0 | every file solved or converted, also a directory with no instance files; `--help`, `--version` |
| 1 | an unknown or malformed option, no path given, a file that cannot be read, solved or parsed (the others are still solved), a missing output directory, or a failed write to stdout |

## Mistakes that pass silently

- `cost=0.000 paths=0` means no path is below θ (default -1e-6), not that the
  optimum is 0. Raise `--theta` (`Options::theta`) to see the cheapest path
  whatever its cost.
- A library `Solver` starts at `Stage::Heuristic1`: its empty result proves
  nothing. Call `set_stage(Stage::Exact)` before relying on one, and read
  `exact_complete()`.
- After changing reduced costs, even in place, or a resource's data, call
  `update_arc_costs()` before the next `solve()`; the solver keeps a copy.
- The `ProblemView`, its arrays and any borrowed `AdjacencyView`,
  `NgPathData` or `R1CData` must outlive the solver.
- `--ng K` above 31 is cut to 31 without a warning.
- A solve cut by the label cap (`--max-scc-labels`) is not exact: the CLI
  warns on stderr, but stdout and the exit status are as for an exact solve.
- An unknown `--stage` falls back to `exact` and a malformed `--steps` to the
  defaults, with a warning only.
