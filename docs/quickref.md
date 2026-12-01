# Quick reference

| Task | How |
|---|---|
| Build the CLI | `cmake -B build && cmake --build build` |
| Solve a file | `./build/bgspprc-solve --ng 8 tests/fixtures/spprclib/B-n45-k6-54.sppcc` |
| Solve a directory | `./build/bgspprc-solve DIR` (its own instance files, not subdirectories) |
| CSV output | `./build/bgspprc-solve --csv FILE...` |
| Convert to `.sppg` | `./build/bgspprc-solve --write-sppg DIR FILE...` |
| Use from C++ | FetchContent at a release tag, link `bgspprc`, include `<bgspprc/solver.h>` |
| Solve from arrays | a `ProblemView` over your arrays, `Solver<EmptyPack>`, `set_stage(Stage::Exact)`, `build()`, `solve()` |
| Options and defaults | `bgspprc-solve --help`; [Options](options.md) |
| Exit status | 0 when every file is solved or converted, also a directory without instance files, `--help` and `--version`; 1 on a bad option, no path, a file not read, solved or parsed, a missing output directory, or a failed write |
| Benchmark tables | `python3 benchmarks/compute_means.py summary`; [Results](results.md) |
| API reference | [C++ reference](cpp.md#api-reference) |
| All pages as text | [llms.txt](https://spoorendonk.dk/bucket-graph-spprc/llms.txt), [llms-full.txt](https://spoorendonk.dk/bucket-graph-spprc/llms-full.txt) |

## Notes

- Output, per instance on stdout: name, type, vertices, arcs, θ, the best
  reduced cost, paths returned, wall clock; then the best path's vertices.
- The version banner, warnings and errors go to stderr; a file that fails is
  named there and the others are still solved.
- `.sppcc`: spprclib's TSPLIB-like capacity SPPRC
  ([grammar](https://github.com/spoorendonk/bucket-graph-spprc/blob/main/dev/formats.md#sppcc)).
- `.vrp`: CVRP pricing with Roberti's profits
  ([grammar](https://github.com/spoorendonk/bucket-graph-spprc/blob/main/dev/formats.md#vrp)).
- `.graph`: DIMACS-like Solomon RCSPP, time and capacity, with ng sets
  ([grammar](https://github.com/spoorendonk/bucket-graph-spprc/blob/main/dev/formats.md#graph)).
- `.sppg`: spp-graph's general format
  ([grammar](https://github.com/spoorendonk/bucket-graph-spprc/blob/main/cli/sppg_io.h)).
- `cost=0.000 paths=0` means no path below θ, not an optimum of 0; raise
  `--theta` to see the cheapest path.
- A library `Solver` starts at `Stage::Heuristic1`, whose empty result proves
  nothing; call `set_stage(Stage::Exact)` and read `exact_complete()`.
- After changing reduced costs or a resource's data, call
  `update_arc_costs()` before the next `solve()`.
- The `ProblemView`, its arrays and any borrowed data must outlive the solver.
- A solve cut by `--max-scc-labels` is not exact; only stderr says so.
- An unknown `--stage` falls back to `exact`, a malformed `--steps` to the
  defaults, with a warning only.
- `--ng 1` builds the sets of `--ng 2`, and `--ng` above 31 those of 31, both
  silently; `--write-ng` names its files by the K asked for.
- `--ng-metric` ranks only the sets `--ng` builds, not a `.graph` file's own.
- `--timing`'s `sum` counts parallel forward and backward labeling twice.
- Built with libc++ (macOS), the CLI cannot tell a read error from the end of
  a file.
