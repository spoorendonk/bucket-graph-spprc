# Command-line options

`bgspprc-solve` solves instance files and prints one result line per file. It
is built with the library (`BGSPPRC_BUILD_CLI`, on at top level) as
`build/bgspprc-solve`, with `build/bgspprc-solve-nosimd` beside it, the same
solver with the SIMD loops off. The file types it reads are on
[Instance formats](formats.md).

## Usage

`bgspprc-solve --help` prints:

<!-- help:start -->
```text
Usage: bgspprc-solve [OPTIONS] <path>...

Arguments:
  <path>    Instance file, or a directory whose own instance files are solved
            (subdirectories are not entered; type by extension: .sppcc, .vrp,
            .graph, .sppg)

Options:
  -h, --help      Print this help, then exit
  --version       Print version and build git hash, then exit
  --mono          Use mono solver (default: bidir)
  --stage STAGE   heuristic1|heuristic2|exact (default: exact)
  --ng K          ng-neighborhood size (default: 0/off for sppcc/vrp/sppg;
                  from file for graph, or 8 without one; 0 disables)
  --ng-metric M   distance|cost: how --ng K ranks neighbors (default: cost;
                  distance needs coordinates or a distance matrix: sppcc, vrp)
  --steps S1,S2   Bucket step sizes (default: 10,1 for sppcc/vrp, per-vertex
                  steps for graph, the xi rule for sppg)
  --xi X          Derive steps from xi = X buckets per vertex;
                  not with --steps or --auto-steps
  --auto-steps    Use per-vertex auto-computed steps (overrides --steps)
  --no-jump-arcs  Disable jump arcs (for ablation studies)
  --max-paths N   Number of paths to return (0=all, 1=best; default: 1)
  --theta T       Pricing threshold theta (default: -1e-6)
  --max-scc-labels N  Label cap per SCC (default: 500000); a solve it cuts is
                  not exact, and a warning on stderr says so
  --stats         Print solve statistics after each instance
  --csv           Machine-readable CSV output
  --timing        Print phase timing breakdown (ignored with --csv)
  --parallel      Use the parallel executor (the default)
  --no-parallel   Use the sequential executor
  --no-parallel-bidir  Sequential fw/bw labeling
  --write-sppg DIR  Write each instance to DIR/<stem>.sppg instead of solving
  --write-ng DIR    With --ng K: write each .sppcc/.vrp's ng sets to
                    DIR/<stem>.ng<K>.csv (PathWyse's form) instead of solving
```
<!-- help:end -->

Run without a path, it prints the same text on stderr and exits 1.

## Bucket steps

Without `--steps`, `--xi` and `--auto-steps`, the steps are 10,1 for `.sppcc`
and `.vrp`, per-vertex steps computed from the arcs for `.graph`, and the ξ
rule (ξ = 25 buckets per vertex, Sadykov et al. 2021, §6.3) for `.sppg`. A
step given as 0 or less takes the type's default: on `.graph` a `--steps` with
both at 0 or less gives the per-vertex steps, and with one of them above 0 the
other is 20 (first) or 50 (second). `--auto-steps` overrides `--steps`.

## ng sets

`N(v)` holds v itself, then its K-1 best neighbors, the depot and the sink
excepted. With K = 1 it still holds one neighbor, as K = 2. A set has at most
31 entries, v included: a larger K is cut to 31 silently, which is a weaker
relaxation than the one asked for, and `--write-ng` writes the sets so cut,
under the K asked for. For `.graph` the sets are the file's `n` lines, or,
without a neighbor in any, those of the k cheapest outgoing arcs with the
file's k, or 8 if k is 0; `--ng K` with K other than k builds them anew.
`--ng-metric` applies only to sets built by `--ng`, not to a file's own.

## Output

Results go to stdout; the banner, warnings and errors go to stderr. A solve
prints

```text
B-n45-k6-54                     sppcc  n=46    arcs=1980    theta=-1e-06  cost=-135225.000  paths=1    54.4ms
  0 17 24 17 36 17 24 17 36 10 36 17 24 17 36 17 24 45
```

`cost` is the reduced cost of the best path found and `paths` the number
returned, at most `--max-paths`. Only paths of reduced cost below θ are found,
so with none the line reads `cost=0.000 paths=0`, which does not mean the
optimum is 0, and the exit status is still 0. The line under it lists the best
path's vertices as the solver numbers them: for `.sppcc` and `.vrp` the depot
is split, so the path starts at the depot and ends at its copy, the last
vertex. The path need not be elementary: under ng-paths a vertex may return
once it has left the path's ng memory. `ms` is the wall clock of building and
solving.

`--stats` adds the solver's counters (buckets, labels created, dominance
checks, fixed buckets, eliminated arcs) and `--timing` the time of each phase;
its `sum` adds the phases, so with parallel labeling it counts the concurrent
forward and backward times twice. `--csv` prints a header and one row of 19
fields per instance instead.

A solve that stops an SCC at the label cap (`--max-scc-labels`,
`Options::max_scc_labels` in the library) is not exact, and the CLI then
prints a warning naming the instance file on stderr; the stdout format and the
exit status stay the same. Its cost can be too high, or no path found where
one exists.

## Exit status

1 on any failure the CLI detects: an unknown or malformed option, no path
given, a file that cannot be opened, read or solved, an output directory that
does not exist, or a malformed instance (see [Instance formats](formats.md)).
A file's failure is reported on stderr with its path, and the other files are
still solved. A failed write to stdout (a full disk, say) is reported on
stderr and is status 1 too, whatever was solved: results are missing.
Otherwise the status is 0, also when a directory holds no instance files and
for `--help` and `--version`. An unknown `--stage` only warns and uses
`exact`; a malformed `--steps` only warns and uses the defaults. Built with
libc++ (macOS), the CLI cannot tell a read error from the end of the file, so
one may go undetected.
