# Options

`bgspprc-solve` solves instance files and prints one result line per file
([Quick reference](quickref.md) has the output and exit status).
`build/bgspprc-solve-nosimd` is the same solver with the SIMD loops off.
`bgspprc-solve --help` prints every option and its default:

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
  --mono          Use mono solver (default: bidir, but mono with a warning
                  where an arc consumes a negative amount of the first main
                  resource)
  --symmetric     Label forward only and join the labels with their own
                  reverses (default: off, forward and backward); same best
                  cost. Takes .sppcc and .vrp, and refuses a file that is
                  not symmetric, one whose distance from i to j is not the
                  one from j to i. A route may come back as its reverse. Not
                  with --mono, --acyclic-steps, --eliminate-label-based,
                  --balance-midpoint or a --mid-frac other than 0 and 0.5
  --arrival-join-bound  With --symmetric, have the join pass over a label at
                  once where no label it could join is cheap enough (default:
                  on); same paths
  --no-arrival-join-bound  Walk the buckets it could join in instead; the last
                  of the two given wins
  --stage STAGE   heuristic1|heuristic2|exact (default: exact; an unknown
                  STAGE warns and runs exact)
  --ng K          ng-neighborhood size, at most 31: a larger K is cut to 31,
                  but not in a build on the global ng set (its banner says
                  "ng set"), where K may be up to the vertex count; K = 1
                  builds the sets of K = 2 (default: 0/off for
                  sppcc/vrp/sppg; from file for graph, or 8 without one;
                  0 disables)
  --dynamic-ng    Grow the ng sets until the best path is elementary: after a
                  solve whose best path has a cycle v ... v, add v to the ng
                  set of every vertex inside it, and solve again (default:
                  off). An elementary best path is the elementary optimum;
                  a stop with a cycle (a set past 31 entries outside a
                  global ng set build, or a limit below) warns that the
                  cost is a lower bound. Prints the rounds, the entries
                  added and why it stopped
  --dynamic-ng-paths N  Grow the sets of --dynamic-ng by the cycles of the N
                  cheapest paths of each round (default: 100), or of those
                  --max-paths returns where they are more: same optimum from
                  fewer rounds. --max-paths still sets how many are returned.
                  0 turns it off: by those --max-paths returns alone, at its
                  default the best one
  --dynamic-ng-rounds N  Stop --dynamic-ng after N solves (default: no limit)
  --dynamic-ng-seconds S  Start no --dynamic-ng round after S seconds
                  (default: no limit)
  --dynamic-ng-cutoff  Solve each --dynamic-ng round at a theta just above
                  the cheapest elementary path known, from a heuristic solve
                  first and from the rounds: the same optimum from fewer
                  labels, but no path costing more than that one, which
                  --max-paths other than 1 may miss (default: off). It is
                  --completion-prune that makes the labels fewer
  --ng-metric M   distance|cost: how --ng K ranks neighbors (default: cost;
                  distance needs coordinates or a distance matrix: sppcc, vrp)
  --steps S1,S2   Bucket step sizes; one <= 0 takes its default, and a
                  malformed S1,S2 warns and takes both (default: the xi
                  rule, or beside one given 10,1 for sppcc/vrp and, for
                  graph, 50 for time and 20 for capacity; up to v0.2.0
                  --steps 10,1 for sppcc/vrp and --auto-steps for graph)
  --first-resource R  time|capacity: which of a .graph's two resources is the
                  first (default: time; up to v0.2.0 capacity). The first is
                  the one the bidir search splits on, and S1 is its step;
                  also the order --write-sppg writes. Costs do not depend on
                  it; no other type has both
  --xi X          Derive steps from xi = X buckets per vertex, about
                  sqrt(X) per main resource on a 2D grid (default: 100); not
                  with --steps or --auto-steps
  --auto-steps    Use per-vertex auto-computed steps (overrides --steps)
  --acyclic-steps  First step just under the least first-resource use of an
                  arc off the depot, so no bucket cycle forms and each
                  bucket is swept once, or with --balance-midpoint once a
                  step of it (default: off); the second step is --steps
                  0,S2's or the xi rule's; not with a first step or
                  --auto-steps
  --no-jump-arcs  Disable jump arcs (for ablation studies); elimination then
                  keeps the arcs they would stand in for. Only --eliminate
                  makes jump arcs, so this changes its elimination and the
                  second solve, never the first solve nor --fix alone
  --max-paths N   Number of paths to return (0=all, 1=best; default: 1)
  --max-built-paths N  Build and return only the N cheapest of the paths
                  --max-paths keeps, so give --max-paths 0 or more than N
                  (default: 0, all). Not with --enumerate
  --prune-to-built-paths  Prune the join and the sort to --max-built-paths N
                  too (default: on); does nothing without that option. Same
                  paths in the same order, from fewer candidates
                  (--stats: n_path_candidates)
  --no-prune-to-built-paths  Turn that off: the join and the sort run over
                  every path found; the last of the two given wins
  --max-join-candidates N  Joins a solve gathers before it keeps only the
                  cheapest (0: no bound; default: 16777216, 0.67 GB). Same
                  paths with --max-paths or --max-built-paths above 0.
                  Without either, a solve past it returns the 65536
                  cheapest paths (N, if smaller; up to twice that in
                  symmetric mode), and a warning on stderr says so. Not read
                  by --enumerate
  --theta T       Pricing threshold theta (default: -1e-6); cost=0.000
                  paths=0 means no path below it
  --max-scc-labels N  Label cap per SCC (default: 500000); a solve it cuts is
                  not exact, and a warning on stderr says so. A second one
                  says when no cap would do: the best path repeats a
                  negative cycle that consumes no resource
  --max-label-mib N  Stop labelling once the label pools hold N MiB (default:
                  no cap); the grid and the join come on top. A solve it
                  cuts returns the paths found so far, is not exact, and a
                  "memory limit" warning on stderr says so
  --shared-join-bound  Prune the join's chunks by one shared bound (default:
                  each by its own); same paths. Does nothing with
                  --max-paths 0 (unless --max-built-paths is given and
                  prunes, as by default), --mono or one thread
  --side-join-bound  Have the join skip a backward bucket none of whose labels
                  the resources outside the grid let a forward label join;
                  same paths, faster where such a resource refuses most joins
                  (default: on, off with --mono or --symmetric)
  --no-side-join-bound  Turn that off; the last of the two given wins
  --arrival-prune  Keep a forward label past the midpoint only if a backward
                  label with room for its load, not just any at the next
                  vertex, could complete it under the cutoff; same best cost,
                  fewer labels; only with --no-parallel-bidir or one thread,
                  where it turns --cross-join's default off, in --enumerate
                  too; no effect with --mono or --symmetric
  --join-skip-extended  Have the join pass only once, not once per arc,
                  over the extended labels at the head of a bucket; same
                  paths as with --no-cross-join alone; no effect with --mono
                  or --cross-join, whose default it turns off
  --cross-join    In an exact bidirectional solve or enumeration, make no fw
                  label past the midpoint and join the one below it across
                  the arc; same best cost, fewer labels; with --max-paths
                  other than 1 the other paths may differ. Not with --mono,
                  --join-dominance or --balance-midpoint (default: on, off
                  with those, with --join-skip-extended, and with
                  --arrival-prune as said there)
  --no-cross-join  Make those labels and join them; the last of the two given
                  wins
  --mid-frac F    Fix the bidir midpoint at fraction F in (0, 1) of the first
                  main resource's range (default: 0.5), or with 0 start it
                  in the middle and move it between exact solves (not
                  with --balance-midpoint), the default up to v0.2.0;
                  F > 0 not with --mono
  --balance-midpoint  In an exact bidirectional solve, choose the midpoint
                  while labelling: fw and bw advance towards each other in
                  steps, the one with less work first, until they meet
                  (default: off); same best cost (--stats: midpoint).
                  --mid-frac then sets only the midpoint of a heuristic
                  --stage and of enumeration, and 0 no longer moves it.
                  Not with --mono or --symmetric
  --eager-dominance  Check a new label against every bucket of its vertex,
                  not only its own, and take out the labels it dominates
                  there, so labels past the midpoint reach the join
                  filtered (default: on with two main resources, off with
                  one)
  --no-eager-dominance  Turn eager dominance off with two main resources too;
                  the last of the two given wins
  --join-dominance  Without eager dominance, check the fw labels past the
                  midpoint against their vertex's other buckets just before
                  the join, which skips the dominated ones (default: off);
                  same best cost (--stats: n_join_dominated). No effect with
                  --mono or a heuristic --stage
  --completion-prune  Drop each label whose cost plus completion bound
                  reaches --theta, in every mode and --stage and at any
                  --threads (default: on); same best cost in an exact solve,
                  fewer labels when --theta is close to it
  --no-completion-prune  Keep those labels, but in --enumerate; the last of
                  the two given wins
  --early-completion-prune  Test that bound before a label is built too, from
                  its parent's cost and the arc's (default: on); fewer labels
                  built (--stats: n_labels_created), same paths from an exact
                  solve; with --balance-midpoint, or --mid-frac 0 in a
                  second solve, perhaps others beside the best, with
                  --bucket-arcs perhaps others the list allows. No effect with
                  --no-completion-prune or --enumerate
  --no-early-completion-prune  Test it only once a label is built; the last of
                  the two given wins
  --completion-from-backward  Where a bidirectional solve labels backward first
                  (--threads 1), take the forward labels' bound from the
                  backward labels (default: on); fewer forward labels, same
                  paths from an exact solve but as --early-completion-prune
                  says. No effect with --mono, --symmetric,
                  --balance-midpoint, --no-completion-prune or --enumerate
  --no-completion-from-backward  Take it from the arcs alone; the last of the
                  two given wins
  --scan-index-from N  In an exact solve without rank-1 cuts, keep the labels of
                  a bucket of N or more a second time, by the size of the ng
                  set, to find sooner what dominates a new label (default: 64;
                  0: never); same labels and paths, but with
                  --balance-midpoint, or --mid-frac 0 in a second solve,
                  perhaps other labels, and other paths beside the best; about
                  twice the memory for the label columns (--stats:
                  label_column_bytes), up to about 24% on the peak of the
                  process where measured
  --drop-below-midpoint  In an exact bidirectional solve, drop each bw label
                  below the midpoint when it is made, as no join needs it
                  (default: on with two main resources, off with one); same
                  best cost, fewer dominance checks where time windows bind.
                  A solve cut by a label or memory cap may return a costlier
                  path with it. No effect with --mono, --symmetric,
                  --balance-midpoint, --mid-frac 0, a heuristic --stage or
                  --enumerate
  --no-drop-below-midpoint  Keep those labels with two main resources too; the
                  last of the two given wins
  --ng-reachability  With --ng, let dominance count a customer a label can no
                  longer reach, within the main resources' windows, as
                  visited by it (default: off); same best cost, fewer labels
                  where the windows bind. No effect with a heuristic --stage
                  or --enumerate
  --release-dominated  Give a label dominated before it was extended back to
                  the label pool for reuse (default: on); same results,
                  fewer label slots (--stats: n_label_slots)
  --no-release-dominated  Keep those labels in the pool instead; the last of
                  the two given wins
  --shrink-label-columns  Trim a bucket's label columns at compaction when
                  they hold less than half their room (default: on); same
                  results, less column memory (--stats: label_column_bytes)
  --no-shrink-label-columns  Keep the columns' room instead; the last of the
                  two given wins
  --release-parents  With --release-dominated, also give back a dominated
                  label that was extended once it has no child left in a
                  bucket, and its parents in turn (default: on); same
                  results, fewer label slots. Ignored with
                  --no-release-dominated
  --no-release-parents  Keep extended dominated labels in the pool instead;
                  the last of the two given wins
  --grow-label-blocks  Give a bucket's first label block room for 8 labels
                  and double each next one up to 64 (default: on); same
                  results, usually smaller label pools (--stats:
                  label_pool_bytes)
  --no-grow-label-blocks  Give every label block room for 64 labels instead;
                  the last of the two given wins
  --concurrent-setup  Compute the fw and bw SCCs and completion bounds at
                  once (default: on); same results. No effect with --mono,
                  --no-parallel or --symmetric
  --no-concurrent-setup  Compute them one after the other instead; the last
                  of the two given wins
  --arc-costs-at-build  Lay the bucket arcs at the current costs, so the
                  first solve does not rewrite them (default: off); same
                  results
  --no-arc-costs-at-build  Lay them at the base costs instead, for the first
                  solve to rewrite; the last of the two given wins
  --scc-c-best    After each SCC, update the dominance bounds of its own
                  buckets only (default: on); same results
  --no-scc-c-best  Walk every bucket of its vertices instead, slow with many
                  buckets a vertex; the last of the two given wins
  --skip-batch-sorts  Sort the labels one extension makes only where their order
                  matters (default: on); same results but for the order of
                  ties. No effect with a heuristic --stage or in enumeration
  --no-skip-batch-sorts  Always sort them, by bucket and by cost within one;
                  the last of the two given wins
  --fix G         After the solve, fix buckets at gap G, then solve again at
                  the same costs and theta, and print the times, the fixed
                  buckets (count and share, and those closed to forward and
                  to backward labels), the jump arcs (always 0: fixing adds
                  none) and the second solve's cost and labels (default:
                  off). G is the cutoff on a path's reduced cost,
                  UB - LB + min(0, z) (Sadykov et al. (2021), eq. 16);
                  exact stage only.
                  check=ok says both best costs agree, none that neither
                  solve found a path: give --theta above the optimum to
                  compare them
  --eliminate G   Likewise, but eliminate bucket arcs at gap G, and print the
                  eliminated arcs and the jump arcs added, as counts and as
                  shares of the bucket arcs before. With --fix too, at the
                  same G, it fixes first, then eliminates, then solves again
  --eliminate-label-based  With --eliminate, eliminate arcs from the labels
                  rather than from the completion bounds
  --enumerate     With --fix or --eliminate and --max-paths 0, then enumerate
                  the paths below G, under the label caps
  --stats         Print solve statistics after each instance
  --csv           Machine-readable CSV output: a header, then a row per
                  instance; ms times the construction, build and solve,
                  solve_ms the solve alone
  --timing        Print phase timing breakdown (ignored with --csv): the
                  solver's construction, steps and build, then the solve's
                  phases, whose sum counts parallel fw and bw labeling twice.
                  setup holds the completion bounds, completion what follows
                  labeling before the join
  --parallel      Use the parallel executor (the default)
  --no-parallel   Use the sequential executor
  --no-parallel-bidir  Label fw and bw in turn (default: at once)
  --threads N     Use at most N threads, the calling one included (default:
                  one per CPU); N = 1 is --no-parallel, and N >= 2 runs
                  on a pool of N - 1 workers, where parallel bidir compacts
                  labels on at most 2
  --write-sppg DIR  Write each instance to DIR/<stem>.sppg instead of solving
  --write-ng DIR    With --ng K: write each .sppcc/.vrp's ng sets to
                    DIR/<stem>.ng<K>.csv (PathWyse's form) instead of solving
  --write-path DIR  Also write each solve's best path to DIR/<stem>.path: a
                    comment on whether a vertex repeats and whether the solve
                    was exact, its cost, and its vertices as the instance file
                    numbers them (the sink of a .sppcc or .vrp is its depot).
                    No path found writes nothing; a file is never overwritten
```
<!-- help:end -->

A build with `-DBGSPPRC_R1C_WORDS="1;2"` also reads VRPSolver's pricing
problems (`.json`, with rank-1 cuts), and its `--help` goes on with their
options: `--write-routes DIR`, `--bucket-arcs` and `--file-step`. There
`--symmetric` takes a `.json` too, one whose every arc has an arc back at the
same reduced cost. With `--bucket-arcs` it solves a different relaxation, whose
optimum may differ
([grammar and options](https://github.com/spoorendonk/bucket-graph-spprc/blob/main/dev/formats.md#json)).

## Instance formats

- `.sppcc`: spprclib's TSPLIB-like capacity SPPRC ([grammar](https://github.com/spoorendonk/bucket-graph-spprc/blob/main/dev/formats.md#sppcc)).
- `.vrp`: CVRP pricing with Roberti's profits, at `EUC_2D` distances rounded to the nearest integer ([grammar](https://github.com/spoorendonk/bucket-graph-spprc/blob/main/dev/formats.md#vrp)).
- `.graph`: DIMACS-like Solomon RCSPP, time and capacity, with ng sets ([grammar](https://github.com/spoorendonk/bucket-graph-spprc/blob/main/dev/formats.md#graph)).
- `.sppg`: spp-graph's general format ([grammar](https://github.com/spoorendonk/bucket-graph-spprc/blob/main/cli/sppg_io.h)).
