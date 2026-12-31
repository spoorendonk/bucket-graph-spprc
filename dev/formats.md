# Instance formats

The grammar of the four file types `bgspprc-solve` reads, told apart by
extension, and of a fifth, `.json`, for which it has to be configured; the
docs site's options page has a line on each of the four. Every format
but `.sppg` has one resource-0 capacity window of [0, Q] per vertex. Small
examples of each are under `tests/fixtures/`.

## `.sppcc`

TSPLIB-like capacity SPPRC instances (the spprclib set). `NAME`, `DIMENSION`,
`CAPACITY`, then `EDGE_WEIGHT_SECTION` (a full matrix), `NODE_WEIGHT_SECTION`
(one weight per node) and `DEMAND_SECTION` (`id demand`, ids from 1). Node 0
is the depot: the source, with a copy as vertex n for the sink. Arc (i, j)
costs d(i, j) + w(j), an arc into the sink d(i, 0), and an arc out of the
depot w(0) besides.

## `.vrp`

Capacity-only CVRP pricing with Roberti's data: `NAME`, `DIMENSION`,
`CAPACITY`, `NODE_COORD_SECTION` (`id x y`), `DEMAND_SECTION` (`id d`),
`DEPOT_SECTION` (`id`) and `PROFIT_SECTION` (`id p`), ids from 1. Arc (i, j)
costs d(i, j) - p(j), and into the sink, a copy of the depot,
d(i, depot) - p(depot). d is TSPLIB's `EUC_2D`, the Euclidean distance rounded
to the nearest integer (a half up), as cptp and the 2014 study of these files
(Jepsen, Petersen, Spoorendonk and Pisinger) read it (#303); the ng sets rank
by it too. bgspprc computes it in plain doubles, with no fused multiply-add on
any build (#316). That study also bounded the load from below; bgspprc does not, so
capacity is the only resource. Edge weights and time windows are not read.

For `.sppcc` and `.vrp` an arc consumes the demand of its head, and an arc
into the sink none; file id i is solver vertex i-1, and the depot's copy, the
sink, is the last vertex. Both need every keyword and section named above,
`NAME` excepted, with one value per node and per id, one capacity and one
depot; other keywords, and the data under them, are skipped, and so is all
after `EOF`. The multi-capacity (`MULTICAP`) variants are refused.

As read, no arc of the two is like its arc back, since it carries its head's
dual and demand. With `--symmetric` (#391, off by default) an arc and its arc
back both take the mean of their two costs and of their two demands, once the ng
sets are computed, and the sink joins the depot. Where the distances are
symmetric every route keeps its cost and its load; a file whose distances are
not is refused, with no tolerance. Routes are in the file's numbering.

## `.graph`

DIMACS-like Solomon RCSPP instances, with `c` comment lines. `p name n m k`
(k the ng size); `v id a b d Q` a vertex's time window, demand and capacity;
`e id from to cost time` an arc, whose demand is `d` of its head; `n v w ...`
v's ng set. The `p` line comes first, with one `v` line per vertex and m `e`
lines (ids 0 to m-1) after it, and at most one `n` line per vertex. Ids from
0; vertex 0 is the source and n-1 the sink. Resources: time and capacity, in
that order, or capacity first with `--first-resource capacity`; the file ranks
neither.

## `.sppg`

The general format of spp-graph, shared by the flowty pricers; the grammar is
in [`cli/sppg_io.h`](https://github.com/spoorendonk/bucket-graph-spprc/blob/main/cli/sppg_io.h).
Main windows must be finite, resources past the first two main ones are
enforced as ordinary resources (up to 8), and it carries no ng sets: `--ng K`
builds them from the K cheapest outgoing arcs. A file declaring more vertices
than its `w` lines and arc ends can account for is refused when the rest have
over 2^20 windows (vertices × resources, at least one per vertex), plus one
per `l` line.

`--write-sppg DIR` converts any of these to `.sppg` instead of solving.

`--symmetric` (#393, off by default) takes an `.sppg` whose routes cost and
consume the same as their reverses, and refuses any other with the reason. The
sink is the last vertex and not the source, no arc enters the source, leaves
the sink or joins the two, and there is at most one arc from a vertex to
another. Every resource
is disposable, with no negative consumption and one upper bound at all vertices,
and no lower bound above what the source starts with. Each arc has an arc back,
and the two may differ, in cost and in each consumption, by a difference of
vertex potentials, up to rounding (1e-9 relative): charging a dual or a demand
on the arc into a vertex is one. They are then averaged, and the source's start
is taken off the windows, so no route's cost or feasibility changes.

## `.json`

VRPSolver's pricing problems, `"format": "vrpsolver-pricing-2"` (#281), read
only by a build with `-DBGSPPRC_R1C_WORDS="1;2;..."`, the rank-1 cut state
widths to compile: a file takes the narrowest that holds its cuts, and is
refused when none does. One JSON object, with

- `num_customers` n, `source` 0, `sink` n+1, `capacity` Q, and `demand`, a
  list of n+2 integers, 0 at both ends;
- `ng`, n+2 lists: each customer's ng set, itself included (`--ng` is
  refused). `bgspprc-solve` refuses a set of more than 31, except in a
  `BGSPPRC_NG_WORDS=W` build on a file of at most 64·W vertices, which takes
  any size;
- `route_fixed_cost`, added to every route's cost (here on the arcs out of the
  source);
- `arcs`, an object of parallel lists: `tail`, `head` and `reduced_cost`. At
  most one arc joins an ordered pair, and none the source and the sink. Arc
  (i, j) consumes (d(i) + d(j)) / 2;
- `cuts`, a list of objects: `customers`, their integer `multipliers` over
  `denominator` (2 to 8), `penalty` (minus the dual, above 0), `memory_type`,
  `"vertex"` or `"arc"` and the same for all, and `memory`, vertices (the
  cut's customers among them) or positions in `arcs`. Along a route a cut's
  sum is reset by a move outside its memory (into a vertex, or over an arc),
  then grows by the head's multiplier, and the penalty is paid each time it
  reaches the denominator, which is taken off it.
- `bucket_arcs` (#288, optional), VRPSolver's bucket arcs after its own
  fixing: `step`, its bucket width (above 0 and finite), `num_buckets`, n+2
  counts of at least 1, and
  `buckets`, one list per arc of inclusive ranges `[first, last, ...]` of its
  tail's buckets, each in `[0, num_buckets[tail])`. A load r is in bucket
  `floor((r + 1e-6) / step)`.

Other fields are skipped. The bucket arcs, when the file has them, are read
and checked always, and used only with `--bucket-arcs` (which, like
`--file-step`, refuses a file without them): without it the arcs are whole,
so the optimum can be below one found with those bucket arcs. With it each
range becomes the interval of the loads, multiples of 1/2 in [0, Q], that
VRPSolver puts in it, up to Q when the range ends at the tail's last bucket,
forward at the arc's tail; backward, arc (i, j) takes the intervals of the
mirrored arc (m(j), m(i)), m swapping the source and the sink, as
[Q - hi, Q - lo] (none without such an arc). The engine keeps an arc in a
bucket that meets one of its intervals, in part too
(`BucketGraph::set_bucket_arc_filter`), and repairs what it drops as its own
elimination does, so the optimum lies between the whole arcs' and that of
the routes the lists allow at their exact loads. The join and warm labels are
not filtered. `--file-step` takes `step` as the first bucket step, where our
buckets are VRPSolver's forward. `--write-sppg` refuses
these files, and such a build also has `--write-routes DIR`, which writes the
routes returned to `DIR/<stem>.routes.json`; a directory's files so named are
not taken for instances.

`--symmetric` (#317, off by default) solves a `.json` in the library's symmetric
mode: one depot, the sink joined to the source, and forward labels joined with
their own reverses. Each depot arc then carries half of `route_fixed_cost`, and
the cuts' memories leave the depot out, where a sum is 0 or no longer read; no
route's cost changes. It refuses a file that is not symmetric, with no
tolerance: each arc (i, j) needs its arc back, the mirrored (m(j), m(i)), at
exactly its `reduced_cost`, and in each arc memory that holds it, the depot's
arcs aside. On whole arcs the optimum is the default mode's. The routes are in
the file's numbering, from 0 to n+1; a route and its reverse are one, returned
in one orientation. With `--bucket-arcs` a forward label's half may be read
backwards, so an arc keeps the buckets that meet its forward intervals or the
mirrored backward ones of its arc back; from a file the two are the same. Both
modes then keep every route the bucket arcs allow, but a bucket met in part
keeps the whole arc, and when the step does not divide the capacity the
mirrored buckets are not the backward ones: the two are different relaxations
and their optima may differ.
`--symmetric` is refused with `--mono`, `--acyclic-steps`,
`--eliminate-label-based`, `--balance-midpoint`, a `--mid-frac` other than 0
and 0.5, and with `.graph`, whose time windows make a route and its reverse
differ. `--arrival-join-bound` (#349, on
by default; `--no-arrival-join-bound` turns it off) spares the symmetric join
work and changes no route; without `--symmetric` it does nothing.

## Malformed files

A file is refused, with its path and the reason on stderr and exit status 1,
when a field is missing, extra, not a (finite) number or outside double's
range (1e999, 1e-400), when arc costs overflow it, when an id is out of range
or given twice, when a section is missing or incomplete, or when records are
not as many as the file says. The other files on the command line are still
solved.
