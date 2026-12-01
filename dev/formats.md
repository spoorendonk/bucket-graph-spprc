# Instance formats

The grammar of the four file types `bgspprc-solve` reads, told apart by
extension; the docs site's quick reference has a line on each. Every format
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
`CAPACITY`, `NODE_COORD_SECTION` (`id x y`, Euclidean distance, not rounded),
`DEMAND_SECTION` (`id d`), `DEPOT_SECTION` (`id`) and `PROFIT_SECTION`
(`id p`), ids from 1. Arc (i, j) costs d(i, j) - p(j), and into the sink, a
copy of the depot, d(i, depot) - p(depot). Edge weights and time windows are
not read.

For `.sppcc` and `.vrp` an arc consumes the demand of its head, and an arc
into the sink none; file id i is solver vertex i-1, and the depot's copy, the
sink, is the last vertex. Both need every keyword and section named above,
`NAME` excepted, with one value per node and per id, one capacity and one
depot; other keywords, and the data under them, are skipped, and so is all
after `EOF`. The multi-capacity (`MULTICAP`) variants are refused.

## `.graph`

DIMACS-like Solomon RCSPP instances, with `c` comment lines. `p name n m k`
(k the ng size); `v id a b d Q` a vertex's time window, demand and capacity;
`e id from to cost time` an arc, whose demand is `d` of its head; `n v w ...`
v's ng set. The `p` line comes first, with one `v` line per vertex and m `e`
lines (ids 0 to m-1) after it, and at most one `n` line per vertex. Ids from
0; vertex 0 is the source and n-1 the sink. Resources: capacity and time.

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

## Malformed files

A file is refused, with its path and the reason on stderr and exit status 1,
when a field is missing, extra, not a (finite) number or outside double's
range (1e999, 1e-400), when arc costs overflow it, when an id is out of range
or given twice, when a section is missing or incomplete, or when records are
not as many as the file says. The other files on the command line are still
solved.
