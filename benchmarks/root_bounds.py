#!/usr/bin/env python3
"""Root bounds of the rcspp instances, for the fixing and elimination study (#264).

The rcspp instances (`fetch_instances.sh`) are the root pricing problems of the
Solomon VRPTW ng-route column generation, captured at convergence. Branch-cut-
and-price fixes buckets and eliminates arcs there at the gap θ = UB − LB
(BG2021 eq. 16, with z* = 0):

- UB, the Solomon instance's optimal value, from `solomon_optima.csv`: the 56
  100-customer optima of CVRPLIB's VRPTW page ("VRPTW Instances – CVRPLIB",
  https://galgos.inf.puc-rio.br/cvrplib/en/vrptw/instances; the set is Solomon
  1987, doi:10.1287/opre.35.2.254), Euclidean distances truncated to one
  decimal, total distance.
- LB, the root LP value Σ π_i over the customers, recovered from the instance
  itself, since no LP values were logged with the dataset.

Recovery. Each arc's reduced cost is rc_ij = c_ij − (π_i + π_j)/2, the dual
split half on each end, and c_ij = ⌊10·d_ij⌋, the distance truncated to one
decimal and scaled by 10. The arc times of a `.graph` are t_ij = c_ij + σ_i,
σ_i ten times vertex i's service time (0 at the depot), so with the depot's
arcs σ_i = t_{i,n+1} − t_{0,i} and c_ij = t_ij − σ_i, without the Solomon
coordinates (vertex n+1 is the sink copy of the depot). Solomon's service
times are one value over the customers, which is checked. Then
π_i + π_j = 2 (c_ij − rc_ij) on every arc: a triangle of customer arcs fixes one
π, a breadth-first walk the rest, and **every arc's residual is checked**
(`InconsistentDuals` otherwise), as are LB ≤ UB and that the depot duals sum
to 0 (no fleet dual). LB = Σ_customers π_i / 10, in Solomon's units.

Excluded (Simon, 2026-12-09): at ng24, C204, R204 and RC204 were captured
before convergence (their optimal reduced cost is not 0, so Σ π_i bounds
nothing: C204 gives LB 602.2 > UB 588.1), and R208 timed out in every mode.

Output, one row per instance and ng: `instance,ng,ub,lb,gap,gap_pct,theta`,
gap = UB − LB, gap_pct its share of UB in %, and theta = 10·gap, the gap in the
instances' cost units, which `bgspprc-solve --fix` and `--eliminate` take. A
summary per ng (gap % min / median / max and the zero-gap count) goes to stderr.

Usage:
    python3 benchmarks/root_bounds.py [--instances DIR] [--optima CSV] [--out CSV]
"""

from __future__ import annotations

import argparse
import csv
import math
import statistics
import sys
from collections import defaultdict, deque
from pathlib import Path
from typing import NamedTuple

HERE = Path(__file__).resolve().parent

NG_SETS = ("ng8", "ng16", "ng24")

# (ng set, instance) rows left out, with why (#264).
EXCLUDED: dict[tuple[str, str], str] = {
    ("ng24", "C204"): "captured before convergence",
    ("ng24", "R204"): "captured before convergence",
    ("ng24", "RC204"): "captured before convergence",
    ("ng24", "R208"): "timed out in every mode",
}

# Residual allowed on π_i + π_j = 2 (c_ij − rc_ij), in the ×10 cost units: the
# reduced costs carry 6 decimals, and the walk adds their rounding up.
TOL = 1e-4


class InconsistentDuals(ValueError):
    """The instance admits no duals of the assumed form."""


class Arc(NamedTuple):
    tail: int
    head: int
    rc: float
    time: int


class Graph(NamedTuple):
    name: str
    n_vertices: int  # the depot 0, the customers, the sink n_vertices − 1
    arcs: list[Arc]


class Bound(NamedTuple):
    instance: str
    ng: str
    ub: float
    lb: float

    @property
    def gap(self) -> float:
        return self.ub - self.lb

    @property
    def gap_pct(self) -> float:
        return 100.0 * self.gap / self.ub

    @property
    def theta(self) -> float:
        return 10.0 * self.gap


def read_graph(path: Path) -> Graph:
    """The vertices and arcs of a `.graph` file (`p NAME V E NG`, `v`, `e` lines)."""
    name = path.stem
    n = 0
    arcs: list[Arc] = []
    with path.open() as f:
        for line in f:
            t = line.split()
            if not t:
                continue
            if t[0] == "p":
                name = t[1]
            elif t[0] == "v":
                n = max(n, int(t[1]) + 1)
            elif t[0] == "e":
                arcs.append(Arc(int(t[2]), int(t[3]), float(t[4]), int(t[5])))
    if n < 3 or not arcs:
        raise InconsistentDuals(f"{path}: no vertices or no arcs")
    return Graph(name, n, arcs)


def service_offset(g: Graph) -> int:
    """σ, ten times the customers' service time: t_{i,sink} − t_{0,i}, one value over them."""
    sink = g.n_vertices - 1
    time = {(a.tail, a.head): a.time for a in g.arcs}
    offsets = {
        time[(i, sink)] - time[(0, i)]
        for i in range(1, sink)
        if (0, i) in time and (i, sink) in time
    }
    if len(offsets) != 1:
        raise InconsistentDuals(
            f"{g.name}: the customers' service offsets are {sorted(offsets)}, not one value"
        )
    return offsets.pop()


def recover_duals(g: Graph) -> list[float]:
    """π per vertex from π_i + π_j = 2 (c_ij − rc_ij), every arc's residual checked."""
    sigma = service_offset(g)
    sink = g.n_vertices - 1
    rhs: dict[tuple[int, int], float] = {}
    adj: dict[int, list[int]] = defaultdict(list)
    for a in g.arcs:
        c = a.time - (sigma if a.tail != 0 else 0)
        rhs[(a.tail, a.head)] = 2.0 * (c - a.rc)
        adj[a.tail].append(a.head)
        adj[a.head].append(a.tail)

    def s(i: int, j: int) -> float:
        return rhs[(i, j)] if (i, j) in rhs else rhs[(j, i)]

    # An odd cycle fixes the π on it: on a triangle i, j, k,
    # π_i = (s_ij + s_ik − s_jk) / 2.
    customers = set(range(1, sink))
    start: tuple[int, int, int] | None = None
    for i, j in rhs:
        if i not in customers or j not in customers:
            continue
        k = next(
            (k for k in adj[i] if k in customers and k != j and ((j, k) in rhs or (k, j) in rhs)),
            None,
        )
        if k is not None:
            start = (i, j, k)
            break
    if start is None:
        raise InconsistentDuals(f"{g.name}: no triangle of customer arcs to fix the duals")
    i, j, k = start
    pi: dict[int, float] = {i: (s(i, j) + s(i, k) - s(j, k)) / 2.0}
    queue = deque([i])
    while queue:
        u = queue.popleft()
        for v in adj[u]:
            if v not in pi:
                pi[v] = s(u, v) - pi[u]
                queue.append(v)
    if len(pi) != g.n_vertices:
        missing = sorted(set(range(g.n_vertices)) - pi.keys())
        raise InconsistentDuals(f"{g.name}: no arc reaches vertices {missing[:5]}")

    worst = max(rhs.items(), key=lambda kv: abs(pi[kv[0][0]] + pi[kv[0][1]] - kv[1]))
    (wi, wj), ws = worst
    residual = abs(pi[wi] + pi[wj] - ws)
    if residual > TOL:
        raise InconsistentDuals(
            f"{g.name}: arc ({wi}, {wj}) has residual {residual:.6g}: its reduced cost is not "
            "c − (π_i + π_j)/2 with c = ⌊10·d⌋"
        )
    if abs(pi[0] + pi[sink]) > TOL:
        raise InconsistentDuals(
            f"{g.name}: the depot duals sum to {pi[0] + pi[sink]:.6g}, not 0 (a fleet dual)"
        )
    return [pi[v] for v in range(g.n_vertices)]


def root_lb(g: Graph) -> float:
    """LB = Σ_customers π_i / 10, in the Solomon units of the optima."""
    pi = recover_duals(g)
    return sum(pi[1:-1]) / 10.0


def read_optima(path: Path) -> dict[str, float]:
    with path.open(newline="") as f:
        return {row["instance"]: float(row["ub"]) for row in csv.DictReader(f)}


def bound(g: Graph, ng: str, ub: float) -> Bound:
    """The instance's bounds; LB above UB (beyond rounding) is an error."""
    # To 4 decimals, the walk's rounding: LB is a sum of halves of one-decimal
    # values less 6-decimal reduced costs.
    lb = round(root_lb(g), 4)
    if lb > ub + TOL:
        raise InconsistentDuals(f"{g.name} {ng}: LB {lb:.4f} > UB {ub}")
    # LB at UB to rounding is a zero gap, never a negative one, which would fix the optimum.
    return Bound(g.name, ng, ub, min(lb, ub))


def compute(instances: Path, optima: dict[str, float]) -> list[Bound]:
    rows: list[Bound] = []
    for ng in NG_SETS:
        files = sorted((instances / ng).glob("*.graph"))
        if not files:
            raise FileNotFoundError(f"{instances / ng}: no .graph files (fetch_instances.sh)")
        for path in files:
            g = read_graph(path)
            if (ng, g.name) in EXCLUDED:
                continue
            if g.name not in optima:
                raise KeyError(f"{g.name}: no optimum in the optima CSV")
            rows.append(bound(g, ng, optima[g.name]))
    return rows


def write_csv(rows: list[Bound], out: Path) -> None:
    with out.open("w", newline="") as f:
        w = csv.writer(f, lineterminator="\n")
        w.writerow(["instance", "ng", "ub", "lb", "gap", "gap_pct", "theta"])
        for b in rows:
            w.writerow(
                [
                    b.instance,
                    b.ng.removeprefix("ng"),
                    f"{b.ub:.1f}",
                    f"{b.lb:.4f}",
                    f"{b.gap:.4f}",
                    f"{b.gap_pct:.3f}",
                    f"{b.theta:.3f}",
                ]
            )


def summary(rows: list[Bound]) -> str:
    """Per ng: instances, gap % min / median / max, and the zero-gap count."""
    lines = ["| ng | instances | min | median | max | zero gap |", "|---|---:|---:|---:|---:|---:|"]
    for ng in NG_SETS:
        gaps = [b.gap_pct for b in rows if b.ng == ng]
        if not gaps:
            continue
        zero = sum(1 for b in rows if b.ng == ng and math.isclose(b.gap, 0.0, abs_tol=5e-5))
        lines.append(
            f"| {ng.removeprefix('ng')} | {len(gaps)} | {min(gaps):.2f} | "
            f"{statistics.median(gaps):.2f} | {max(gaps):.2f} | {zero} |"
        )
    return "\n".join(lines)


def main(argv: list[str] | None = None) -> int:
    p = argparse.ArgumentParser(description=__doc__.splitlines()[0] if __doc__ else None)
    p.add_argument("--instances", type=Path, default=HERE / "instances" / "rcspp")
    p.add_argument("--optima", type=Path, default=HERE / "solomon_optima.csv")
    p.add_argument("--out", type=Path, default=HERE / "root_bounds.csv")
    args = p.parse_args(argv)
    try:
        rows = compute(args.instances, read_optima(args.optima))
    except (InconsistentDuals, KeyError, FileNotFoundError) as e:
        print(f"root_bounds: {e}", file=sys.stderr)
        return 1
    write_csv(rows, args.out)
    for (ng, name), why in sorted(EXCLUDED.items()):
        print(f"excluded: {name} {ng}: {why}", file=sys.stderr)
    print(summary(rows), file=sys.stderr)
    return 0


if __name__ == "__main__":
    sys.exit(main())
