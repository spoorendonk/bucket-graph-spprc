#!/usr/bin/env python3
"""Convert PathWyse text instances to `.sppg`, and check tours against them.

Written for the prize-collecting RCESPP instances of Basso, Minoli and Salani
(Zenodo, doi:10.5281/zenodo.22097942, #319) from PathWyse's documentation of
its format (https://idea.idsia.ch/pathwyse/documentation/INSTANCE/) and the
files alone; PathWyse's source was not read for it.

Usage:
    python3 benchmarks/pathwyse_to_sppg.py convert [--main cap|nodelim|both|binding]
        --outdir DIR FILE...
    python3 benchmarks/pathwyse_to_sppg.py check --results PC_results.csv DIR

`convert` writes DIR/<name>.sppg for each FILE, its basename as the name.
`check` converts every instance named in the results file (from DIR), with
each choice of main resource, writes and reads back the `.sppg`, and walks
each published tour through it: the tour has to be elementary, feasible and
cost its `objective` exactly. It exits 1 on any that does not.

What the documentation leaves open is read as #305 found it, and as the 83
published tours bear out:

- An undirected edge (`DIRECTED : 0`, each listed once) gives two arcs, which
  share its cost and its `EDGE_CONSUMPTION`.
- Without `DESTINATION` the origin is copied as the sink, vertex `SIZE`; an
  arc into the origin goes to the copy instead. No arc leaves the sink or
  enters the source.
- `CAP`: a node's consumption is taken on the arc into it, bounded by
  `RES_BOUND`; the origin's is the source's start, and the copy takes none.
- `NODELIM`: counts the nodes of a path, both ends included: the source
  starts at 1 and every arc adds 1, up to `RES_BOUND`'s upper bound.
- `TW`: arc (i, j) consumes the service time at i, its `NODE_CONSUMPTION`,
  plus its `EDGE_CONSUMPTION`, and arrival at j is max(a_j, t_i + s_i + d_ij),
  which must not pass b_j (`RES_NODE_BOUND` j a_j b_j). A node without one,
  the origin and its copy here, takes `RES_BOUND`'s window, or else [0, H]
  with H past the latest arrival any arc allows, so that it never binds.

Every resource is disposable (`k d ...`). The chosen main resource or
resources come first, the rest after them in RES_ID order (`SideResources`);
`--main cap` (the default) takes the first CAP resource, `nodelim` the node
limit, `both` the two as two main resources, CAP first. `binding` takes the
two as well, and puts first the one that allows fewer nodes on a path (#334),
since a bidirectional solve splits main resource 0 at its midpoint: the node
limit when its bound is below `cap_nodes`, CAP's bound less the origin's
consumption over the other nodes' mean consumption, plus the origin and,
where it is copied as the sink, its copy; CAP first otherwise, as `both`.
Anything else the format allows (`NODE_COST`, `TIME`, a lower bound on a CAP
or NODELIM resource, bounds per node on one, `CYCLIC` other than 1 without a
`DESTINATION`, a `KEY : value` line this module does not know) is refused
rather than guessed.
"""

from __future__ import annotations

import argparse
import csv
import itertools
import sys
from dataclasses import dataclass, field
from pathlib import Path
from typing import TypeVar

MAIN_CHOICES = ("cap", "nodelim", "both", "binding")
_LISTS = (
    "RES_TYPE",
    "RES_BOUND",
    "RES_NODE_BOUND",
    "EDGE_COST",
    "NODE_COST",
    "EDGE_CONSUMPTION",
    "NODE_CONSUMPTION",
)
_TYPES = ("CAP", "NODELIM", "TW")
_ATOMS = frozenset(
    (
        "NAME",
        "COMMENT",
        "TYPE",
        "SIZE",
        "DIRECTED",
        "CYCLIC",
        "RESOURCES",
        "RES_NAMES",
        "ORIGIN",
        "DESTINATION",
    )
)
K = TypeVar("K")


class FormatError(ValueError):
    """A file this converter cannot read, or will not guess at."""


@dataclass
class PwInstance:
    """A PathWyse instance as its file states it, ids as in the file."""

    name: str
    size: int
    directed: bool
    origin: int
    destination: int | None
    res_types: list[str]
    res_bound: dict[int, tuple[int, int]]
    node_bound: dict[tuple[int, int], tuple[int, int]]
    edge_cost: dict[tuple[int, int], int]
    node_cons: dict[tuple[int, int], int]
    edge_cons: dict[tuple[int, int, int], int]


@dataclass
class Sppg:
    """An `.sppg` instance: windows per vertex and resource, arcs."""

    n_vertices: int
    source: int
    sink: int
    n_main: int
    lb: list[list[int]] = field(default_factory=list)
    ub: list[list[int]] = field(default_factory=list)
    arcs: list[tuple[int, int, int, list[int]]] = field(default_factory=list)
    comments: list[str] = field(default_factory=list)

    @property
    def n_resources(self) -> int:
        return len(self.lb)


def _ints(fields: list[str], n: int, lineno: int, section: str) -> list[int]:
    if len(fields) != n:
        raise FormatError(f"line {lineno}: {section} expects {n} integers")
    try:
        return [int(x) for x in fields]
    except ValueError:
        raise FormatError(f"line {lineno}: {section}: not an integer") from None


def _put(table: dict[K, int], key: K, value: int, lineno: int, section: str) -> None:
    if key in table:
        raise FormatError(f"line {lineno}: {section}: second row for {key}")
    table[key] = value


def parse_pathwyse(text: str, name: str = "") -> PwInstance:
    """Read a PathWyse text instance; raise FormatError on what it refuses."""
    atoms: dict[str, str] = {}
    rows: dict[str, list[tuple[int, list[str]]]] = {}
    section: str | None = None
    for lineno, raw in enumerate(text.splitlines(), start=1):
        line = raw.strip()
        if not line:
            continue
        if section is not None:
            if line == "END":
                section = None
            else:
                rows[section].append((lineno, line.split()))
            continue
        if line == "EOF":
            break
        if ":" in line:
            key, _, value = line.partition(":")
            if key.strip() not in _ATOMS:
                raise FormatError(f"line {lineno}: {key.strip()} is not converted")
            atoms[key.strip()] = value.strip()
        elif line in _LISTS:
            if line in rows:
                raise FormatError(f"line {lineno}: second {line} section")
            section = line
            rows[line] = []
        else:
            raise FormatError(f"line {lineno}: unknown section {line!r}")
    if section is not None:
        raise FormatError(f"{section} has no END")
    if rows.get("NODE_COST"):
        raise FormatError("NODE_COST is not converted")

    def atom_int(key: str, default: int | None = None) -> int:
        if key not in atoms:
            if default is None:
                raise FormatError(f"missing {key}")
            return default
        try:
            return int(atoms[key])
        except ValueError:
            raise FormatError(f"{key}: not an integer") from None

    size = atom_int("SIZE")
    n_res = atom_int("RESOURCES")
    if size < 2 or n_res < 1:
        raise FormatError("SIZE must be at least 2 and RESOURCES at least 1")
    directed = atom_int("DIRECTED")
    if directed not in (0, 1):
        raise FormatError("DIRECTED must be 0 or 1")
    names = atoms.get("RES_NAMES", "").split()
    if names != [str(r) for r in range(n_res)]:
        raise FormatError("RES_NAMES must list 0 .. RESOURCES-1")
    origin = atom_int("ORIGIN", 0)
    destination = atom_int("DESTINATION") if "DESTINATION" in atoms else None
    # The origin's copy as the sink closes the path into a tour.
    if atom_int("CYCLIC", 1) != 1 and destination in (None, origin):
        raise FormatError("CYCLIC other than 1 without a DESTINATION is not converted")

    def node(v: int, lineno: int) -> int:
        if not 0 <= v < size:
            raise FormatError(f"line {lineno}: node {v} out of range")
        return v

    def res(r: int, lineno: int) -> int:
        if not 0 <= r < n_res:
            raise FormatError(f"line {lineno}: resource {r} out of range")
        return r

    node(origin, 0)
    if destination is not None:
        node(destination, 0)

    types: dict[int, str] = {}
    for lineno, f in rows.get("RES_TYPE", []):
        if len(f) != 2:
            raise FormatError(f"line {lineno}: RES_TYPE expects RES_ID TYPE")
        r = res(_ints(f[:1], 1, lineno, "RES_TYPE")[0], lineno)
        if f[1] not in _TYPES:
            raise FormatError(f"line {lineno}: resource type {f[1]} is not converted")
        if r in types:
            raise FormatError(f"line {lineno}: RES_TYPE: second row for {r}")
        types[r] = f[1]
    if len(types) != n_res:
        raise FormatError("RES_TYPE must give every resource a type")

    res_bound: dict[int, tuple[int, int]] = {}
    for lineno, f in rows.get("RES_BOUND", []):
        r, lo, hi = _ints(f, 3, lineno, "RES_BOUND")
        if res(r, lineno) in res_bound:
            raise FormatError(f"line {lineno}: RES_BOUND: second row for {r}")
        res_bound[r] = (lo, hi)
    node_bound: dict[tuple[int, int], tuple[int, int]] = {}
    for lineno, f in rows.get("RES_NODE_BOUND", []):
        r, v, lo, hi = _ints(f, 4, lineno, "RES_NODE_BOUND")
        rv = (res(r, lineno), node(v, lineno))
        if rv in node_bound:
            raise FormatError(f"line {lineno}: RES_NODE_BOUND: second row for {rv}")
        node_bound[rv] = (lo, hi)
    edge_cost: dict[tuple[int, int], int] = {}
    for lineno, f in rows.get("EDGE_COST", []):
        i, j, c = _ints(f, 3, lineno, "EDGE_COST")
        _put(edge_cost, (node(i, lineno), node(j, lineno)), c, lineno, "EDGE_COST")
    node_cons: dict[tuple[int, int], int] = {}
    for lineno, f in rows.get("NODE_CONSUMPTION", []):
        r, v, q = _ints(f, 3, lineno, "NODE_CONSUMPTION")
        _put(node_cons, (res(r, lineno), node(v, lineno)), q, lineno, "NODE_CONSUMPTION")
    edge_cons: dict[tuple[int, int, int], int] = {}
    for lineno, f in rows.get("EDGE_CONSUMPTION", []):
        r, i, j, q = _ints(f, 4, lineno, "EDGE_CONSUMPTION")
        key3 = (res(r, lineno), node(i, lineno), node(j, lineno))
        _put(edge_cons, key3, q, lineno, "EDGE_CONSUMPTION")
        # An undirected edge has no direction: its row may name it either way,
        # but only once.
        if (i, j) not in edge_cost and (directed or (j, i) not in edge_cost):
            raise FormatError(f"line {lineno}: EDGE_CONSUMPTION of an edge with no EDGE_COST")
        if not directed and i != j and (key3[0], key3[2], key3[1]) in edge_cons:
            raise FormatError(f"line {lineno}: EDGE_CONSUMPTION: edge {i} {j} listed both ways")

    if not directed:
        for i, j in edge_cost:
            if i != j and (j, i) in edge_cost:
                raise FormatError(f"undirected edge {i} {j} listed both ways")

    return PwInstance(
        name=name or atoms.get("NAME", ""),
        size=size,
        directed=bool(directed),
        origin=origin,
        destination=destination,
        res_types=[types[r] for r in range(n_res)],
        res_bound=res_bound,
        node_bound=node_bound,
        edge_cost=edge_cost,
        node_cons=node_cons,
        edge_cons=edge_cons,
    )


def cap_nodes(pw: PwInstance, r: int) -> float:
    """About how many nodes a path holds under CAP resource r alone, counted as
    NODELIM counts them (both ends): its bound less the origin's consumption,
    over the mean consumption of the other nodes, plus the origin, plus the
    origin's copy as the sink where there is one. `inf` where they consume
    nothing."""
    if r not in pw.res_bound:
        raise FormatError(f"resource {r} (CAP) has no RES_BOUND")
    copy = pw.destination is None or pw.destination == pw.origin
    others = [pw.node_cons.get((r, v), 0) for v in range(pw.size) if v != pw.origin]
    mean = sum(others) / len(others)
    if mean <= 0:
        return float("inf")
    room = pw.res_bound[r][1] - pw.node_cons.get((r, pw.origin), 0)
    return room / mean + 1 + (1 if copy else 0)


def _resource_order(pw: PwInstance, main: str) -> tuple[list[int], int]:
    """The RES_IDs in `.sppg` order, and how many of them are main."""
    caps = [r for r, t in enumerate(pw.res_types) if t == "CAP"]
    limits = [r for r, t in enumerate(pw.res_types) if t == "NODELIM"]
    if main not in MAIN_CHOICES:
        raise FormatError(f"--main must be one of {', '.join(MAIN_CHOICES)}")
    if main in ("cap", "both", "binding") and not caps:
        raise FormatError(f"--main {main}: the instance has no CAP resource")
    if main in ("nodelim", "both", "binding") and len(limits) != 1:
        raise FormatError(f"--main {main}: the instance needs one NODELIM resource")
    if main == "binding":
        if limits[0] not in pw.res_bound:
            raise FormatError(f"resource {limits[0]} (NODELIM) has no RES_BOUND")
        # Resource 0 is the one a bidirectional solve splits at its midpoint:
        # put first the one that allows fewer nodes, CAP 0 on a tie.
        nodelim_first = pw.res_bound[limits[0]][1] < cap_nodes(pw, caps[0])
        main = "nodelim-cap" if nodelim_first else "both"
    first = {
        "cap": caps[:1],
        "nodelim": limits,
        "both": caps[:1] + limits,
        "nodelim-cap": limits + caps[:1],
    }[main]
    rest = [r for r in range(len(pw.res_types)) if r not in first]
    return first + rest, len(first)


def to_sppg(pw: PwInstance, main: str = "cap") -> Sppg:
    """The `.sppg` instance of a PathWyse one, by the rules in the module doc."""
    order, n_main = _resource_order(pw, main)
    copy = pw.destination is None or pw.destination == pw.origin
    n = pw.size + 1 if copy else pw.size
    source = pw.origin
    sink = pw.size if copy else pw.destination
    assert sink is not None

    def original(v: int) -> int:
        return pw.origin if copy and v == sink else v

    # Arcs in sppg ids, each with the file's (i, j) it came from.
    pairs: list[tuple[int, int, int, int]] = []
    for i, j in sorted(pw.edge_cost):
        for a, b in ((i, j),) if pw.directed else ((i, j), (j, i)):
            if a == b:
                continue
            u, v = a, (sink if copy and b == pw.origin else b)
            if v == source or u == sink:
                continue
            pairs.append((u, v, a, b))
    pairs.sort()

    def edge(r: int, a: int, b: int) -> int:
        if (r, a, b) in pw.edge_cons:
            return pw.edge_cons[(r, a, b)]
        return 0 if pw.directed else pw.edge_cons.get((r, b, a), 0)

    cons: list[list[int]] = []
    lbs: list[list[int]] = []
    ubs: list[list[int]] = []
    for r in order:
        kind = pw.res_types[r]
        per_node = [k for k in pw.node_bound if k[0] == r]
        lo, hi = pw.res_bound.get(r, (0, 0))
        if kind in ("CAP", "NODELIM"):
            if r not in pw.res_bound:
                raise FormatError(f"resource {r} ({kind}) has no RES_BOUND")
            if lo != 0 or per_node:
                raise FormatError(f"resource {r} ({kind}): only an upper bound is converted")
            if any(k[0] == r for k in pw.edge_cons):
                raise FormatError(f"resource {r} ({kind}) has EDGE_CONSUMPTION")
        if kind == "CAP":
            start = pw.node_cons.get((r, pw.origin), 0)
            if start > hi:
                raise FormatError(f"resource {r}: the origin's consumption passes its bound")
            row = [0 if copy and v == sink else pw.node_cons.get((r, b), 0) for _, v, _, b in pairs]
            lb = [0] * n
            ub = [hi] * n
            lb[source] = start
        elif kind == "NODELIM":
            if any(k[0] == r for k in pw.node_cons):
                raise FormatError(f"resource {r} (NODELIM) has NODE_CONSUMPTION")
            row = [1] * len(pairs)
            lb = [0] * n
            ub = [hi] * n
            lb[source] = 1
        else:  # TW
            row = [pw.node_cons.get((r, a), 0) + edge(r, a, b) for _, _, a, b in pairs]
            bounds: list[tuple[int, int] | None] = [
                pw.node_bound.get((r, original(v))) for v in range(n)
            ]
            if r in pw.res_bound:
                default = pw.res_bound[r]
            else:
                if any(b is None for v, b in enumerate(bounds) if v not in (source, sink)):
                    raise FormatError(f"resource {r} (TW): a node has no window")
                # Past every arrival: an arc from a node with a window arrives
                # by its ub plus the arc, one from the source (starting at 0)
                # by the arc alone.
                latest = 0
                for (u, v, _, _), q in zip(pairs, row, strict=True):
                    bu = bounds[u]
                    start_u = bu[1] if bu is not None and u != source else 0
                    bv = bounds[v]
                    latest = max(latest, start_u + q, bv[1] if bv is not None else 0)
                default = (0, latest)
            lb = [(b if b is not None else default)[0] for b in bounds]
            ub = [(b if b is not None else default)[1] for b in bounds]
        cons.append(row)
        lbs.append(lb)
        ubs.append(ub)

    arcs = [
        (
            u,
            v,
            pw.edge_cost[(a, b)] if (a, b) in pw.edge_cost else pw.edge_cost[(b, a)],
            [cons[k][idx] for k in range(len(order))],
        )
        for idx, (u, v, a, b) in enumerate(pairs)
    ]
    names = [f"{pw.res_types[r]} {r}" for r in order]
    comments = [
        f"{pw.name}: converted by benchmarks/pathwyse_to_sppg.py --main {main}",
        f"resources (PathWyse RES_ID): {', '.join(names)}; main: {n_main}",
    ]
    return Sppg(n, source, sink, n_main, lbs, ubs, arcs, comments)


def write_sppg(s: Sppg) -> str:
    """The `.sppg` v1 text of an instance (cli/sppg_io.h's grammar)."""
    out = [f"c {c}" for c in s.comments]
    out.append(f"p sppg 1 {s.n_vertices} {len(s.arcs)} {s.n_resources} {s.n_main}")
    out.append(f"t {s.source} {s.sink}")
    out.append("k" + " d" * s.n_resources)
    for v in range(s.n_vertices):
        bounds = " ".join(f"{s.lb[r][v]} {s.ub[r][v]}" for r in range(s.n_resources))
        out.append(f"w {v} {bounds}")
    for u, v, c, q in s.arcs:
        out.append(f"a {u} {v} {c} " + " ".join(str(x) for x in q))
    return "\n".join(out) + "\n"


def read_sppg(text: str) -> Sppg:
    """Read back what write_sppg writes: integer data, every window given."""
    s: Sppg | None = None
    for raw in text.splitlines():
        f = raw.split()
        if not f or f[0] == "c":
            continue
        if f[0] == "p":
            n, _, n_res, n_main = (int(x) for x in f[3:7])
            s = Sppg(
                n, 0, 0, n_main, [[0] * n for _ in range(n_res)], [[0] * n for _ in range(n_res)]
            )
            continue
        if s is None:
            raise FormatError("no p line first")
        if f[0] == "t":
            s.source, s.sink = int(f[1]), int(f[2])
        elif f[0] == "k":
            if any(x != "d" for x in f[1:]):
                raise FormatError("only disposable resources are read back")
        elif f[0] == "w":
            v = int(f[1])
            for r in range(s.n_resources):
                s.lb[r][v], s.ub[r][v] = int(f[2 + 2 * r]), int(f[3 + 2 * r])
        elif f[0] == "a":
            s.arcs.append((int(f[1]), int(f[2]), int(f[3]), [int(x) for x in f[4:]]))
        else:
            raise FormatError(f"unknown tag {f[0]}")
    if s is None:
        raise FormatError("no p line")
    return s


def walk(s: Sppg, path: list[int]) -> int:
    """The cost of a source-sink path, which must be elementary and feasible.

    The forward extension of bgspprc's resources: q_j = max(lb_j, q_i + d_ij)
    and q_j <= ub_j, starting from the source's lb.
    """
    if len(path) < 2 or path[0] != s.source or path[-1] != s.sink:
        raise ValueError("the path must run from the source to the sink")
    if len(set(path)) != len(path):
        raise ValueError("the path is not elementary")
    by_ends: dict[tuple[int, int], tuple[int, list[int]]] = {}
    for u, v, c, q in s.arcs:
        if (u, v) in by_ends:
            raise ValueError(f"parallel arcs {u} {v}")
        by_ends[(u, v)] = (c, q)
    q_now = [s.lb[r][s.source] for r in range(s.n_resources)]
    cost = 0
    for u, v in itertools.pairwise(path):
        if (u, v) not in by_ends:
            raise ValueError(f"no arc {u} {v}")
        c, q = by_ends[(u, v)]
        cost += c
        for r in range(s.n_resources):
            q_now[r] = max(s.lb[r][v], q_now[r] + q[r])
            if q_now[r] > s.ub[r][v]:
                raise ValueError(f"resource {r} passes its bound at vertex {v}")
    return cost


def check(results: Path, directory: Path) -> int:
    """Walk every published tour; return how many failed (0: all passed)."""
    failed = 0
    checked = 0
    with results.open(newline="") as fh:
        for row in csv.DictReader(fh):
            tour = row.get("tour", "").split()
            if not tour:
                continue
            pw = parse_pathwyse((directory / row["instance"]).read_text(), row["instance"])
            expected = int(row["objective"])
            for main in MAIN_CHOICES:
                s = read_sppg(write_sppg(to_sppg(pw, main)))
                try:
                    cost = walk(s, [int(v) for v in tour])
                except ValueError as e:
                    print(f"FAIL {row['instance']} --main {main}: {e}", file=sys.stderr)
                    failed += 1
                    continue
                if cost != expected:
                    print(
                        f"FAIL {row['instance']} --main {main}: cost {cost}, published {expected}",
                        file=sys.stderr,
                    )
                    failed += 1
            checked += 1
    print(f"{checked} published tours walked, {failed} failures")
    return failed


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    sub = parser.add_subparsers(dest="command", required=True)
    conv = sub.add_parser("convert", help="write DIR/<name>.sppg for each FILE")
    conv.add_argument("--main", choices=MAIN_CHOICES, default="cap")
    conv.add_argument("--outdir", type=Path, required=True)
    conv.add_argument("files", nargs="+", type=Path)
    chk = sub.add_parser("check", help="walk the published tours")
    chk.add_argument("--results", type=Path, required=True)
    chk.add_argument("directory", type=Path)
    args = parser.parse_args(argv)
    if args.command == "check":
        return 1 if check(args.results, args.directory) else 0
    args.outdir.mkdir(parents=True, exist_ok=True)
    for path in args.files:
        try:
            s = to_sppg(parse_pathwyse(path.read_text(), path.name), args.main)
        except FormatError as e:
            print(f"{path}: {e}", file=sys.stderr)
            return 1
        (args.outdir / f"{path.name}.sppg").write_text(write_sppg(s))
    return 0


if __name__ == "__main__":
    sys.exit(main())
