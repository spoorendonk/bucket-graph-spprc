#!/usr/bin/env python3
"""Compare the bgspprc.csv consensus with the reference ng-optima tables.

For each instance and ng size, the consensus is the cost every solver mode that
finished within the timeout agrees on (to 3 decimals; a disagreement between
modes is an error, which check_consistency.py covers too). This compares it
with the tables under `benchmarks/instances/` and reports every difference: a
value that differs, an instance only the consensus has, and one only the table
has (counted apart, as unsolved here; they leave the exit status at 0). It
writes nothing. The tables are rcspp-dataset's, which
fetch_instances.sh downloads, and new values go to the dataset through the hub,
not into a copy here:

  spprclib  spprclib/optimal-ng<k>.csv
  rcspp     rcspp/ng<k>/optimal-ng<k>.csv (bgspprc.csv's sets ng8, ng16, ng24)
  roberti   roberti/optimal-ng<k>.csv

The dataset lists a value only when two different searches agree on it, so an
instance one mode solved alone is reported as only in the consensus. A value
is the cheapest path's cost whatever its sign (rcspp-dataset#6), and a solve at
the default theta that finds no path below 0 says only that it is 0 or more:
such a consensus (every agreeing row with `paths` 0) matches any table value of
0 or more.

roberti's tables are not from bgspprc.csv: its roberti rows are on unrounded
distances, and the reader rounds them since #303. They are the consensus of an
untimed reference run on rounded distances (two modes, para_bidir_vec and
bidir_vec, 120 s), recorded on #303: `--bg THAT_CSV --sets roberti`. Until
bgspprc.csv's roberti rows are rerun, the default leaves roberti out.

Usage:
    python3 benchmarks/gen_optimal_ng.py            # spprclib and rcspp (exit 1 on a difference)
    python3 benchmarks/gen_optimal_ng.py --bg RUN.csv --sets roberti   # one set from a run
"""

from __future__ import annotations

import argparse
import csv
import re
import sys
from collections import defaultdict
from pathlib import Path

ROOT = Path(__file__).resolve().parent
SETS = ["spprclib", "rcspp", "roberti"]
# roberti only on request until bgspprc.csv's roberti rows are on rounded
# distances (#303).
DEFAULT_SETS = ["spprclib", "rcspp"]
NGS = ["8", "16", "24"]
# cost is written to 3 decimals in bgspprc.csv; agree on that quantum.
QUANT = 3
# bgspprc.csv names an rcspp row's set by its directory, rcspp/ng<k>.
RCSPP_SET = re.compile(r"ng[0-9]+")


def set_of(row: dict[str, str]) -> str | None:
    """The set of a bgspprc.csv row, or None for one of no set here."""
    if RCSPP_SET.fullmatch(row["set"]):
        return "rcspp"
    return row["set"] if row["set"] in SETS else None


def table_path(s: str, ng: str) -> Path:
    if s == "rcspp":
        return ROOT / "instances" / "rcspp" / f"ng{ng}" / f"optimal-ng{ng}.csv"
    return ROOT / "instances" / s / f"optimal-ng{ng}.csv"


def consensus(
    bg_path: Path, sets: list[str]
) -> tuple[dict[tuple[str, str], dict[str, float]], set[tuple[str, str, str]]]:
    """(set, ng) -> {instance: optimal} from the agreed cost across solved modes,
    for the sets given, and the (set, ng, instance) whose every agreeing row
    found no path (`paths` 0, cost 0).

    Raises on a genuine cross-mode disagreement (a correctness red flag —
    check_consistency.py covers this, but we re-assert it here)."""
    seen: dict[tuple[str, str, str], set[float]] = defaultdict(set)
    found: set[tuple[str, str, str]] = set()
    with open(bg_path) as f:
        for r in csv.DictReader(f):
            if (s := set_of(r)) in sets and r["status"] == "OK" and r["cost"]:
                key = (s, r["ng"], r["instance"])
                seen[key].add(round(float(r["cost"]), QUANT))
                if r.get("paths") != "0":
                    found.add(key)

    out: dict[tuple[str, str], dict[str, float]] = defaultdict(dict)
    conflicts: list[tuple[str, str, str, list[float]]] = []
    for (s, ng, inst), vals in seen.items():
        if len(vals) > 1:
            conflicts.append((s, ng, inst, sorted(vals)))
            continue
        out[(s, ng)][inst] = vals.pop()
    if conflicts:
        for s, ng, inst, costs in conflicts:
            print(f"CONFLICT {s} ng{ng} {inst}: modes disagree {costs}", file=sys.stderr)
        raise SystemExit(f"{len(conflicts)} cross-mode cost conflict(s); run check_consistency.py")
    return out, seen.keys() - found


def read_table(path: Path) -> dict[str, float]:
    """{instance: optimal} of a table, past its `#` comment lines."""
    with open(path) as f:
        rows = csv.DictReader(line for line in f if not line.startswith("#"))
        return {r["instance"]: float(r["optimal"]) for r in rows}


def differences(
    ours: dict[str, float], table: dict[str, float], no_path: frozenset[str] = frozenset()
) -> tuple[list[str], list[str]]:
    """Where the consensus and the table differ: one line per instance of a
    value the table lacks or has otherwise, and the instances only the table
    has (none of the CSV's modes solved them, so there is nothing to send).
    An instance in no_path, where no mode found a path below 0, agrees with a
    table value of 0 or more, and is no value to send where the table has none:
    it shows only that the value is 0 or more."""
    differ, unsolved = [], []
    for inst in sorted(ours.keys() | table.keys()):
        if inst in no_path and inst not in table:
            continue
        if inst not in table:
            differ.append(f"{inst}: {ours[inst]:.{QUANT}f}, not in the table")
        elif inst not in ours:
            unsolved.append(inst)
        elif inst in no_path and round(table[inst], QUANT) >= 0:
            continue
        elif round(ours[inst] - table[inst], QUANT) != 0:
            differ.append(f"{inst}: {ours[inst]:.{QUANT}f}, the table has {table[inst]:.{QUANT}f}")
    return differ, unsolved


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n", 1)[0])
    ap.add_argument("--bg", default=str(ROOT / "bgspprc.csv"))
    ap.add_argument(
        "--sets",
        nargs="+",
        choices=SETS,
        default=DEFAULT_SETS,
        help="the sets to compare (default: spprclib rcspp)",
    )
    args = ap.parse_args()

    cons, no_path = consensus(Path(args.bg), args.sets)
    differ = False
    for s in args.sets:
        for ng in NGS:
            path = table_path(s, ng)
            if not path.exists():
                print(f"{path}: not found, run fetch_instances.sh", file=sys.stderr)
                return 2
            none_found = frozenset(i for (s2, ng2, i) in no_path if (s2, ng2) == (s, ng))
            diff, unsolved = differences(cons.get((s, ng), {}), read_table(path), none_found)
            differ = differ or bool(diff)
            print(f"  {s:9} ng{ng:<2} {len(diff):2} differences, {len(unsolved):2} unsolved here")
            for line in diff:
                print(f"    {line}")
    if differ:
        print(
            "the consensus differs from the tables: check the values (a value one mode alone"
            " gives is weaker evidence than the dataset's two searches) and send them to the hub",
            file=sys.stderr,
        )
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
