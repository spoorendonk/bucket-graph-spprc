#!/usr/bin/env python3
"""The groups of VRPSolver's pricing files that the results page shows.

    python3 benchmarks/group_pricing.py ROWS.csv --data PKG --manifest DIR/files.json \\
        > benchmarks/vrpsolver/groups.csv

ROWS.csv is `run_pricing_comparison.py`'s merged CSV of the arm `t1-sym-grid`,
PKG the package of files as shared and DIR that run's directory. The rows per
file and the files are private, so this writes groups alone: by the memory type
of a file's rank-1 cuts and their number, each file in one group. Times are as
`compute_means.py` has them, and a ratio is VRPSolver's time over bgspprc's.
"""

from __future__ import annotations

import argparse
import csv
import json
import statistics
import sys
from pathlib import Path

from compute_means import SHIFT, Row, arithmetic_mean, quartiles, shifted_geomean

BANDS = ((200, "1–200"), (400, "201–400"), (sys.maxsize, "over 400"))
COLUMNS = (
    "group,files,bgspprc_sgm_s,bgspprc_mean_s,bgspprc_max_s,vrpsolver_sgm_s,vrpsolver_mean_s,"
    "ratio,ratio_q1,ratio_q3,ratio_solve,peak_mib_median,peak_mib_max"
)


def group_of(memory: str, cuts: int) -> str:
    if cuts == 0:
        return "no cuts"
    if memory not in ("vertex", "arc"):
        raise ValueError(f"cuts of memory type {memory}")
    return f"{memory}, " + next(name for most, name in BANDS if cuts <= most)


def order() -> list[str]:
    return ["no cuts", *(f"{m}, {name}" for m in ("vertex", "arc") for _, name in BANDS)]


def group_row(name: str, rows: list[Row], theirs: list[float]) -> list[str]:
    ours = [float(r["time_s"]) for r in rows]
    solve = [float(r["solve_s"]) for r in rows]

    def ratios(times: list[float]) -> list[float]:
        return [(b + SHIFT) / (a + SHIFT) for a, b in zip(times, theirs, strict=True)]

    q1, _, q3 = quartiles(ratios(ours))
    peak = [float(r["peak_kib"]) / 1024 for r in rows]
    values = [
        shifted_geomean(ours, SHIFT),
        arithmetic_mean(ours),
        max(ours),
        shifted_geomean(theirs, SHIFT),
        arithmetic_mean(theirs),
        shifted_geomean(ratios(ours), 0.0),
        q1,
        q3,
        shifted_geomean(ratios(solve), 0.0),
    ]
    memory = [f"{statistics.median(peak):.0f}", f"{max(peak):.0f}"]
    return [name, str(len(rows)), *(f"{v:.4f}" for v in values), *memory]


def table(rows: dict[str, Row], entries: dict[str, Row], theirs: dict[str, float]) -> list[Row]:
    """The CSV's rows. ValueError unless every file of the manifest is solved."""
    if rows.keys() != entries.keys():
        raise ValueError(f"{len(rows)} rows for {len(entries)} files")
    if bad := sum(r["status"] != "OK" or not r["cost"] for r in rows.values()):
        raise ValueError(f"{bad} files not solved")
    groups: dict[str, list[str]] = {name: [] for name in order()}
    for stem, e in entries.items():
        groups[group_of(e["memory"], int(e["cuts"]))].append(stem)
    lines = [("all", list(entries)), *((k, v) for k, v in groups.items() if v)]
    return [
        dict(
            zip(
                COLUMNS.split(","),
                group_row(name, [rows[s] for s in stems], [theirs[s] for s in stems]),
                strict=True,
            )
        )
        for name, stems in lines
    ]


def main(argv: list[str] | None = None) -> int:
    assert __doc__ is not None
    ap = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    ap.add_argument("rows", type=Path, metavar="ROWS.csv")
    ap.add_argument("--data", type=Path, required=True, metavar="PKG")
    ap.add_argument("--manifest", type=Path, required=True, metavar="FILES.json")
    args = ap.parse_args(argv)
    entries = {Path(e["name"]).stem: e for e in json.loads(args.manifest.read_text())}
    theirs = {
        stem: float(
            json.loads((args.data / "instances" / e["name"]).read_text())["reference"][
                "time_seconds"
            ]
        )
        for stem, e in entries.items()
    }
    with open(args.rows, newline="") as f:
        rows = {r["instance"]: r for r in csv.DictReader(f)}
    try:
        lines = table(rows, entries, theirs)
    except ValueError as e:
        print(f"error: {e}", file=sys.stderr)
        return 1
    w = csv.DictWriter(sys.stdout, COLUMNS.split(","), lineterminator="\n")
    w.writeheader()
    w.writerows(lines)
    return 0


if __name__ == "__main__":
    sys.exit(main())
