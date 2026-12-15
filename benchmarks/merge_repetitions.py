#!/usr/bin/env python3
"""Merge one solver's repeated benchmark runs into one CSV of medians.

The run scripts replace the row of a solve they repeat, so each repetition has
a CSV of its own. This reads the warm-up's and the repetitions' and writes one
with the same columns, which `compute_means.py` reads like any other:

  - A row that did not finish in the warm-up (a timeout, or the solver's own
    failure) was not repeated and stands as it is. Every other row must be in
    each repetition.
  - A row is solved if more than half of its repetitions finished (2 of 3).
    Each of its times is the median over the repetitions, an unfinished one
    counting as slower than any finished one, as the 120 s the tables give it
    is. `wall_s` is the median of what was measured.
  - A row that is not solved has no cost and no times, and the status of a
    repetition that did not finish: the solver's own failure, where some have
    one, before a timeout, whatever their order, as the pull labelling table
    leaves out the one and scores the other.
  - `peak_kib` is the highest of the row's runs, the warm-up among them.

It refuses, naming the row, runs whose costs differ by more than 0.001 or that
list another resource first (`first_resource`, where the CSVs have it), a row
some repetition lacks, and a failure of the scripts or from outside
(`script_failure`), which is to be run again, not scored. A run killed for
memory (137) is the solver's own failure, named on stderr.

Usage:
    python3 benchmarks/merge_repetitions.py --warmup W.csv --out M.csv R1.csv R2.csv R3.csv
"""

from __future__ import annotations

import argparse
import csv
import math
import sys
from pathlib import Path

from compute_means import Row, script_failure

KEYS = {
    "mode": ("instance", "set", "ng", "mode"),  # run_benchmarks.sh
    "algo": ("instance", "set", "ng", "algo", "parallel"),  # run_pathwyse.sh
}
# The CLI's step and second-solve times with --fix and --eliminate, which
# run_gap_study.py keeps, each a median of its own (#297).
TIMES = ("time_s", "solve_s", "setup_solve_s", "fix_ms", "elim_ms", "resolve_ms")
COST_TOLERANCE = 1e-3 + 1e-9  # costs printed to 0.001, and their difference's rounding
KILLED = "ERROR(137)"  # SIGKILL: the memory limit

Key = tuple[str, ...]


class MergeError(Exception):
    """The runs cannot be merged: the message names the row and why."""


def read_runs(path: Path) -> tuple[list[str], dict[Key, Row]]:
    """A run script's CSV: its columns, and its rows by their key."""
    with open(path) as f:
        reader = csv.DictReader(f)
        columns = list(reader.fieldnames or [])
        key = next((k for c, k in KEYS.items() if c in columns), None)
        if key is None:
            raise MergeError(f"{path}: neither run_benchmarks.sh's nor run_pathwyse.sh's columns")
        rows: dict[Key, Row] = {}
        for r in reader:
            k = tuple(r[c] for c in key)
            if k in rows:
                raise MergeError(f"{path}: two rows for {' '.join(k)}")
            rows[k] = r
    return columns, rows


def median_cell(cells: list[str]) -> str:
    """The median of an odd number of cells, as it was written; an empty cell
    counts as slower than every other."""
    return sorted(cells, key=lambda c: float(c) if c else math.inf)[len(cells) // 2]


def merge_row(name: str, warmup: Row, reps: list[Row]) -> Row:
    """One row out of a warm-up that finished and its repetitions."""
    finished = [r for r in reps if r["status"] == "OK"]
    costs = [float(r["cost"]) for r in (warmup, *finished)]
    if max(costs) - min(costs) > COST_TOLERANCE:
        raise MergeError(f"{name}: costs differ between runs: {min(costs)} to {max(costs)}")

    solved = 2 * len(finished) > len(reps)
    failed = [r for r in reps if r["status"] != "OK"]
    merged = dict(
        finished[0]
        if solved
        else min(failed, key=lambda r: (r["status"] == "TIMEOUT", r["status"]))
    )
    for c in TIMES:
        if c not in merged:
            continue
        # An older solver binary, or PathWyse without the patch, has no such
        # time: on every run, or the runs are not of one build.
        if len({bool(r[c]) for r in finished}) > 1:
            raise MergeError(f"{name}: {c} on some runs only")
        # An unfinished run has no time, in a cell that should say so.
        merged[c] = median_cell([r[c] if r["status"] == "OK" else "" for r in reps])

    walls = [r["wall_s"] for r in reps if r["wall_s"]]
    merged["wall_s"] = median_cell(walls) if len(walls) == len(reps) else ""
    peaks = [int(r["peak_kib"]) for r in (warmup, *reps) if r["peak_kib"]]
    merged["peak_kib"] = str(max(peaks)) if peaks else ""
    return merged


def merge(warmup_path: Path, rep_paths: list[Path]) -> tuple[list[str], list[Row]]:
    """The columns and the merged rows, in the warm-up's order."""
    if len(rep_paths) % 2 == 0:
        raise MergeError("the number of repetitions must be odd, for their median")
    columns, warmup = read_runs(warmup_path)
    if not {"status", "wall_s", "peak_kib"} <= set(columns):
        raise MergeError(f"{warmup_path}: no status, wall_s and peak_kib columns")
    reps: list[dict[Key, Row]] = []
    for p in rep_paths:
        rep_columns, rows = read_runs(p)
        if rep_columns != columns:
            raise MergeError(f"{p}: other columns than {warmup_path}")
        if extra := rows.keys() - warmup.keys():
            raise MergeError(f"{p}: {' '.join(min(extra))} is not in {warmup_path}")
        reps.append(rows)

    merged = []
    for k, w in warmup.items():
        name = " ".join(k)
        runs = [w, *(rows[k] for rows in reps if k in rows)]
        for r in runs:
            if script_failure(r["status"]):
                raise MergeError(f"{name}: {r['status']} is no result: run it again")
            if r["status"] == KILLED:
                print(f"killed (137, out of memory?): {name}", file=sys.stderr)
        if len(orders := {r.get("first_resource", "") for r in runs}) > 1:
            raise MergeError(f"{name}: first_resource differs between runs: {sorted(orders)}")
        if w["status"] != "OK":
            if len(runs) > 1:
                raise MergeError(f"{name}: repeated, though its warm-up is {w['status']}")
            merged.append(w)
            continue
        missing = [str(p) for p, rows in zip(rep_paths, reps, strict=True) if k not in rows]
        if missing:
            raise MergeError(f"{name}: not in {', '.join(missing)}")
        merged.append(merge_row(name, w, runs[1:]))
    return columns, merged


def write_rows(path: Path, columns: list[str], rows: list[Row]) -> None:
    """Write a CSV as the run scripts do, whole or not at all."""
    path.parent.mkdir(parents=True, exist_ok=True)
    tmp = path.with_name(path.name + ".tmp")
    with open(tmp, "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=columns, lineterminator="\n")
        w.writeheader()
        w.writerows(rows)
    tmp.replace(path)


def main() -> int:
    assert __doc__ is not None
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n", 1)[0])
    ap.add_argument("--warmup", type=Path, required=True, metavar="CSV")
    ap.add_argument("--out", type=Path, required=True, metavar="CSV")
    ap.add_argument("reps", type=Path, nargs="+", metavar="CSV", help="one per repetition")
    args = ap.parse_args()
    try:
        columns, rows = merge(args.warmup, args.reps)
    except (MergeError, OSError) as e:
        print(f"error: {e}", file=sys.stderr)
        return 1
    write_rows(args.out, columns, rows)
    return 0


if __name__ == "__main__":
    sys.exit(main())
