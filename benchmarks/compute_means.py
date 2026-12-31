#!/usr/bin/env python3
"""Compute the benchmark tables published in the README.

Reads the source CSVs directly and joins them in-memory — there are no
intermediate `comparison_*.csv` files. The joins reproduce the ones that
`run_comparison.sh` and `build_comparison_pathwyse.py` used to materialise:

  summary    the README's table until #156 (PathWyse 0.2.0, superseded): per
             (set, ng), bgspprc's and Pathwyse's sgm from the `pathwyse`
             join, their ratio with its paired-bootstrap 95% CI, bgspprc's
             faster / tied / slower instance counts and both solved counts.
  pathwyse   bgspprc.csv (mode=para_bidir_vec, set∈{spprclib,roberti})
             ⋈ pathwyse.csv (PathWyse 0.2.0, patched) on (instance, ng);
             sgm shift = 1 s. Also prints
             a bgspprc-vs-Pathwyse cost-agreement summary to stderr.
  rcspp      pathwyse-1.1.0/bgspprc.csv (mode=para_bidir_vec,
             set∈{ng8,ng24}) ⋈ pull_algo_runtimes.csv (`all_s`) on
             (instance, ng).
  pathwyse11 pathwyse-1.1.0/bgspprc.csv ⋈ pathwyse-1.1.0/pathwyse.csv on
             (instance, set, ng), set∈{spprclib,roberti,ng8,ng24}:
             bgspprc vs PathWyse 1.1.0 PWDefault and PWBucket
             per thread line (bidir_vec vs parallel=0, para_bidir_vec vs
             parallel=1, para_bidir_vec-t2 vs parallel=1), with each
             solver's threads, each PathWyse algorithm's time ratio to
             bgspprc and its spread. On the results page.
  pathwyse11-summary
             the README's table: pathwyse11's two-thread line (`t2`), one row
             per (set, ng), both PathWyse algorithms side by side.
  pathwyse11-profile
             pathwyse11's per-instance time ratios, unshifted: per cell and
             PathWyse algorithm, on how many instances it is at least 1/10 to
             10 times bgspprc's. On no page yet.
  rcspp-costs
             the untimed cost check on rcspp: bgspprc's rows at `--theta T`
             (`--theta-bg`) ⋈ PathWyse 1.1.0's (`--theta-pw`) on (instance,
             set, ng). Exits 1 where a cost differs or a row is missing.
  modes      bgspprc.csv per (set, ng, mode) — the 6-mode/SIMD ablation,
             bgspprc-only; on no page since #156.
  mode-ablation
             the ablation of labelling direction and SIMD (#378):
             run_mode_ablation.py's merged rows, the committed ones
             (mode-ablation/), one table per instance set. On the results page.
  gap-fix, gap-elim
             the bucket fixing (#279) and arc elimination (#265) studies:
             run_gap_study.py's merged rows, the committed ones (gap-study/)
             or those under `--gap DIR`, per (ng, gap, threads, arm), each
             time's geometric mean (shifted by GAP_SHIFT, and not), their ratios,
             the shares fixed, closed, eliminated or added (median and range,
             overall and per Solomon class), peak memory and the rows whose
             second solve's cost differs. run_gap_study.py's `report` prints
             them too.
  prize-collecting
             the prize-collecting family (#341): run_prize_collecting.py's
             merged rows under `--pc DIR`, bgspprc's growing ng sets (t2, par)
             against PathWyse 1.1.0's DSSR (PWBucket), both to a proven
             elementary optimum: instances proven at each limit and by class,
             the means over the rows both prove, a performance profile, peak
             memory, and every proven cost against the record's (exits 1
             where one differs). run_prize_collecting.py's `report` prints it.

`all` prints the published tables: pathwyse11 and rcspp.

Each row reports `sgm (s)` (shifted geometric mean, `exp(mean(log(t + s))) − s`,
with `s` = 0.01 s, or `--shift S`; 1 s in the superseded tables), at another
shift than 1 s `geo (s)` beside it (the geometric mean without a shift), in the
pull labelling and superseded tables `mean (s)` (arithmetic mean), and `solved` (count of instances
completed within the 120 s timeout). Timeouts substitute as 120 s in every mean
(never dropped). Where the PathWyse 1.1.0 CSVs have `peak_kib`, its two tables
add each solver's peak memory, over the instances every solver has it on.
A failed run (status `ERROR(rc)` or `UNPARSED`, of bgspprc or
PathWyse 1.1.0) and a bgspprc solve its label cap cut (`CAPPED`) are no
result: the row is left out of the table and named on stderr; except in the
pathwyse11 tables, where a solver's own failure (`solver_failure`: CAPPED, or
killed by a signal) counts as unsolved at 120 s. One instance, whose ng
relaxation has no finite optimum with the sets of these runs (`UNBOUNDED_NG`),
is left out of every table it would be in, with a footnote under the table,
unless some solver solved it. Each table is
printed as github-flavored markdown, as README.md and docs/results.md show it.

Usage:
    python3 benchmarks/compute_means.py [TABLE] [--rows] [--shift S]
    python3 benchmarks/compute_means.py rcspp-costs --theta-bg CSV... --theta-pw CSV...
    python3 benchmarks/compute_means.py gap-fix|gap-elim [--gap DIR]
    python3 benchmarks/compute_means.py prize-collecting --pc DIR [--pc-record CSV]
    python3 benchmarks/compute_means.py --check FILE...
    python3 benchmarks/compute_means.py --write FILE...

TABLE is one of the tables above or `all`, the default. `--rows` dumps the
per-row joined data as CSV (the spot-check replacement for the former
comparison_*.csv files) instead of the aggregate tables; it applies to the
`pathwyse`, `pathwyse11` and `rcspp` joins.

`--check` regenerates every block a FILE marks, between a line
`<!-- compute_means: NAME -->` and the next `<!-- compute_means: end -->`,
and every claim it marks inside a line of prose, between
`<!-- compute_means: NAME -->` and `<!-- compute_means: end -->` on that line,
and fails, with a diff, where the file shows something else; `--write`
rewrites them instead. A broken mark fails both. Besides the tables above, a
block `coverage` (the lines on rcspp instances a failed run cuts from the pull
labelling table, empty when none is) and the claims `pathwyse-claim`,
`pathwyse11-claim` and `pull-claim` (the README's ranges against PathWyse
0.2.0, PathWyse 1.1.0 and pull labelling), `pathwyse11-memory-claim` and
`pathwyse11-threads-claim` (the README's on peak memory, and on 30 threads
against two), `pathwyse11-agreement` (the results page's cost agreement) and
`pathwyse11-agreement-rcspp` (rcspp's, which the former leaves out). For the
elimination study the marks are `gap_elim_page`'s, for the fixing study
`gap_fix_page`'s. ctest runs
`--check` on README.md and docs/results.md.
"""

from __future__ import annotations

import argparse
import csv
import difflib
import math
import random
import re
import statistics
import sys
from collections import Counter, defaultdict
from collections.abc import Callable, Iterable
from functools import partial
from pathlib import Path
from typing import NamedTuple

# The source CSVs are here. Commit no joined CSV beside them: it goes stale when
# one of them is rerun.
ROOT = Path(__file__).resolve().parent

# A CSV row, or a joined row built from them: column -> cell.
Row = dict[str, str]

SET_ORDER = ["spprclib", "roberti", "rcspp"]
NG_ORDER = ["8", "24"]
MODE_ORDER = [
    "mono_base",
    "mono_vec",
    "bidir_base",
    "bidir_vec",
    "para_bidir_base",
    "para_bidir_vec",
]

# Map bgspprc.csv `set` field to display name. rcspp is binned per-ng under
# directory names ng8/ng16/ng24.
SET_DISPLAY = {"ng8": "rcspp", "ng16": "rcspp", "ng24": "rcspp"}

# The bgspprc mode used for both head-to-head comparisons: the default CLI
# build. It is not the fastest everywhere (mono leads on rcspp at every ng) —
# see the mode ablation table.
BG_MODE = "para_bidir_vec"
# The superseded PathWyse 0.2.0 comparison covers sppcc + vrp only: 0.2.0 builds
# its own ng sets, which are not a `.graph` file's. 1.1.0 reads them, so its
# tables take rcspp too (`pathwyse11_set`).
INCLUDED_SETS = {"spprclib", "roberti"}
# (set, instance) with no finite optimum in the ng relaxation when `--ng K`
# ranks neighbours by reduced cost, as every run here does (#345): the cycle
# 254 -> 258 -> 254 has negative cost, uses no capacity, and at ng 24, so at any
# smaller ng too, neither vertex is in the other's set. Its elementary problem,
# and the relaxation with sets ranked by distance, have an optimum: a row that a
# solver solved stays in (`split_unbounded`).
UNBOUNDED_NG = ("spprclib", "G-n262-k25-316")
RCSPP_NG_GROUPS = (8, 24)
# The rcspp join's time columns: bgspprc's, then the paper's `all_s`.
RCSPP_COLUMNS = ("bgspprc_s", "paper_all_s")
TIMEOUT = 120.0
# The shift of the pathwyse11 and rcspp tables' and claims' geometric means, in
# seconds, on the pages and --shift's default (#254): at ng 8 most solves of the
# PathWyse comparison take under 0.1 s, and 1 s flattens the differences between
# them. At any shift but OLD_SHIFT the tables show the geometric mean without a
# shift too.
SHIFT = 0.01
# The shift of the superseded tables (summary, pathwyse, modes).
OLD_SHIFT = 1.0
# Row statuses that are results: a solve, or a timeout (scored as unsolved at
# the time limit). ERROR(rc) and UNPARSED rows are failed runs, not timeouts:
# scoring one as a timeout would inflate that solver's times, so the tables
# leave its row out, loudly (`drop_failed`). They leave out a CAPPED row
# too: the label cap cut that solve, so it is neither exact nor out of time.
RESULT_STATUSES = {"OK", "TIMEOUT"}
# Exit statuses of a run stopped by a hangup, an interrupt or a termination:
# somebody stopped the benchmark, the solver did not fail.
OUTSIDE_SIGNALS = {129, 130, 143}


def bg_status(r: Row) -> str:
    """A bgspprc.csv row's status. A row from before the column (#157) reads
    OK when it has a cost and a time, else TIMEOUT: the runner then wrote a
    failed run like a timeout, so an old failure cannot be told apart."""
    return r.get("status") or ("OK" if r["cost"] and r["time_s"] else "TIMEOUT")


def drop_failed(
    rows: list[Row], solvers: tuple[str, ...], where: Callable[[Row], str]
) -> list[Row]:
    """The rows on which every solver's run has a result (`RESULT_STATUSES`), by
    its `<solver>_status` ('' is a CSV without the column, read as a result).
    Each row left out is named on stderr by `where(row)`, with every solver's
    status."""
    kept = []
    for r in rows:
        statuses = [(s, r[f"{s}_status"]) for s in solvers]
        if all(st in RESULT_STATUSES or st == "" for _, st in statuses):
            kept.append(r)
            continue
        listed = ", ".join(f"{s} {st}" for s, st in statuses)
        print(f"excluded (no result): {where(r)}: {listed}", file=sys.stderr)
    return kept


def split_unbounded(rows: list[Row], solved: Callable[[Row], bool]) -> tuple[list[Row], str]:
    """`rows` without those of `UNBOUNDED_NG`, at each ng where no row of it is
    `solved`, and the footnote that says so, to put after the table: '' when no
    row is left out. The rows stay in the CSVs and in the `--rows` dumps."""

    def own(r: Row) -> bool:
        return (r["set"], r["instance"]) == UNBOUNDED_NG

    out = {r["ng"] for r in rows if own(r)} - {r["ng"] for r in rows if own(r) and solved(r)}
    if not out:
        return rows, ""
    ngs = sorted(out, key=int)
    at = ngs[0] if len(ngs) == 1 else f"{', '.join(ngs[:-1])} and {ngs[-1]}"
    note = (
        f"\n\n{UNBOUNDED_NG[1]} is left out at ng {at}: with the ng sets of these runs, ranked by"
        "\nreduced cost, its ng-relaxation has no finite optimum for any solver to find. A cycle of"
        "\nnegative cost uses no capacity, and a path may repeat it without end."
    )
    return [r for r in rows if not (own(r) and r["ng"] in out)], note


def any_solved(*solvers: str) -> Callable[[Row], bool]:
    """Whether one of `solvers` solved a joined row: it has a time, and its
    status is a result (a capped solve's cost is no optimum)."""
    return lambda r: any(
        r[f"{s}_s"] != "" and r.get(f"{s}_status", "") in RESULT_STATUSES | {""} for s in solvers
    )


def shifted_geomean(values: list[float], shift: float) -> float:
    if not values:
        return float("nan")
    if min(values) + shift <= 0:
        return 0.0 - shift  # a time printed as 0: the limit (-shift would print -0.000)
    return math.exp(sum(math.log(v + shift) for v in values) / len(values)) - shift


def arithmetic_mean(values: list[float]) -> float:
    return sum(values) / len(values) if values else float("nan")


def classify(bg_cost: str, pw_cost: str, cost_scale: int) -> str:
    """Return bg_leq / bg_gt / bg_zero / '' for a row.

    Tolerance = max(1e-3, 100/cost_scale) covers the 3-decimal quantum used for
    `cost` in bgspprc.csv plus per-arc int-scaling rounding on the Pathwyse
    side. At cost_scale=1e6 this is 1e-3; at cost_scale=1e3 it widens to 0.1 to
    absorb scaled-rounding drift on instances with large raw arc costs."""
    if not bg_cost or not pw_cost:
        return ""
    bg, pw = float(bg_cost), float(pw_cost)
    if -1e-9 < bg < 1e-9:
        return "bg_zero"
    tol = max(1e-3, 100.0 / cost_scale)
    return "bg_leq" if bg <= pw + tol else "bg_gt"


def join_rcspp(
    bg_path: Path,
    paper_path: Path,
    ng_groups: tuple[int, ...] = RCSPP_NG_GROUPS,
    timeout: float = TIMEOUT,
) -> list[Row]:
    """bgspprc `para_bidir_vec` (rcspp sets) ⋈ paper `all_s` on (instance, ng).

    Pure join over existing data — no solver run. Cells that timed out on
    either side are `'TL'` and substitute as `timeout` seconds downstream;
    a failed bgspprc run is `'TL'` too, and its `bgspprc_status` tells it
    apart. Returns one dict per joined (instance, ng), sorted by (ng,
    instance)."""
    ng_set = set(ng_groups)

    # Paper all_s — mark >timeout as TL; skip unparseable.
    paper: dict[tuple[str, int], str] = {}
    with open(paper_path) as f:
        for r in csv.DictReader(f):
            try:
                ng = int(r["ng"])
            except (TypeError, ValueError):
                continue
            if ng not in ng_set:
                continue
            try:
                t = float(r["all_s"])
            except (TypeError, ValueError):
                continue
            paper[(r["instance"], ng)] = "TL" if t > timeout else f"{t:.3f}"

    # bgspprc para_bidir_vec rows on rcspp sets — empty cost/time = TL.
    bg: dict[tuple[str, int], tuple[str, str]] = {}
    with open(bg_path) as f:
        for r in csv.DictReader(f):
            if r["mode"] != BG_MODE or not r["set"].startswith("ng"):
                continue
            try:
                ng = int(r["ng"])
            except (TypeError, ValueError):
                continue
            if ng not in ng_set:
                continue
            key = (r["instance"], ng)
            if not r["cost"] or not r["time_s"]:
                bg[key] = ("TL", bg_status(r))
            else:
                bg[key] = (r["time_s"], bg_status(r))

    rows = []
    for inst, ng in sorted(set(bg) & set(paper), key=lambda k: (k[1], k[0])):
        (bg_v, bg_st), paper_v = bg[(inst, ng)], paper[(inst, ng)]
        bg_sgm = timeout if bg_v == "TL" else float(bg_v)
        paper_sgm = timeout if paper_v == "TL" else float(paper_v)
        rows.append(
            {
                "instance": inst,
                "ng": str(ng),
                "bgspprc_s": bg_v,
                "bgspprc_status": bg_st,
                "paper_all_s": paper_v,
                "ratio": f"{bg_sgm / paper_sgm:.2f}",
            }
        )
    return rows


def join_pathwyse(
    bg_path: Path,
    pw_path: Path,
    bg_mode: str = BG_MODE,
    included_sets: set[str] = INCLUDED_SETS,
) -> list[Row]:
    """bgspprc (`bg_mode`) ⋈ pathwyse on (instance, ng), filtered to
    `included_sets`. Pure join over existing data. Missing times stay `''`
    (downstream treats them as timeouts). Returns one dict per joined
    (instance, ng), sorted by (ng, instance)."""
    bg: dict[tuple[str, str], Row] = {}
    with open(bg_path) as f:
        for r in csv.DictReader(f):
            if r["mode"] != bg_mode:
                continue
            bg[(r["instance"], r["ng"])] = r

    pw: dict[tuple[str, str], Row] = {}
    with open(pw_path) as f:
        for r in csv.DictReader(f):
            pw[(r["instance"], r["ng"])] = r  # last-seen row wins on dups

    keys = [k for k, r in bg.items() if r["set"] in included_sets and k in pw]
    keys.sort(key=lambda k: (int(k[1]), k[0]))

    rows = []
    for inst, ng in keys:
        b, p = bg[(inst, ng)], pw[(inst, ng)]
        cost_scale = int(p.get("cost_scale") or 1_000_000)
        ratio = ""
        if b["time_s"] and p["time_s"]:
            try:
                bt, pt = float(b["time_s"]), float(p["time_s"])
                if bt > 0 and pt > 0:
                    ratio = f"{bt / pt:.2f}"
            except ValueError:
                pass
        rows.append(
            {
                "instance": inst,
                "ng": ng,
                "set": b["set"],
                "bgspprc_s": b["time_s"],
                "bgspprc_status": bg_status(b),
                "pathwyse_s": p["time_s"],
                "bgspprc_cost": b["cost"],
                "pathwyse_cost": p["cost"],
                "bg_leq": classify(b["cost"], p["cost"], cost_scale),
                "ratio": ratio,
            }
        )
    return rows


# PathWyse 1.1.0 head-to-head (#153): each thread line pairs a bgspprc mode with
# PathWyse's `algo/default/parallel` setting, and every line compares bgspprc
# against both PathWyse algorithms on the same instances. The last two fields
# are the threads each side runs on, as the table states them: bgspprc's
# `para_bidir_vec` takes every CPU it may run on, 30 of the machine's 32 in the
# committed runs (#254), `--threads 2` two with the caller (mode
# `para_bidir_vec-t2`, #206), and PathWyse's `parallel = 1` runs its forward and
# backward searches on two.
PW11_LINES = (
    ("seq", "bidir_vec", "0", "1", "1"),
    ("par", "para_bidir_vec", "1", "30", "2"),
    ("t2", "para_bidir_vec-t2", "1", "2", "2"),
)
PW11_ALGOS = ("PWDefault", "PWBucket")
PW11_DIR = ROOT / "pathwyse-1.1.0"


# Sets whose arc costs are integers, so convert to PathWyse at any cost_scale
# without rounding (spprclib's `.sppcc`).
INTEGER_COST_SETS = {"spprclib"}


def costs_agree(
    bg_cost: str,
    pw_cost: str,
    cost_scale: int,
    integer_costs: bool,
    bg_paths: str = "",
    theta: float = 0.0,
) -> str:
    """Return eq / ne / '' for a bgspprc and a PathWyse 1.1.0 cost.

    Both solve the same pure ng relaxation over the same ng sets, so their
    optima must match, not merely order: within 1e-3, the 3-decimal quantum
    of bgspprc.csv, widened to 100/cost_scale for the per-arc integer
    rounding of the converted instance unless its costs are integers.
    bgspprc returns only paths below its `--theta`, by default those of
    negative cost: with none (`bg_paths` "0", cost 0) it agrees with any
    PathWyse optimum that is not below `theta`.
    '' when either side has no cost (a timeout)."""
    if not bg_cost or not pw_cost:
        return ""
    tol = 1e-3 if integer_costs else max(1e-3, 100.0 / cost_scale)
    if bg_paths == "0":
        return "eq" if float(pw_cost) >= theta - tol else "ne"
    return "eq" if abs(float(bg_cost) - float(pw_cost)) <= tol else "ne"


def pathwyse11_time_column(path: Path, rows: list[Row]) -> str:
    """The column of a PathWyse 1.1.0 CSV that holds its time: `setup_solve_s`,
    from the patch's timer (#283), which like bgspprc's `time_s` includes the
    setup, where every solved row has it; `time_s`, PathWyse's own, which
    leaves the setup out, where none has, as in the committed CSVs. A CSV with
    both kinds of row is refused: its times do not compare."""
    has = {bool(r.get("setup_solve_s")) for r in rows if r["cost"]}
    if len(has) > 1:
        raise SystemExit(f"error: {path}: setup_solve_s on some solved rows only")
    return "setup_solve_s" if True in has else "time_s"


def pathwyse11_set(csv_set: str, ng: str) -> str:
    """The PathWyse 1.1.0 tables' set for a row's `set` and `ng`, '' for a row
    they leave out. An rcspp file (directory ngK) has the arc costs and the ng
    sets of one K, and the same name in each directory, so it counts at its own
    K only."""
    if csv_set in SET_DISPLAY:
        return SET_DISPLAY[csv_set] if csv_set == f"ng{ng}" else ""
    return csv_set if csv_set in SET_ORDER else ""


def first_resource(r: Row) -> str:
    """The resource a row's solve listed first, on rcspp: the run scripts'
    column, `capacity` for a row from before it (#291), '' on the other sets."""
    if r["set"] not in SET_DISPLAY:
        return ""
    return r.get("first_resource") or "capacity"


def one_order(paths: list[Path], rows: list[Row]) -> None:
    """Refuse rcspp rows of two resource orders: both solvers split their
    bidirectional search on the first resource, so their times do not compare."""
    if len(orders := {first_resource(r) for r in rows} - {""}) > 1:
        names = ", ".join(map(str, paths))
        raise SystemExit(f"error: {names}: rcspp rows with {' and '.join(sorted(orders))} first")


def join_pathwyse11(bg_path: Path, pw_path: Path) -> list[Row]:
    """bgspprc ⋈ PathWyse 1.1.0 (PWDefault and PWBucket) on (instance, set, ng),
    per thread line of `PW11_LINES`, over the rows `pathwyse11_set` takes; its
    name for the set is the joined row's.

    An (instance, set, ng, line) is joined only when bgspprc and both algorithms
    have a row for it, so every solver in a table line covers the same
    instances. Empty times stay '' (downstream substitutes the timeout);
    PathWyse's are those of `pathwyse11_time_column`. Rows of two resource
    orders are refused (`one_order`).
    Each solver's row status is kept (`bgspprc_status`, `<algo>_status`; ''
    for a PathWyse CSV without the column); the table drops failed rows. Sorted by (line, ng,
    instance)."""
    bg: dict[tuple[str, str, str, str], Row] = {}
    with open(bg_path) as f:
        for r in csv.DictReader(f):
            if s := pathwyse11_set(r["set"], r["ng"]):
                bg[(r["instance"], s, r["ng"], r["mode"])] = r

    pw: dict[tuple[str, str, str, str, str], Row] = {}
    with open(pw_path) as f:
        pw_rows = list(csv.DictReader(f))
    time_column = pathwyse11_time_column(pw_path, pw_rows)
    for r in pw_rows:
        if s := pathwyse11_set(r["set"], r["ng"]):
            pw[(r["instance"], s, r["ng"], r["algo"], r["parallel"])] = r  # last wins
    one_order([bg_path, pw_path], [*bg.values(), *pw.values()])

    rows = []
    for line, mode, parallel, _, _ in PW11_LINES:
        # Filter before sorting: only joined keys need an integer ng.
        keys = sorted(
            (
                (inst, s, ng)
                for inst, s, ng, m in bg
                if m == mode and all((inst, s, ng, a, parallel) in pw for a in PW11_ALGOS)
            ),
            key=lambda k: (int(k[2]), k[0], k[1]),
        )
        for inst, s, ng in keys:
            b = bg[(inst, s, ng, mode)]
            ps = [pw[(inst, s, ng, a, parallel)] for a in PW11_ALGOS]
            row = {
                "instance": inst,
                "ng": ng,
                "set": s,
                "line": line,
                "bgspprc_s": b["time_s"] if b["cost"] else "",
                "bgspprc_status": bg_status(b),
                "bgspprc_cost": b["cost"],
                "bgspprc_paths": b.get("paths") or "",
                "bgspprc_kib": b.get("peak_kib") or "",
            }
            for a, p in zip(PW11_ALGOS, ps, strict=True):
                cost_scale = int(p.get("cost_scale") or 1_000_000)
                row[f"{a}_status"] = p.get("status") or ""
                row[f"{a}_s"] = p[time_column] if p["cost"] else ""
                row[f"{a}_cost"] = p["cost"]
                row[f"{a}_kib"] = p.get("peak_kib") or ""
                row[f"{a}_agree"] = costs_agree(
                    b["cost"],
                    p["cost"],
                    cost_scale,
                    s in INTEGER_COST_SETS,
                    b.get("paths", ""),
                )
            rows.append(row)
    return rows


def quartiles(values: list[float]) -> tuple[float, float, float]:
    """(q1, median, q3), inclusive method; one value gives it three times."""
    if len(values) == 1:
        return values[0], values[0], values[0]
    q1, q2, q3 = statistics.quantiles(values, n=4, method="inclusive")
    return q1, q2, q3


class Pw11Cell(NamedTuple):
    """One (set, ng, line) of the PathWyse 1.1.0 comparison."""

    set: str
    ng: str
    line: str
    instances: int
    sgm: dict[str, float]  # per solver: "bgspprc" and each of PW11_ALGOS
    geo: dict[str, float]  # the geometric mean without a shift
    solved: dict[str, int]
    # Per solver, the geometric mean and the maximum of its peak memory in MiB,
    # over the instances every solver has one on; empty when none has.
    memory: dict[str, tuple[float, float]]
    # Per PathWyse algorithm: the sgm of the per-instance ratios
    # (t + shift) / (t_bg + shift), above 1 where bgspprc is faster, and their
    # q1 and q3.
    ratio: dict[str, tuple[float, float, float]]


def solver_failure(status: str) -> bool:
    """Whether a status is the solver's own failure, not the harness's: a
    bgspprc solve its label cap cut (`CAPPED`), or a solver killed by a
    signal (`ERROR(rc)`, rc > 128, e.g. PathWyse's SIGFPE, 136, or the memory
    limit's SIGKILL, 137), but for those that stop a run from outside
    (`OUTSIDE_SIGNALS`)."""
    if status == "CAPPED":
        return True
    m = re.fullmatch(r"ERROR\((\d+)\)", status)
    return m is not None and int(m[1]) > 128 and int(m[1]) not in OUTSIDE_SIGNALS


def script_failure(status: str) -> bool:
    """Whether a status is no result of the solver at all: a missing binary,
    an unparsed log, a run stopped from outside."""
    return status not in RESULT_STATUSES and not solver_failure(status)


def pathwyse11_rows(bg_path: Path, pw_path: Path) -> tuple[list[Row], str]:
    """`join_pathwyse11`, a solver's own failure (`solver_failure`) scored as
    unsolved, like a timeout: the instance stays in, at the time limit for
    that solver. Any other failure (a missing binary, an unparsed log) leaves
    its (instance, ng, line) out, so every solver in a line covers the same
    instances (named on stderr). Without `UNBOUNDED_NG`, and with the footnote
    of `split_unbounded`."""
    rows, note = split_unbounded(
        join_pathwyse11(bg_path, pw_path), any_solved("bgspprc", *PW11_ALGOS)
    )
    for r in rows:
        for s in ("bgspprc", *PW11_ALGOS):
            if solver_failure(r[f"{s}_status"]):
                print(
                    f"unsolved: {r['instance']} ng{r['ng']} {r['line']}: {s} {r[f'{s}_status']}",
                    file=sys.stderr,
                )
                r[f"{s}_status"], r[f"{s}_s"] = "TIMEOUT", ""
                # Its cost, if any, is no optimum to agree on.
                for a in PW11_ALGOS if s == "bgspprc" else (s,):
                    r[f"{a}_agree"] = ""
    kept = drop_failed(
        rows,
        ("bgspprc", *PW11_ALGOS),
        lambda r: f"{r['instance']} ng{r['ng']} {r['line']}",
    )
    return kept, note


def pathwyse11_groups(rows: list[Row]) -> list[tuple[tuple[str, str, str], list[Row]]]:
    """`rows` (`pathwyse11_rows`) by (set, ng, line), in table order."""
    grouped: dict[tuple[str, str, str], list[Row]] = defaultdict(list)
    for r in rows:
        grouped[(r["set"], r["ng"], r["line"])].append(r)
    keys = [(s, ng, line) for s in SET_ORDER for ng in NG_ORDER for line, *_ in PW11_LINES]
    return [(k, grouped[k]) for k in keys if k in grouped]


def pathwyse11_times(rs: list[Row], tl: float) -> dict[str, list[float]]:
    """Each solver's time on each of `rs`, in seconds, a timeout as `tl`."""
    return {
        solver: [tl if r[f"{solver}_s"] == "" else float(r[f"{solver}_s"]) for r in rs]
        for solver in ("bgspprc", *PW11_ALGOS)
    }


def peak_memory(rs: list[Row]) -> dict[str, tuple[float, float]]:
    """`Pw11Cell.memory` of `rs`. A run that timed out or failed counts with the
    peak it reached."""
    solvers = ("bgspprc", *PW11_ALGOS)
    full = [r for r in rs if all(r[f"{k}_kib"] for k in solvers)]
    if not full:
        return {}
    mib = {k: [int(r[f"{k}_kib"]) / 1024 for r in full] for k in solvers}
    return {k: (shifted_geomean(v, 0.0), max(v)) for k, v in mib.items()}


def pathwyse11_cells(rows: list[Row], shift: float = SHIFT, tl: float = TIMEOUT) -> list[Pw11Cell]:
    """Per (set, ng, line) of `rows` (`pathwyse11_rows`), in table order: each
    solver's sgm, geometric mean, solved count and peak memory, and each
    PathWyse algorithm's ratio to bgspprc with its interquartile range.
    Timeouts substitute as `tl`."""
    cells = []
    for (s, ng, line), rs in pathwyse11_groups(rows):
        times = pathwyse11_times(rs, tl)
        ratio = {}
        for a in PW11_ALGOS:
            rel = [
                (t + shift) / (b + shift) for t, b in zip(times[a], times["bgspprc"], strict=True)
            ]
            q1, _, q3 = quartiles(rel)
            ratio[a] = (shifted_geomean(rel, 0.0), q1, q3)
        cells.append(
            Pw11Cell(
                s,
                ng,
                line,
                len(rs),
                {k: shifted_geomean(ts, shift) for k, ts in times.items()},
                {k: shifted_geomean(ts, 0.0) for k, ts in times.items()},
                {k: sum(1 for r in rs if r[f"{k}_s"] != "") for k in times},
                peak_memory(rs),
                ratio,
            )
        )
    return cells


def pathwyse11_table(
    bg_path: Path, pw_path: Path, shift: float = SHIFT, tl: float = TIMEOUT
) -> str:
    """bgspprc vs PathWyse 1.1.0 PWDefault and PWBucket, one row per (set, ng,
    line, solver). Timeouts substitute as `tl` seconds. `geo` is the geometric
    mean without the shift, left out at `OLD_SHIFT`, and `mem geo` and
    `mem max`, shown where the CSVs have it, the peak memory's geometric mean
    and maximum. `ratio` is the
    solver's time over bgspprc's as a shifted geometric mean of the
    per-instance ratios (t + shift) / (t_bg + shift), so > 1 means bgspprc is
    faster; `q1–q3` is the interquartile range of those per-instance ratios,
    the spread unpinned timings call for. Cost agreement goes to stderr,
    rcspp's apart (`rcspp_tally`)."""
    rows, note = pathwyse11_rows(bg_path, pw_path)
    threads = {line: (bg_t, pw_t) for line, _, _, bg_t, pw_t in PW11_LINES}
    cells = pathwyse11_cells(rows, shift, tl)
    with_geo = shift != OLD_SHIFT
    with_memory = any(c.memory for c in cells)

    lines = [
        "| set      | ng | line | solver    | threads | sgm (s) |"
        + (" geo (s) |" if with_geo else "")
        + " solved | ratio | q1–q3       |"
        + (" mem geo (MiB) | mem max (MiB) |" if with_memory else ""),
        "|----------|---:|------|-----------|--------:|--------:|"
        + ("--------:|" if with_geo else "")
        + "-------:|------:|-------------|"
        + ("--------------:|--------------:|" if with_memory else ""),
    ]
    for c in cells:
        bg_threads, pw_threads = threads[c.line]
        for solver in ("bgspprc", *PW11_ALGOS):
            if solver == "bgspprc":
                n_threads, ratio, spread = bg_threads, "", ""
            else:
                r, q1, q3 = c.ratio[solver]
                n_threads, ratio, spread = pw_threads, f"{r:.2f}", f"{q1:.2f}–{q3:.2f}"
            memory = ""
            if with_memory:
                geo, top = (f"{v:.1f}" for v in c.memory[solver]) if c.memory else ("", "")
                memory = f" {geo:>13} | {top:>13} |"
            lines.append(
                f"| {c.set:<8} | {int(c.ng):>2} | {c.line:<4} | {solver:<9} | {n_threads:>7} | "
                f"{c.sgm[solver]:>7.3f} | "
                + (f"{c.geo[solver]:>7.3f} | " if with_geo else "")
                + f"{c.solved[solver]:>3}/{c.instances:<3} | {ratio:>5} | {spread:<11} |{memory}"
            )

    others = [r for r in rows if r["set"] != "rcspp"]
    for a in PW11_ALGOS:
        if others:
            tags = Counter(r[f"{a}_agree"] for r in others)
            print(
                f"cost agreement ({a}, n={len(others)}): eq={tags.get('eq', 0)}  "
                f"ne={tags.get('ne', 0)}  blank={tags.get('', 0)}",
                file=sys.stderr,
            )
        if len(others) < len(rows):
            rcspp = rcspp_tally(rows, a)
            print(
                f"rcspp cost agreement ({a}, n={rcspp.total()}): "
                + "  ".join(f"{k}={rcspp[k]}" for k in RCSPP_TAGS),
                file=sys.stderr,
            )
    return "\n".join(lines) + note


# What a comparison of costs on rcspp can show. The optimum is 0 but for rounding
# on most of its files. Where it is not below 0, bgspprc returns no path, and
# PathWyse's cost confirms only that none improves: less than two equal costs
# do, so it is counted apart.
RCSPP_TAGS = ("equal", "no improving path, confirmed", "different", "unsolved")


def rcspp_tag(agree: str, bg_paths: str) -> str:
    """The `RCSPP_TAGS` entry of a `costs_agree` outcome."""
    if agree == "eq" and bg_paths == "0":
        return "no improving path, confirmed"
    return {"eq": "equal", "ne": "different", "": "unsolved"}[agree]


def rcspp_tally(rows: list[Row], algo: str) -> Counter[str]:
    """Of the rcspp rows of `pathwyse11_rows`, how many have each
    `RCSPP_TAGS`, bgspprc against `algo`."""
    return Counter(
        rcspp_tag(r[f"{algo}_agree"], r["bgspprc_paths"]) for r in rows if r["set"] == "rcspp"
    )


def pathwyse11_agreement(bg_path: Path, pw_path: Path) -> str:
    """The results page's claim on costs, a sentence: whether bgspprc and
    each PathWyse algorithm agree on every optimum both found
    (`costs_agree`), over every line of the table, rcspp left out
    (`pathwyse11_agreement_rcspp`)."""
    rows = [r for r in pathwyse11_rows(bg_path, pw_path)[0] if r["set"] != "rcspp"]
    ne = {a: sum(1 for r in rows if r[f"{a}_agree"] == "ne") for a in PW11_ALGOS}
    eq = sum(1 for r in rows for a in PW11_ALGOS if r[f"{a}_agree"] == "eq")
    # One comparison per (instance, ng, line, algorithm) both solved.
    if not any(ne.values()):
        return (
            f"bgspprc and PathWyse agree in all {eq} comparisons"
            " (instance, ng, line, algorithm) where both found an optimum"
        )
    parts = " and ".join(f"{a} in {n}" for a, n in ne.items() if n)
    return (
        f"bgspprc disagrees with {parts} of the {eq + sum(ne.values())} comparisons"
        " (instance, ng, line, algorithm) where both found an optimum"
    )


def pathwyse11_agreement_rcspp(bg_path: Path, pw_path: Path) -> str:
    """`pathwyse11_agreement` for rcspp, the comparisons that only confirm that
    no path improves apart."""
    rows, _ = pathwyse11_rows(bg_path, pw_path)
    tags = sum((rcspp_tally(rows, a) for a in PW11_ALGOS), Counter[str]())
    equal, confirmed, different, _ = (tags[k] for k in RCSPP_TAGS)
    return (
        f"of the {equal + confirmed + different} comparisons (instance, ng, line, algorithm)"
        f" on rcspp that both solved, {equal} have equal costs, {confirmed} confirm that no"
        f" path has a negative cost, and {different} disagree"
    )


THETA_MODE = re.compile(r"-theta(\S+)$")


def rcspp_costs_table(bg_paths: list[Path], pw_paths: list[Path]) -> tuple[str, bool]:
    """The untimed check of the costs on rcspp: bgspprc at a `--theta` above 0
    (a mode `M-thetaT`, one per row), where it returns the optimum of 0 too,
    against each PathWyse algorithm on the same (instance, set, ng), one table
    row per (set, ng, algorithm). `negative` counts the equal costs below
    -0.001, the ones a path with negative cost proves. Unlike the timed tables
    it takes any ng, also a file at another than its own, as the job runs the
    ng 24 files at ng 4.

    Also returns whether all is well: no cost differs, no row of bgspprc's
    lacks PathWyse's, and no run failed outside its solver. What is not is
    named on stderr."""
    pw: dict[tuple[str, str, str, str], Row] = {}
    for path in pw_paths:
        with open(path) as f:
            for r in csv.DictReader(f):
                if r["set"] in SET_DISPLAY:
                    pw[(r["instance"], r["set"], r["ng"], r["algo"])] = r
    bg = []
    for path in bg_paths:
        with open(path) as f:
            bg.append(list(csv.DictReader(f)))
    one_order([*bg_paths, *pw_paths], [*(r for rows in bg for r in rows), *pw.values()])
    tags: dict[tuple[str, str, str], Counter[str]] = defaultdict(Counter)
    ok = True
    for rows in bg:
        for b in rows:
            m = THETA_MODE.search(b["mode"])
            if m is None or b["set"] not in SET_DISPLAY:
                continue
            for a in PW11_ALGOS:
                where = f"{b['instance']} {b['set']} at ng{b['ng']}, {a}"
                p = pw.get((b["instance"], b["set"], b["ng"], a))
                if p is None:
                    print(f"missing: {where}", file=sys.stderr)
                    ok = False
                    continue
                for status in (bg_status(b), p["status"]):
                    if script_failure(status):
                        print(f"no result: {where}: {status}", file=sys.stderr)
                        ok = False
                agree = costs_agree(
                    b["cost"], p["cost"], int(p["cost_scale"]), False, b["paths"], float(m[1])
                )
                tag = rcspp_tag(agree, b["paths"])
                cell = tags[(b["set"], b["ng"], a)]
                cell[tag] += 1
                if tag == "equal" and float(p["cost"]) < -1e-3:
                    cell["negative"] += 1
                if tag == "different":
                    print(f"different: {where}: {b['cost']} and {p['cost']}", file=sys.stderr)
                    ok = False
    lines = [
        "| files | ng | solver    | equal | negative | no path, confirmed | different | unsolved |",
        "|-------|---:|-----------|------:|---------:|-------------------:|----------:|---------:|",
    ]
    for s, ng, a in sorted(tags, key=lambda k: (int(k[0][2:]), int(k[1]), PW11_ALGOS.index(k[2]))):
        equal, confirmed, different, unsolved = (tags[(s, ng, a)][k] for k in RCSPP_TAGS)
        lines.append(
            f"| {s:<5} | {ng:>2} | {a:<9} | {equal:>5} | {tags[(s, ng, a)]['negative']:>8} | "
            f"{confirmed:>18} | {different:>9} | {unsolved:>8} |"
        )
    return "\n".join(lines), ok and bool(tags)


# The profile's ratios, as a table prints them and as numbers.
PROFILE_RATIOS = (
    ("1/10", 0.1),
    ("1/4", 0.25),
    ("1/2", 0.5),
    ("1", 1.0),
    ("2", 2.0),
    ("4", 4.0),
    ("10", 10.0),
)


def pathwyse11_profile(bg_path: Path, pw_path: Path, tl: float = TIMEOUT) -> str:
    """The spread behind `pathwyse11_table`'s ratios: per (set, ng, line,
    PathWyse algorithm), on how many instances its time is at least each of
    `PROFILE_RATIOS` times bgspprc's, without a shift. A timeout counts as
    `tl` seconds, so an instance neither solves has ratio 1."""
    lines = [
        "| set      | ng | line | solver    | instances |"
        + "".join(f" {f'≥ {name}':>6} |" for name, _ in PROFILE_RATIOS),
        "|----------|---:|------|-----------|----------:|" + "-------:|" * len(PROFILE_RATIOS),
    ]
    rows, note = pathwyse11_rows(bg_path, pw_path)
    for (s, ng, line), rs in pathwyse11_groups(rows):
        times = pathwyse11_times(rs, tl)
        for a in PW11_ALGOS:
            pairs = list(zip(times[a], times["bgspprc"], strict=True))
            counts = [sum(1 for t, b in pairs if t >= x * b) for _, x in PROFILE_RATIOS]
            lines.append(
                f"| {s:<8} | {int(ng):>2} | {line:<4} | {a:<9} | {len(rs):>9} |"
                + "".join(f" {n:>6} |" for n in counts)
            )
    return "\n".join(lines) + note


# The README's PathWyse 1.1.0 line: two threads on each side (#206).
PW11_README_LINE = "t2"


def memory_means(c: Pw11Cell) -> str:
    """Each solver's geometric mean peak memory in MiB, '' without any."""
    return " / ".join(f"{c.memory[k][0]:.1f}" for k in ("bgspprc", *PW11_ALGOS) if c.memory)


def pathwyse11_summary(bg_path: Path, pw_path: Path, shift: float = SHIFT) -> str:
    """The README's table: `PW11_README_LINE`'s cells of `pathwyse11_table`,
    one row per (set, ng), both PathWyse algorithms side by side, each time
    as `sgm / geo` (the sgm alone at `OLD_SHIFT`), and with peak memory in the
    CSVs its geometric means. In each row the best sgm, geometric mean and
    solved count are bold, all of them on a tie."""
    algos = " / ".join(PW11_ALGOS)
    rows, note = pathwyse11_rows(bg_path, pw_path)
    cells = [c for c in pathwyse11_cells(rows, shift) if c.line == PW11_README_LINE]
    with_memory = any(c.memory for c in cells)
    with_geo = shift != OLD_SHIFT
    # Each solver's column, as wide as its heading.
    heads = [f"{k} {'sgm / geo' if with_geo else 'sgm'} (s)" for k in ("bgspprc", *PW11_ALGOS)]
    lines = [
        f"| set      | ng | {' | '.join(heads)} "
        f"| vs PWDefault (q1–q3) | vs PWBucket (q1–q3) | solved (bgspprc / {algos}) |"
        + (f" peak memory, geo (MiB, bgspprc / {algos}) |" if with_memory else ""),
        f"|----------|---:|{'|'.join('-' * (len(h) + 1) + ':' for h in heads)}"
        f"|---------------------:|--------------------:|{'-' * 40}:|"
        + ("-" * 60 + ":|" if with_memory else ""),
    ]
    for c in cells:
        solvers = ("bgspprc", *PW11_ALGOS)
        best_n = max(c.solved.values())
        columns = []
        for means in (c.sgm, c.geo) if with_geo else (c.sgm,):
            printed = {k: f"{means[k]:.3f}" for k in solvers}
            best = min(float(v) for v in printed.values())
            columns.append({k: bold_if(v, float(v) == best) for k, v in printed.items()})
        shown = [
            f"{' / '.join(column[k] for column in columns):>{len(h)}}"
            for k, h in zip(solvers, heads, strict=True)
        ]
        ratios = [
            f"{c.ratio[a][0]:.2f}× ({c.ratio[a][1]:.2f}–{c.ratio[a][2]:.2f})" for a in PW11_ALGOS
        ]
        solved = " / ".join(bold_if(str(c.solved[k]), c.solved[k] == best_n) for k in solvers)
        lines.append(
            f"| {c.set:<8} | {int(c.ng):>2} | {' | '.join(shown)} | "
            f"{ratios[0]:>20} | {ratios[1]:>19} | "
            f"{solved + f' of {c.instances}':>39} |"
            + (f" {memory_means(c):>59} |" if with_memory else "")
        )
    return "\n".join(lines) + note


def pathwyse11_claim(bg_path: Path, pw_path: Path, shift: float = SHIFT) -> str:
    """The README's claim against PathWyse 1.1.0, after "bgspprc is": how its
    sgm compares (`speed_claim`) over the summary's cells, one per (set, ng,
    PathWyse algorithm), the range of its leads, the cells where PathWyse is
    faster by name, and where it solves fewer."""
    rows, _ = pathwyse11_rows(bg_path, pw_path)
    cells = [c for c in pathwyse11_cells(rows, shift) if c.line == PW11_README_LINE]
    if not cells:
        raise ValueError("no PathWyse 1.1.0 cells")
    leads = [c.ratio[a][0] for c in cells for a in PW11_ALGOS]
    speed = speed_claim(leads, "PathWyse 1.1.0", "in", "cell", "cells")
    # A claim that is not the same everywhere names no ratio: give their range.
    if "every" not in speed:
        lost = [
            f"{a} is faster on {c.set} at ng {int(c.ng)}"
            for c in cells
            for a in PW11_ALGOS
            if round(1 / c.ratio[a][0], 2) > 1
        ]
        speed += f" ({'; '.join([f'ratios {ratio_range(leads)}', *lost])})"
    fewer = sum(1 for c in cells for a in PW11_ALGOS if c.solved["bgspprc"] < c.solved[a])
    joint = ", and" if " and " in speed else " and"
    if not fewer:
        return f"{speed}{joint} solves at least as many instances in each"
    return f"{speed}{joint} solves fewer instances in {fewer} of {len(leads)}"


def pathwyse11_memory_claim(bg_path: Path, pw_path: Path) -> str:
    """The README's claim on peak memory, after "bgspprc": its geometric mean
    over PathWyse 1.1.0's, over the cells of `pathwyse11_claim`. It speaks of
    every cell, so one without peak memory is an error."""
    rows, _ = pathwyse11_rows(bg_path, pw_path)
    cells = [c for c in pathwyse11_cells(rows) if c.line == PW11_README_LINE]
    if not cells or not all(c.memory for c in cells):
        raise ValueError("no PathWyse 1.1.0 cells, or one without peak memory")
    ratios = [c.memory["bgspprc"][0] / c.memory[a][0] for c in cells for a in PW11_ALGOS]
    more = sum(1 for x in ratios if round(x, 2) > 1)
    if more == len(ratios):
        return f"uses {ratio_range(ratios)} the peak memory of PathWyse 1.1.0 in every cell"
    return (
        f"uses more peak memory than PathWyse 1.1.0 in {more} of {len(ratios)} cells"
        f" (ratios {ratio_range(ratios)})"
    )


def pathwyse11_threads_claim(bg_path: Path, pw_path: Path, shift: float = SHIFT) -> str:
    """The README's claim on threads, after "30 threads are": how bgspprc's sgm
    on the line `par` compares with that on `t2` (`speed_claim`) per (set,
    ng). It speaks of every one, so one with a single line is an error."""
    rows, _ = pathwyse11_rows(bg_path, pw_path)
    sgm: dict[str, dict[tuple[str, str], float]] = {"par": {}, "t2": {}}
    for c in pathwyse11_cells(rows, shift):
        if c.line in sgm:
            sgm[c.line][(c.set, c.ng)] = c.sgm["bgspprc"]
    par, t2 = sgm["par"], sgm["t2"]
    if not par or par.keys() != t2.keys():
        raise ValueError("no PathWyse 1.1.0 cells, or one without both par and t2")
    leads = [(t2[k] + shift) / (t + shift) for k, t in par.items()]
    return speed_claim(leads, "two", "at", "set and ng", "sets and ng")


def modes_table(csv_path: Path, shift: float = 1.0, tl: float = TIMEOUT) -> str:
    """bgspprc-only ablation across (set, ng, mode). Empty cost = timeout
    substituted with `tl` seconds in both the sgm and the arithmetic mean.
    `solved` is the count of instances that finished without TL. A failed
    run (`drop_failed`) leaves its instance out of every mode of its (set,
    ng), so the modes are still compared on the same instances; so does
    `split_unbounded`."""
    with open(csv_path) as f:
        rows = [{**r, "bgspprc_status": bg_status(r)} for r in csv.DictReader(f)]
    rows, note = split_unbounded(
        rows, lambda r: r["cost"] != "" and r["bgspprc_status"] in RESULT_STATUSES
    )
    failed = {
        (r["set"], r["ng"], r["instance"])
        for r in rows
        if r["bgspprc_status"] not in RESULT_STATUSES
    }
    rows = [
        r
        for r in drop_failed(
            rows,
            ("bgspprc",),
            lambda r: f"{r['instance']} {r['set']} ng{r['ng']} {r['mode']} (all modes)",
        )
        if (r["set"], r["ng"], r["instance"]) not in failed
    ]
    grouped: dict[tuple[str, str, str], list[Row]] = defaultdict(list)
    for r in rows:
        s = SET_DISPLAY.get(r["set"], r["set"])
        grouped[(s, r["ng"], r["mode"])].append(r)

    lines = [
        "| set       | ng | mode             |    sgm (s) |   mean (s) |    solved |",
        "|-----------|---:|------------------|-----------:|-----------:|----------:|",
    ]
    for s in SET_ORDER:
        for ng in NG_ORDER:
            modes = [m for m in MODE_ORDER if grouped.get((s, ng, m))]
            if not modes:
                continue
            stats = []
            for m in modes:
                rs = grouped[(s, ng, m)]
                ts = [tl if r["cost"] == "" else float(r["time_s"]) for r in rs]
                solved = sum(1 for r in rs if r["cost"] != "")
                stats.append((shifted_geomean(ts, shift), arithmetic_mean(ts), solved, len(rs)))
            for m, (sgm, mean, solved_cell) in zip(modes, best_cells(stats), strict=True):
                lines.append(
                    f"| {s:<9} | {int(ng):>2} | {m:<16} | "
                    f"{sgm:>10} | {mean:>10} | {solved_cell:>9} |"
                )
    return "\n".join(lines) + note


MODE_DIR = ROOT / "mode-ablation"  # run_mode_ablation.py's merged rows
# The labelling directions, with the threads each had and the end of its mode in
# the CSV: `-t1` is --threads 1, without which `mono` and `bidir` keep the pool.
ABLATION_DIRECTIONS = {"mono": ("1", "-t1"), "bidir": ("1", "-t1"), "para_bidir": ("30", "")}
ABLATION_MODES = [
    f"{d}_{simd}{end}" for d, (_, end) in ABLATION_DIRECTIONS.items() for simd in ("base", "vec")
]


class AblationCell(NamedTuple):
    """One (set, ng) of the ablation: its instances, and per mode their rows, and
    their times in the same order, 120 s where unsolved."""

    ng: str
    names: list[str]
    rows: dict[str, dict[str, Row]]
    time: dict[str, list[float]]

    def solved(self, mode: str) -> set[str]:
        return {i for i, r in self.rows[mode].items() if r["status"] == "OK"}

    def gain(self, slow: str, fast: str) -> float:
        """The geometric mean of the two modes' shifted times' ratios per instance."""
        pairs = zip(self.time[slow], self.time[fast], strict=True)
        return shifted_geomean([(a + SHIFT) / (b + SHIFT) for a, b in pairs], 0.0)


def mode_ablation_cells(csv_path: Path, family: str) -> tuple[list[AblationCell], str]:
    """The ablation's (#378) cells of one instance set, and the footnote of
    `split_unbounded`. A time limit or a solver's own failure (`solver_failure`,
    as at the label cap or the memory limit) counts as unsolved, at 120 s; any
    other failure, a second row of a solve, and a set of instances that differs
    between modes, is a ValueError, as the runner's report lets neither pass."""
    with open(csv_path) as f:
        rows = [r for r in csv.DictReader(f) if SET_DISPLAY.get(r["set"], r["set"]) == family]
    rows, note = split_unbounded(rows, lambda r: r["status"] == "OK")
    if bad := [r for r in rows if script_failure(r["status"])]:
        r = bad[0]
        raise ValueError(f"{r['instance']} ng{r['ng']} {r['mode']}: {r['status']} is no result")
    by_ng: dict[str, dict[str, dict[str, Row]]] = defaultdict(lambda: defaultdict(dict))
    for r in rows:
        in_mode = by_ng[r["ng"]][r["mode"]]
        if r["instance"] in in_mode:
            raise ValueError(f"{r['instance']} ng{r['ng']} {r['mode']}: two rows")
        in_mode[r["instance"]] = r
    cells = []
    for ng in (ng for ng in NG_ORDER if ng in by_ng):
        by_mode = by_ng[ng]
        names = sorted({i for in_mode in by_mode.values() for i in in_mode})
        if any(sorted(by_mode[m]) != names for m in ABLATION_MODES):
            raise ValueError(f"{family} ng{ng}: the modes do not have the same instances")
        time = {
            m: [
                float(by_mode[m][i]["time_s"]) if by_mode[m][i]["status"] == "OK" else TIMEOUT
                for i in names
            ]
            for m in ABLATION_MODES
        }
        cells.append(AblationCell(ng, names, by_mode, time))
    return cells, note


def mode_ablation_table(csv_path: Path, family: str) -> str:
    """The ablation on one instance set (`mode_ablation_cells`): a line per (ng,
    direction), the solver without SIMD (`_base`) beside the one with it
    (`_vec`), and the first's time over the second's (`AblationCell.gain`).
    Memory is over the instances that every mode of the ng solves."""
    cells, note = mode_ablation_cells(csv_path, family)
    body = []
    for cell in cells:
        same = sorted(set.intersection(*map(cell.solved, ABLATION_MODES)))
        sgm = {m: f"{shifted_geomean(cell.time[m], SHIFT):.3f}" for m in ABLATION_MODES}
        best = min(sgm.values(), key=float)
        for direction, (threads, end) in ABLATION_DIRECTIONS.items():
            base, vec = f"{direction}_base{end}", f"{direction}_vec{end}"
            kib = [int(cell.rows[vec][i]["peak_kib"]) / 1024 for i in same]
            body.append(
                [
                    cell.ng,
                    direction,
                    threads,
                    *(bold_if(sgm[m], sgm[m] == best) for m in (base, vec)),
                    f"{cell.gain(base, vec):.2f}",
                    *(f"{len(cell.solved(m))}/{len(cell.names)}" for m in (base, vec)),
                    f"{shifted_geomean(kib, 0.0):.1f}" if kib else "",
                ]
            )
    head = ["ng", "direction", "threads", "scalar sgm (s)", "SIMD sgm (s)", "scalar / SIMD"]
    head += ["scalar solved", "SIMD solved", "SIMD mem geo (MiB)"]
    return "\n".join(markdown(head, body, 2)) + note


def mode_ablation_claim(csv_path: Path) -> str:
    """The results page's claim on the ablation's directions: on how many cells
    (set, ng) the default has the smallest sgm of the six, and how far the other
    directions with SIMD are off its, by (their sgm + shift) / (its + shift)."""
    default = "para_bidir_vec"
    others: dict[str, list[float]] = {"mono": [], "bidir": []}
    first = 0
    cells = [c for s in SET_ORDER for c in mode_ablation_cells(csv_path, s)[0]]
    if not cells:
        raise ValueError("no ablation cells")
    for cell in cells:
        sgm = {m: shifted_geomean(cell.time[m], SHIFT) for m in ABLATION_MODES}
        first += sgm[default] == min(sgm.values())
        for d, ratios in others.items():
            ratios.append((sgm[f"{d}_vec-t1"] + SHIFT) / (sgm[default] + SHIFT))
    off = " and ".join(f"{min(r):.2f}–{max(r):.2f} for `{d}`" for d, r in others.items())
    return (
        f"the default has the smallest sgm of the six on {first} of the {len(cells)} cells"
        f" (set, ng); with SIMD, the ratio to it is {off}"
    )


def mode_ablation_simd_claim(csv_path: Path) -> str:
    """The results page's claim on SIMD: the range of scalar / SIMD over the
    lines of the three tables, by direction."""
    cells = [c for s in SET_ORDER for c in mode_ablation_cells(csv_path, s)[0]]
    if not cells:
        raise ValueError("no ablation cells")
    said = []
    for d, (_, end) in ABLATION_DIRECTIONS.items():
        gains = [c.gain(f"{d}_base{end}", f"{d}_vec{end}") for c in cells]
        said.append(f"{min(gains):.2f}–{max(gains):.2f} for `{d}`")
    return f"scalar / SIMD is {said[0]}, {said[1]} and {said[2]}"


def best_cells(stats: list[tuple[float, float, int, int]]) -> list[tuple[str, str, str]]:
    """The sgm, mean and solved cells of rows compared with each other, from
    (sgm, mean, solved, instances) each: the best value of each column bold,
    every row that has it on a tie (as printed)."""
    sgms = [f"{sgm:.3f}" for sgm, _, _, _ in stats]
    means = [f"{mean:.3f}" for _, mean, _, _ in stats]
    best_sgm = min(float(x) for x in sgms)
    best_mean = min(float(x) for x in means)
    best_solved = max(solved for _, _, solved, _ in stats)
    return [
        (
            bold_if(sgm, float(sgm) == best_sgm),
            bold_if(mean, float(mean) == best_mean),
            bold_if(f"{solved}/{n}", solved == best_solved),
        )
        for sgm, mean, (_, _, solved, n) in zip(sgms, means, stats, strict=True)
    ]


def pathwyse_rows(bg_path: Path, pw_path: Path) -> tuple[list[Row], str]:
    """`join_pathwyse` without failed and capped bgspprc runs (`drop_failed`) and
    without `UNBOUNDED_NG`, and the footnote of `split_unbounded`. It holds for
    PathWyse 0.2.0 too: it builds its own ng sets, but ranks by reduced cost, and
    as patched gets bgspprc's on these files (benchmarks/README.md)."""
    rows, note = split_unbounded(join_pathwyse(bg_path, pw_path), any_solved("bgspprc", "pathwyse"))
    return drop_failed(rows, ("bgspprc",), lambda r: f"{r['instance']} ng{r['ng']}"), note


def pathwyse_table(bg_path: Path, pw_path: Path, shift: float = 1.0, tl: float = TIMEOUT) -> str:
    """bgspprc para_bidir_vec vs patched Pathwyse 0.2.0 on `.sppcc`/`.vrp`, in Plato
    style: one row per (set, ng, solver). Timeouts substitute as `tl` seconds
    (never dropped). Cost equality is checked per row; the bg_leq/bg_gt/bg_zero
    tally is printed to stderr (inspect `--rows` for the per-row costs).
    The rows are those of `pathwyse_rows`."""
    rows, note = pathwyse_rows(bg_path, pw_path)

    grouped: dict[tuple[str, str], list[Row]] = defaultdict(list)
    for r in rows:
        grouped[(r["set"], r["ng"])].append(r)

    lines = [
        "| set      | ng | solver   | sgm (s) | mean (s) | solved |",
        "|----------|---:|----------|--------:|---------:|-------:|",
    ]
    for s in [x for x in SET_ORDER if x in INCLUDED_SETS]:
        for ng in NG_ORDER:
            rs = grouped.get((s, ng), [])
            if not rs:
                continue
            for solver, col in (("bgspprc", "bgspprc_s"), ("pathwyse", "pathwyse_s")):
                ts = [tl if r[col] == "" else float(r[col]) for r in rs]
                solved = sum(1 for r in rs if r[col] != "")
                lines.append(
                    f"| {s:<8} | {int(ng):>2} | {solver:<8} | "
                    f"{shifted_geomean(ts, shift):>7.3f} | "
                    f"{arithmetic_mean(ts):>8.3f} | "
                    f"{solved:>3}/{len(rs):<3} |"
                )

    # Cost-agreement check (folded in from the former build_comparison_pathwyse.py).
    # Printed to stderr so stdout stays a clean, pasteable markdown table.
    tags = Counter(r["bg_leq"] for r in rows)
    print(
        f"cost agreement (pathwyse, n={len(rows)}): "
        f"bg_leq={tags.get('bg_leq', 0)}  bg_gt={tags.get('bg_gt', 0)}  "
        f"bg_zero={tags.get('bg_zero', 0)}  blank={tags.get('', 0)}",
        file=sys.stderr,
    )
    return "\n".join(lines) + note


def rcspp_table(bg_path: Path, paper_path: Path, shift: float = SHIFT, tl: float = TIMEOUT) -> str:
    """bgspprc para_bidir_vec vs Petersen & Spoorendonk 2025 paper runtimes per
    ng (`rcspp_cells`), Plato-style; `geo` is the geometric mean without the
    shift, left out at `OLD_SHIFT`."""
    with_geo = shift != OLD_SHIFT
    lines = [
        f"| ng | solver   |    sgm (s) |{'    geo (s) |' if with_geo else ''}   mean (s) "
        "|    solved |",
        f"|---:|----------|-----------:|{'-----------:|' if with_geo else ''}-----------:"
        "|----------:|",
    ]
    for ng, stats, geos in rcspp_cells(bg_path, paper_path, shift, tl):
        printed = [f"{g:.3f}" for g in geos]
        best_geo = min(float(g) for g in printed)
        for solver, (sgm, mean, solved_cell), g in zip(
            ("bgspprc", "paper"), best_cells(stats), printed, strict=True
        ):
            geo = f" {bold_if(g, float(g) == best_geo):>10} |" if with_geo else ""
            lines.append(
                f"| {int(ng):>2} | {solver:<8} | {sgm:>10} |{geo} {mean:>10} | {solved_cell:>9} |"
            )
    return "\n".join(lines)


# The paired comparison (#191), by the method mcfcg's results table uses: the
# ratio's 95% percentile interval from RESAMPLES paired bootstrap resamples of
# the instances, seeded so the tables are reproducible, and per instance
# whether bgspprc is faster, tied or slower.
RESAMPLES = 10_000
SEED = 191
TIE = 1.05  # shifted times within 5% of each other are a tie

# One instance of a paired comparison: (bgspprc time, other time, bgspprc
# solved, other solved), an unsolved run's time charged at the time limit.
Pair = tuple[float, float, bool, bool]


def ratio_ci(
    pairs: list[Pair], shift: float, resamples: int = RESAMPLES, seed: int = SEED
) -> tuple[float, float, float]:
    """(other sgm + shift) / (bgspprc sgm + shift) over `pairs`, and its 95%
    paired percentile bootstrap interval, as (ratio, lo, hi).

    The ratio is exp(mean(log((other + shift) / (bgspprc + shift)))), so a
    resample draws len(pairs) of those per-instance log ratios with
    replacement, keeping each instance's two times together. Indices come
    from random() alone, whose sequence for a seed is stable across Python
    versions."""
    if not pairs:
        raise ValueError("no pairs")
    d = [math.log(o + shift) - math.log(b + shift) for b, o, _, _ in pairs]
    n = len(d)
    rng = random.Random(seed)
    boot = sorted(sum(d[int(rng.random() * n)] for _ in range(n)) for _ in range(resamples))
    lo = math.exp(boot[int(0.025 * resamples)] / n)
    hi = math.exp(boot[int(0.975 * resamples) - 1] / n)
    return math.exp(sum(d) / n), lo, hi


def faster_tied_slower(pairs: list[Pair], shift: float) -> tuple[int, int, int]:
    """Instances where bgspprc is faster, tied, slower. A solved run beats an
    unsolved one; two solved runs, or two unsolved, compare shifted times,
    `TIE` apart."""
    faster = slower = 0
    for b, o, b_solved, o_solved in pairs:
        if b_solved != o_solved:
            faster += b_solved
            slower += o_solved
        else:
            faster += (o + shift) > TIE * (b + shift)
            slower += (b + shift) > TIE * (o + shift)
    return faster, len(pairs) - faster - slower, slower


def bold_if(text: str, best: bool) -> str:
    return f"**{text}**" if best else text


class SummaryCell(NamedTuple):
    """One (set, ng) of the PathWyse comparison, as `summary_table` shows it."""

    set: str
    ng: str
    bg_sgm: float
    pw_sgm: float
    ratio: float  # (pw_sgm + shift) / (bg_sgm + shift): above 1, bgspprc faster
    lo: float
    hi: float
    faster_tied_slower: tuple[int, int, int]
    bg_solved: int
    pw_solved: int
    instances: int


def summary_cells(rows: list[Row], shift: float = 1.0, tl: float = TIMEOUT) -> list[SummaryCell]:
    """Per (set, ng) of `rows` (`pathwyse_rows`): bgspprc's and Pathwyse 0.2.0's
    sgm, the ratio (pw_sgm + shift) / (bg_sgm + shift), above 1 where bgspprc
    is faster, with its 95% CI (`ratio_ci`), the faster / tied / slower counts
    (`faster_tied_slower`) and the solved counts of both."""
    grouped: dict[tuple[str, str], list[Row]] = defaultdict(list)
    for r in rows:
        grouped[(r["set"], r["ng"])].append(r)

    cells = []
    for s in [x for x in SET_ORDER if x in INCLUDED_SETS]:
        for ng in NG_ORDER:
            rs = grouped.get((s, ng), [])
            if not rs:
                continue
            sgm: dict[str, float] = {}
            solved: dict[str, int] = {}
            for col in ("bgspprc_s", "pathwyse_s"):
                ts = [tl if r[col] == "" else float(r[col]) for r in rs]
                sgm[col] = shifted_geomean(ts, shift)
                solved[col] = sum(1 for r in rs if r[col] != "")
            pairs: list[Pair] = [
                (
                    tl if r["bgspprc_s"] == "" else float(r["bgspprc_s"]),
                    tl if r["pathwyse_s"] == "" else float(r["pathwyse_s"]),
                    r["bgspprc_s"] != "",
                    r["pathwyse_s"] != "",
                )
                for r in rs
            ]
            ratio, lo, hi = ratio_ci(pairs, shift)
            if not math.isclose(ratio, (sgm["pathwyse_s"] + shift) / (sgm["bgspprc_s"] + shift)):
                raise ValueError(f"{s} ng{ng}: the paired ratio is not the ratio of the sgms")
            cells.append(
                SummaryCell(
                    s,
                    ng,
                    sgm["bgspprc_s"],
                    sgm["pathwyse_s"],
                    ratio,
                    lo,
                    hi,
                    faster_tied_slower(pairs, shift),
                    solved["bgspprc_s"],
                    solved["pathwyse_s"],
                    len(rs),
                )
            )
    return cells


def summary_table(bg_path: Path, pw_path: Path, shift: float = 1.0, tl: float = TIMEOUT) -> str:
    """The README's table until #156 (PathWyse 0.2.0, superseded by
    `pathwyse11_summary`): one row per `summary_cells` cell. In each row the
    better sgm and solved count are bold, both on a tie: the rows cover
    different instances, so a column has no best."""
    rows, note = pathwyse_rows(bg_path, pw_path)
    lines = [
        "| set      | ng | bgspprc sgm (s) | PathWyse sgm (s) | ratio (95% CI)     "
        "| bgspprc faster / tied / slower | solved (bgspprc / PathWyse) |",
        "|----------|---:|----------------:|-----------------:|-------------------:"
        "|-------------------------------:|----------------------------:|",
    ]
    for c in summary_cells(rows, shift, tl):
        bg_sgm, pw_sgm = f"{c.bg_sgm:.3f}", f"{c.pw_sgm:.3f}"
        best_sgm = min(float(bg_sgm), float(pw_sgm))
        bg_n, pw_n = c.bg_solved, c.pw_solved
        counts = (
            f"{bold_if(str(bg_n), bg_n >= pw_n)} / "
            f"{bold_if(str(pw_n), pw_n >= bg_n)} of {c.instances}"
        )
        ci = f"{c.ratio:.2f}× ({c.lo:.2f}–{c.hi:.2f})"
        fts = " / ".join(str(n) for n in c.faster_tied_slower)
        lines.append(
            f"| {c.set:<8} | {int(c.ng):>2} | "
            f"{bold_if(bg_sgm, float(bg_sgm) == best_sgm):>15} | "
            f"{bold_if(pw_sgm, float(pw_sgm) == best_sgm):>16} | {ci:>18} | "
            f"{fts:>30} | {counts:>27} |"
        )
    return "\n".join(lines) + note


# The prose claims (#195): a number that is the claim itself is written by the
# script too, between marks (`regenerate`), worded so that it stays true
# whatever the rows say.


def ratio_range(ratios: list[float]) -> str:
    """The ratios' range as the tables print them (two decimals), e.g.
    `1.32×–2.35×`, or one value when they print alike."""
    lo, hi = f"{min(ratios):.2f}×", f"{max(ratios):.2f}×"
    return lo if lo == hi else f"{lo}–{hi}"


def speed_claim(leads: list[float], other: str, prep: str, unit: str, units: str) -> str:
    """Whether bgspprc is faster than `other`, from its lead per cell:
    (other sgm + shift) / (bgspprc sgm + shift), above 1 where bgspprc is
    faster. Faster or slower everywhere, by how much (`ratio_range`, always
    above 1); else in how many cells each way, as the tables print them (two
    decimals, so 1.00× ties)."""
    n = len(leads)
    faster = [x for x in leads if round(x, 2) > 1]
    slower = [1 / x for x in leads if round(1 / x, 2) > 1]
    if len(faster) == n:
        return f"{ratio_range(faster)} faster than {other} {prep} every {unit}"
    if len(slower) == n:
        return f"{ratio_range(slower)} slower than {other} {prep} every {unit}"
    tied = n - len(faster) - len(slower)
    if tied == n:
        return f"tied with {other} {prep} every {unit}"
    # Lead with the larger side; leave out a side with no cells.
    sides = [("faster", len(faster)), ("slower", len(slower))]
    if len(slower) > len(faster):
        sides.reverse()
    (word, k), *rest = [*sides, ("tied", tied)]
    claim = f"{word} than {other} {prep} {k} of {n} {units}"
    more = [f"{w} {prep} {c}" for w, c in rest if c]
    return claim + "".join(
        f"{' and' if j == len(more) - 1 else ','} {m}" for j, m in enumerate(more)
    )


def pathwyse_claim(bg_path: Path, pw_path: Path) -> str:
    """The README's claim against PathWyse, after "bgspprc is": how its sgm
    compares (`speed_claim`) and where it solves fewer, over the summary's
    cells."""
    cells = summary_cells(pathwyse_rows(bg_path, pw_path)[0])
    if not cells:
        raise ValueError("no PathWyse cells")
    speed = speed_claim([c.ratio for c in cells], "PathWyse", "in", "cell", "cells")
    fewer = sum(1 for c in cells if c.bg_solved < c.pw_solved)
    # A comma only where the speed part has its own "and".
    joint = ", and" if " and " in speed else " and"
    if not fewer:
        return f"{speed}{joint} solves at least as many instances in each"
    return f"{speed}{joint} solves fewer instances in {fewer} of {len(cells)}"


def rcspp_cells(
    bg_path: Path, paper_path: Path, shift: float = SHIFT, tl: float = TIMEOUT
) -> list[tuple[str, list[tuple[float, float, int, int]], list[float]]]:
    """Per ng of the rcspp join, the (sgm, mean, solved, instances) of bgspprc
    and of the paper's `all_s` times, in that order, then the two geometric
    means without a shift. `TL` cells substitute as
    `tl` seconds. Failed bgspprc runs are left out (`drop_failed`)."""
    rows = drop_failed(
        join_rcspp(bg_path, paper_path),
        ("bgspprc",),
        lambda r: f"{r['instance']} ng{r['ng']}",
    )

    def to_s(v: str) -> float:
        return tl if v == "TL" else float(v)

    grouped: dict[str, list[Row]] = defaultdict(list)
    for r in rows:
        grouped[r["ng"]].append(r)

    cells = []
    for ng in sorted(grouped, key=int):
        rs = grouped[ng]
        stats, geos = [], []
        for col in RCSPP_COLUMNS:
            ts = [to_s(r[col]) for r in rs]
            geos.append(shifted_geomean(ts, 0.0))
            solved = sum(1 for r in rs if r[col] != "TL")
            stats.append((shifted_geomean(ts, shift), arithmetic_mean(ts), solved, len(rs)))
        cells.append((ng, stats, geos))
    return cells


def pull_claim(bg_path: Path, paper_path: Path, shift: float = SHIFT) -> str:
    """The README's claim against parallel pull labelling, after "it is": how
    bgspprc's sgm compares with the paper's per ng of the rcspp table
    (`speed_claim`)."""
    cells = rcspp_cells(bg_path, paper_path, shift)
    if not cells:
        raise ValueError("no rcspp cells")
    leads = [(paper[0] + shift) / (bg[0] + shift) for _, (bg, paper), _ in cells]
    return speed_claim(leads, "parallel pull labelling", "at", "ng", "ng")


def instance_ranges(names: list[str]) -> str:
    """Instance names with runs of consecutive numbers under one prefix
    shortened, e.g. `R209–R211, RC101–RC108 and RC201–RC208`."""

    def key(name: str) -> tuple[str, int, str]:
        m = re.fullmatch(r"(.*?)(\d+)", name)
        return (m[1], int(m[2]), name) if m else (name, -1, name)

    runs: list[list[str]] = []
    prev: tuple[str, int, str] | None = None
    for k in sorted(map(key, set(names))):
        if prev and prev[1] >= 0 and k[0] == prev[0] and k[1] == prev[1] + 1:
            runs[-1].append(k[2])
        else:
            runs.append([k[2]])
        prev = k
    parts = [r[0] if len(r) == 1 else f"{r[0]}–{r[-1]}" for r in runs]
    return parts[0] if len(parts) == 1 else f"{', '.join(parts[:-1])} and {parts[-1]}"


def coverage_lines(csv_path: Path) -> str:
    """docs/results.md's note under the pull labelling table, per ng that a
    failed `BG_MODE` rcspp run cuts: `drop_failed` leaves those instances
    out of the table, so the line says how many are left and which. No line
    when every run has a result. (The PathWyse table reads its own CSVs and
    names its exclusions on stderr; no page shows the other modes.)"""
    with open(csv_path) as f:
        rows = [r for r in csv.DictReader(f) if SET_DISPLAY.get(r["set"]) == "rcspp"]
    instances: dict[str, set[str]] = defaultdict(set)
    failed: dict[str, list[str]] = defaultdict(list)
    for r in rows:
        if r["mode"] != BG_MODE:
            continue
        instances[r["ng"]].add(r["instance"])
        if bg_status(r) not in RESULT_STATUSES:
            failed[r["ng"]].append(r["instance"])
    lines = []
    for ng in NG_ORDER:
        if not failed.get(ng):
            continue
        total = len(instances[ng])
        lines.append(
            f"- At ng = {ng} the table covers {total - len(set(failed[ng]))} of {total}"
            f" instances: `{BG_MODE}` has no result for {instance_ranges(failed[ng])}."
        )
    return "\n".join(lines)


# ── The gap study (#265, #279): run_gap_study.py's merged CSVs ──

# The committed rows, STUDY/ARM.csv and STUDY/gap0/ARM.csv as in DIR/results.
GAP_DIR = ROOT / "gap-study"
# The shift of the gap tables' geometric means, in seconds (#298).
GAP_SHIFT = SHIFT
# The CLI prints its times in ms to one decimal: 0.1 ms, in seconds.
GAP_RESOLUTION = 1e-4
# The arms' gaps, as run_gap_study.py names them, in table order, then the
# rows of root gap 0 (DIR/results/STUDY/gap0/), which run at 1× only.
GAP_SCALES = {"x1": "1", "x0.5": "1/2", "x0.25": "1/4"}
GAP_ZERO = "0"
GAP_THREADS = ("par", "t2")
SOLOMON_CLASSES = ("C1", "C2", "R1", "R2", "RC1", "RC2")
# Per study: the step's time column, in ms, and its name in the tables.
GAP_STEPS = {"fix": ("fix_ms", "T_fix"), "elim": ("elim_ms", "T_elim")}
# Per study: the step in the claims' prose, and what tells its rows apart.
GAP_WORDS = {
    "fix": ("fixing", "(instance, ng, gap, threads)"),
    "elim": ("elimination", "(instance, ng, gap, arm)"),
}


class GapArm(NamedTuple):
    """An arm of run_gap_study.py, from its name (`par-bound-jumps-x0.5`)."""

    threads: str  # par or t2
    variant: str  # elim: bound or label, jumps or nojumps; fix: ""
    scale: str  # a key of GAP_SCALES


def gap_arm(name: str) -> GapArm:
    parts = name.split("-")
    if len(parts) < 2 or parts[0] not in GAP_THREADS or parts[-1] not in GAP_SCALES:
        raise ValueError(f"not an arm of run_gap_study.py: {name}")
    return GapArm(parts[0], "-".join(parts[1:-1]), parts[-1])


def solomon_class(instance: str) -> str:
    """C1, C2, R1, R2, RC1 or RC2 of a Solomon instance's name."""
    m = re.fullmatch(r"(RC|R|C)([12])\d\d", instance)
    if not m:
        raise ValueError(f"not a Solomon instance: {instance}")
    return m[1] + m[2]


def closed_share(direction: str) -> Callable[[Row], float]:
    """The share of the grid's buckets closed to labels of a direction."""

    def share(r: Row) -> float:
        n = int(r["n_buckets"])
        return int(r[f"gap_closed_{direction}_buckets"]) / n if n else 0.0

    return share


def column_share(column: str) -> Callable[[Row], float]:
    return lambda r: float(r[column])


# Per study, the shares its tables show: a header and how to read it off a row.
GAP_SHARES: dict[str, tuple[tuple[str, Callable[[Row], float]], ...]] = {
    "elim": (
        ("% arcs elim.", column_share("gap_eliminated_share")),
        ("% jump arcs", column_share("gap_jump_share")),
    ),
    "fix": (
        ("% fixed", column_share("gap_fixed_share")),
        ("% closed fw", closed_share("fw")),
        ("% closed bw", closed_share("bw")),
    ),
}


def gap_rows(results: Path, study: str) -> list[Row]:
    """Every row of a study's merged CSVs under `results` (run_gap_study.py's
    DIR/results), each with `gap_group`: its arm's gap (a value of
    GAP_SCALES), or GAP_ZERO for the rows of gap0/."""
    rows = []
    for where, zero in ((results / study, False), (results / study / "gap0", True)):
        for path in sorted(where.glob("*.csv")):
            with open(path) as f:
                for r in csv.DictReader(f):
                    r["gap_group"] = GAP_ZERO if zero else GAP_SCALES[gap_arm(r["mode"]).scale]
                    rows.append(r)
    if not rows:
        raise ValueError(f"no rows under {results / study}: run run_gap_study.py's report")
    return rows


class GapTimes(NamedTuple):
    """A solved row's times in seconds: the first solve, the step, the second."""

    t0: float
    step: float
    t1: float


def gap_times(r: Row, study: str) -> GapTimes:
    try:
        return GapTimes(
            float(r["solve_s"]),
            float(r[GAP_STEPS[study][0]]) / 1000,
            float(r["resolve_ms"]) / 1000,
        )
    except ValueError:
        raise ValueError(
            f"{r['mode']} {r['instance']} ng{r['ng']}: solved, without its times"
        ) from None


GapKey = tuple[str, str, str, str]  # ng, gap group, threads, variant


def gap_groups(rows: list[Row]) -> list[tuple[GapKey, list[Row]]]:
    """`rows` by (ng, gap, threads, variant), in table order."""
    grouped: dict[GapKey, list[Row]] = defaultdict(list)
    for r in rows:
        arm = gap_arm(r["mode"])
        grouped[(r["ng"], r["gap_group"], arm.threads, arm.variant)].append(r)
    gaps = [*GAP_SCALES.values(), GAP_ZERO]

    def order(k: GapKey) -> tuple[int, str, int, int, str]:
        ng = NG_ORDER.index(k[0]) if k[0] in NG_ORDER else len(NG_ORDER)
        return ng, k[0], gaps.index(k[1]), GAP_THREADS.index(k[2]), k[3]

    return [(k, grouped[k]) for k in sorted(grouped, key=order)]


def markdown(head: list[str], body: list[list[str]], left: int) -> list[str]:
    """A markdown table, each column padded to its width; the first `left`
    columns are aligned left, the rest right."""
    widths = [max(len(c) for c in col) for col in zip(head, *body, strict=True)]

    def line(cells: list[str]) -> str:
        padded = (
            c.ljust(w) if i < left else c.rjust(w)
            for i, (c, w) in enumerate(zip(cells, widths, strict=True))
        )
        return "| " + " | ".join(padded) + " |"

    rule = (
        "|"
        + "|".join("-" * (w + 1) + ("-" if i < left else ":") for i, w in enumerate(widths))
        + "|"
    )
    return [line(head), rule, *map(line, body)]


def share_cell(values: list[float]) -> str:
    """The median of shares, and their range, in percent."""
    if not values:
        return ""
    lo, med, hi = min(values), statistics.median(values), max(values)
    return f"{100 * med:.1f} ({100 * lo:.1f}–{100 * hi:.1f})"


def means(values: list[float]) -> tuple[float, float]:
    """The geometric mean shifted by GAP_SHIFT, and unshifted."""
    return shifted_geomean(values, GAP_SHIFT), shifted_geomean(values, 0.0)


def means_cell(m: tuple[float, float]) -> str:
    return f"{m[0]:.4f} / {m[1]:.4f}"


def ratio_cell(num: tuple[float, float], den: tuple[float, float]) -> str:
    """Each mean's ratio; none over a mean of times recorded as 0 (under half
    the CLI's 0.1 ms: a shifted mean of them is 0 but for rounding)."""
    return " / ".join(
        f"{n / d:.2f}" if d >= GAP_RESOLUTION / 2 else "–" for n, d in zip(num, den, strict=True)
    )


GapRun = tuple[str, str, str]  # arm, instance, ng


def gap_differences(out: Path | None, study: str, rows: list[Row]) -> dict[GapRun, list[str]]:
    """Per (arm, instance, ng), the runs whose second solve's cost differs
    from the first's: every run under DIR/STUDY/RUN/ARM.csv (`out` is DIR;
    None for the committed rows, whose runs are not committed), since a merged
    row keeps one run's `cost_check`, and the merged `rows` themselves."""
    found: dict[GapRun, list[str]] = defaultdict(list)
    runs = [(p.parent.name, p) for p in sorted((out / study).glob("*/*.csv"))] if out else []
    for run, path in runs:
        with open(path) as f:
            for r in csv.DictReader(f):
                if r["status"] == "OK" and r["cost_check"] != "ok":
                    said = f"{run}: cost {r['cost']}, then {r['resolve_cost']}"
                    found[(r["mode"], r["instance"], r["ng"])].append(said)
    for r in rows:
        key = (r["mode"], r["instance"], r["ng"])
        if r["status"] == "OK" and r["cost_check"] != "ok" and key not in found:
            found[key].append(f"merged: cost {r['cost']}, then {r['resolve_cost']}")
    return found


class GapMeans(NamedTuple):
    """A group's `means` of each time, and of the step and the second solve
    together."""

    t0: tuple[float, float]
    step: tuple[float, float]
    t1: tuple[float, float]
    after: tuple[float, float]


def gap_means(solved: list[Row], study: str) -> GapMeans:
    times = [gap_times(r, study) for r in solved]
    return GapMeans(
        means([t.t0 for t in times]),
        means([t.step for t in times]),
        means([t.t1 for t in times]),
        means([t.step + t.t1 for t in times]),
    )


def gap_table(rows: list[Row], study: str, differ: dict[GapRun, list[str]]) -> str:
    """One line per (ng, gap, threads, variant) of `rows` (`gap_rows`): the
    rows solved, the means of each time and their ratios, each share's median
    and range, the peak memory and the rows of which a run (`differ`, from
    `gap_differences`) had a second solve's cost differ
    from the first's."""
    _, step = GAP_STEPS[study]
    shares = GAP_SHARES[study]
    head = [
        "ng",
        "gap",
        "threads",
        *(("elimination", "jump arcs") if study == "elim" else ()),
        "solved",
        "T0 (s)",
        f"{step} (s)",
        "T1 (s)",
        "T0/T1",
        f"({step}+T1)/T0",
        *(h for h, _ in shares),
        "mem geo (MiB)",
        "mem max (MiB)",
        "cost ≠",
    ]
    body = []
    for (ng, gap, threads, variant), rs in gap_groups(rows):
        solved = [r for r in rs if r["status"] == "OK"]
        cells = ["", "", "", "", ""]
        if solved:
            m = gap_means(solved, study)
            cells = [
                means_cell(m.t0),
                means_cell(m.step),
                means_cell(m.t1),
                ratio_cell(m.t0, m.t1),
                ratio_cell(m.after, m.t0),
            ]
        mib = [int(r["peak_kib"]) / 1024 for r in solved if r["peak_kib"]]
        memory = [f"{shifted_geomean(mib, 0.0):.1f}", f"{max(mib):.1f}"] if mib else ["", ""]
        n_differ = sum(1 for r in rs if (r["mode"], r["instance"], r["ng"]) in differ)
        body.append(
            [
                ng,
                gap,
                threads,
                *(variant.split("-") if study == "elim" else ()),
                f"{len(solved)}/{len(rs)}",
                *cells,
                *(share_cell([f(r) for r in solved]) for _, f in shares),
                *memory,
                str(n_differ),
            ]
        )
    return "\n".join(markdown(head, body, 5 if study == "elim" else 3))


def gap_class_table(rows: list[Row], study: str, header: str, share: Callable[[Row], float]) -> str:
    """A share's median and range per Solomon class, one line per (ng, gap,
    variant) of `rows` (`gap_rows`) solved on every thread (`par`: the shares
    do not depend on the threads). Of elimination's jump arcs, only the arms
    that add them."""
    solved = [r for r in rows if r["status"] == "OK" and gap_arm(r["mode"]).threads == "par"]
    if header == "% jump arcs":
        solved = [r for r in solved if gap_arm(r["mode"]).variant.endswith("-jumps")]
    head = ["ng", "gap", *(("arm",) if study == "elim" else ()), *SOLOMON_CLASSES]
    body = []
    for (ng, gap, _, variant), rs in gap_groups(solved):
        by_class: dict[str, list[float]] = defaultdict(list)
        for r in rs:
            by_class[solomon_class(r["instance"])].append(share(r))
        body.append(
            [
                ng,
                gap,
                *((variant,) if study == "elim" else ()),
                *(share_cell(by_class[c]) for c in SOLOMON_CLASSES),
            ]
        )
    return "\n".join(markdown(head, body, 3 if study == "elim" else 2))


GAP_NOTES = {
    "elim": (
        "Arc elimination (#265): the exact solve (T0), elimination at the gap"
        " (T_elim) and the solve again at the same costs (T1). `bound` is"
        " bound-based elimination, `label` label-based (--eliminate-label-based);"
        " jump arcs `nojumps` is --no-jump-arcs: elimination then keeps the arcs"
        " the jump arcs would stand in for (#274), so it eliminates fewer."
        " `% jump arcs` is the jump arcs added, as a share of the bucket arcs."
    ),
    "fix": (
        "Bucket fixing (#279): the exact solve (T0), fixing at the gap (T_fix)"
        " and the solve again at the same costs (T1). `% closed` is the share of"
        " the grid's buckets closed to forward and to backward labels."
    ),
}
GAP_NOTE = (
    "The gap is a share of the root gap θ = UB − LB (root_bounds.csv); gap 0"
    " is the rows whose θ is 0, apart. Threads: `par` every thread, `t2` two."
    " `solved` counts the rows whose whole run finished within the time limit;"
    " the times are over those, each the geometric mean shifted by"
    f" {GAP_SHIFT:g} s / the unshifted one, and the ratios are those of the"
    " means. A share is the median over the solved rows (min–max), in percent."
    " Memory is the peak of the whole run, over the solved rows. `cost ≠` counts"
    " the rows of which a run's second solve had a cost other than the first's"
    " (listed below the tables); of the committed rows, only the run a row keeps"
    " the costs of."
)


def gap_status(rows: list[Row], study: str) -> str:
    """A clause: how many of a study's `rows` were solved, and in how many the
    run whose costs the row keeps ended its second solve at another cost."""
    solved = [r for r in rows if r["status"] == "OK"]
    differ = len(gap_differences(None, study, rows))
    said = "all" if len(solved) == len(rows) else f"{len(solved)} of"
    costs = "none" if not differ else str(differ)
    return (
        f"{said} {len(rows)} rows {GAP_WORDS[study][1]} finished within"
        f" {TIMEOUT:g} s; each keeps the costs of one run, and in {costs} of them"
        " the second solve ended at another cost than the first"
    )


def gap_pay(rows: list[Row], study: str, zero: bool) -> str:
    """A clause on the rows of root gap 0 (`zero`) or the others: the range of
    the table's ratios over its lines, of the shifted means and of the others,
    and the rows on which the step and the second solve together took less than
    the first."""
    step = GAP_STEPS[study][1]
    solved = [r for r in rows if r["status"] == "OK" and (r["gap_group"] == GAP_ZERO) == zero]
    if not solved:
        return "no row was solved"
    lines = [gap_means(rs, study) for _, rs in gap_groups(solved)]

    def spans(pairs: list[tuple[tuple[float, float], tuple[float, float]]]) -> list[str]:
        # As in `ratio_cell`, no ratio over a mean of times recorded as 0.
        found = [[n[i] / d[i] for n, d in pairs if d[i] >= GAP_RESOLUTION / 2] for i in (0, 1)]
        return [f"{min(of):.2f}–{max(of):.2f}" for of in found if of]

    speedup = spans([(m.t0, m.t1) for m in lines])
    after = spans([(m.after, m.t0) for m in lines])
    if len(speedup) < 2 or len(after) < 2:
        return "the solves were too quick to compare"
    paid = sum(1 for t in (gap_times(r, study) for r in solved) if t.step + t.t1 < t.t0)
    return (
        f"T0/T1 is {speedup[0]} over the table's lines with the means' shift and"
        f" {speedup[1]} without, and {step} + T1 is {after[0]} and {after[1]} times"
        f" T0; {step} + T1 is below T0 on {paid} of {len(solved)} rows"
        f" {GAP_WORDS[study][1]}"
    )


def gap_verdict(rows: list[Row], study: str) -> str:
    """A clause: the table's lines on which the step and the second solve
    together take less than the first, by the shifted means or the others."""
    solved = [r for r in rows if r["status"] == "OK"]
    lines = [gap_means(rs, study) for _, rs in gap_groups(solved)]
    paid = sum(1 for m in lines if any(a < t for a, t in zip(m.after, m.t0, strict=True)))
    return (
        f"{GAP_WORDS[study][0]} pays for itself on {paid or 'none'} of"
        f" {len(lines)} combinations of ng, gap and arm, by either mean"
    )


def gap_elim_shares(rows: list[Row]) -> str:
    """A clause: the range over ng and gap of the median share of bucket arcs
    each arm eliminates, on every thread, without the rows of root gap 0."""
    medians: dict[str, list[float]] = defaultdict(list)
    solved = [r for r in rows if r["status"] == "OK" and r["gap_group"] != GAP_ZERO]
    for (_, _, threads, variant), rs in gap_groups(solved):
        if threads == "par":
            shares = [float(r["gap_eliminated_share"]) for r in rs]
            medians[variant].append(100 * statistics.median(shares))

    def said(variant: str) -> str:
        found = medians[variant]
        return f"{min(found):.1f}–{max(found):.1f} %" if found else "no share"

    return (
        f"bound-based elimination removes a median of {said('bound-jumps')} of the"
        f" bucket arcs with jump arcs and {said('bound-nojumps')} without, label-based"
        f" {said('label-jumps')} and {said('label-nojumps')}"
    )


def gap_fix_shares(rows: list[Row]) -> str:
    """A clause, without the rows of root gap 0: the range over ng and gap of
    the median share of buckets fixed and closed, on `par` alone, and the rows
    of either thread count with none fixed, by the time windows' width (the
    digit of the Solomon class)."""
    solved = [r for r in rows if r["status"] == "OK" and r["gap_group"] != GAP_ZERO]
    groups = [rs for (_, _, threads, _), rs in gap_groups(solved) if threads == "par"]
    if not groups:
        return "no row was solved"

    def said(share: Callable[[Row], float]) -> str:
        medians = [100 * statistics.median([share(r) for r in rs]) for rs in groups]
        return f"{min(medians):.1f}–{max(medians):.1f} %"

    fixed, forward, backward = (said(share) for _, share in GAP_SHARES["fix"])

    def none(width: str) -> str:
        of = [r for r in solved if solomon_class(r["instance"])[-1] == width]
        return f"{sum(1 for r in of if int(r['gap_fixed_buckets']) == 0)} of the {len(of)} rows"

    return (
        f"a median of {fixed} of the buckets is fixed, {forward} closed to forward"
        f" and {backward} to backward labels; no bucket is fixed on {none('2')}"
        f" {GAP_WORDS['fix'][1]} with wide time windows (the classes ending in 2)"
        f" and on {none('1')} with tight ones"
    )


# The first solve's counts of labels and the second's, which fixing can lower.
GAP_WORK = (
    ("n_labels_created", "resolve_labels_created"),
    ("n_dominance_checks", "resolve_dominance_checks"),
    ("n_non_dominated", "resolve_non_dominated"),
)


def same_work(r: Row) -> bool:
    """Whether the second solve's counts of labels are all the first's."""
    return all(int(r[a]) == int(r[b]) for a, b in GAP_WORK)


def gap_fix_work(rows: list[Row]) -> str:
    """A clause: on how many rows the second solve's counts of labels
    (GAP_WORK) are all the first's, with a root gap and without, and the most
    a count changes on the others."""
    solved = [r for r in rows if r["status"] == "OK"]

    def said(zero: bool) -> str:
        of = [r for r in solved if (r["gap_group"] == GAP_ZERO) == zero]
        return f"{sum(map(same_work, of))} of {len(of)} rows"

    changes = [
        abs(int(r[b]) - int(r[a])) / max(int(r[a]), 1)
        for r in solved
        if not same_work(r)
        for a, b in GAP_WORK
    ]
    others = ""
    if changes:
        others = f"; on the others no count changes by more than {100 * max(changes):.2f} %"
    return (
        "the second solve creates, compares and keeps exactly as many labels as the"
        f" first on {said(zero=False)} with a root gap and {said(zero=True)} without"
        f"{others}"
    )


def gap_fix_zero_step(rows: list[Row]) -> str:
    """A clause on the rows of root gap 0: the longest fixing step, and on how
    many of the rows where it and the second solve took less than the first the
    second did the same work."""
    solved = [r for r in rows if r["status"] == "OK" and r["gap_group"] == GAP_ZERO]
    if not solved:
        return "no row was solved"
    times = [(r, gap_times(r, "fix")) for r in solved]
    paid = [r for r, t in times if t.step + t.t1 < t.t0]
    return (
        f"T_fix is at most {1000 * max(t.step for _, t in times):.1f} ms, and on"
        f" {sum(map(same_work, paid))} of the {len(paid)} rows below T0 the second"
        " solve's counts of labels are the first's"
    )


def gap_page_rows(study: str) -> list[Row]:
    """A study's committed rows, each of which must have a result."""
    found = gap_rows(GAP_DIR, study)
    for r in found:
        if r["status"] not in RESULT_STATUSES:
            raise ValueError(f"no result: {r['mode']} {r['instance']} ng{r['ng']}: {r['status']}")
    return found


def gap_fix_page() -> dict[str, Callable[[], str]]:
    """The results page's tables and claims on fixing, by mark, from the
    committed rows."""

    def rows() -> list[Row]:
        return gap_page_rows("fix")

    def with_gap() -> list[Row]:
        return [r for r in rows() if r["gap_group"] != GAP_ZERO]

    def classes(which: int) -> str:
        return gap_class_table(rows(), "fix", *GAP_SHARES["fix"][which])

    return {
        "gap-fix": lambda: gap_table(rows(), "fix", gap_differences(None, "fix", rows())),
        "gap-fix-fixed": lambda: classes(0),
        "gap-fix-closed-fw": lambda: classes(1),
        "gap-fix-closed-bw": lambda: classes(2),
        "gap-fix-status-claim": lambda: gap_status(rows(), "fix"),
        "gap-fix-pay-claim": lambda: gap_pay(rows(), "fix", zero=False),
        "gap-fix-zero-claim": lambda: gap_pay(rows(), "fix", zero=True),
        "gap-fix-zero-step-claim": lambda: gap_fix_zero_step(rows()),
        "gap-fix-shares-claim": lambda: gap_fix_shares(rows()),
        "gap-fix-work-claim": lambda: gap_fix_work(rows()),
        "gap-fix-verdict-claim": lambda: gap_verdict(with_gap(), "fix"),
    }


def gap_elim_page() -> dict[str, Callable[[], str]]:
    """The results page's tables and claims on elimination, by mark, from the
    committed rows."""

    def rows() -> list[Row]:
        return gap_page_rows("elim")

    def at_gap(zero: bool) -> list[Row]:
        return [r for r in rows() if (r["gap_group"] == GAP_ZERO) == zero]

    def classes(which: int) -> str:
        return gap_class_table(rows(), "elim", *GAP_SHARES["elim"][which])

    return {
        "gap-elim": lambda: gap_table(rows(), "elim", gap_differences(None, "elim", rows())),
        "gap-elim-arcs": lambda: classes(0),
        "gap-elim-jumps": lambda: classes(1),
        "gap-elim-status-claim": lambda: gap_status(rows(), "elim"),
        "gap-elim-pay-claim": lambda: gap_pay(rows(), "elim", zero=False),
        "gap-elim-zero-claim": lambda: gap_pay(rows(), "elim", zero=True),
        "gap-elim-shares-claim": lambda: gap_elim_shares(rows()),
        "gap-elim-verdict-claim": lambda: gap_verdict(at_gap(zero=False), "elim"),
        "gap-elim-zero-verdict-claim": lambda: gap_verdict(at_gap(zero=True), "elim"),
    }


def gap_report(out: Path | None, study: str) -> str:
    """A study's tables (`gap_table`, a `gap_class_table` per share), their
    notes and the runs whose costs differ; `out` is run_gap_study.py's DIR, or
    None for the committed rows (GAP_DIR)."""
    rows = gap_rows(out / "results" if out else GAP_DIR, study)
    differ = gap_differences(out, study, rows)
    for r in rows:
        if r["status"] not in RESULT_STATUSES:
            print(
                f"no result: {r['mode']} {r['instance']} ng{r['ng']}: {r['status']}",
                file=sys.stderr,
            )
    parts = [gap_table(rows, study, differ), f"{GAP_NOTES[study]} {GAP_NOTE}"]
    for header, share in GAP_SHARES[study]:
        parts += [
            f"{header} by Solomon class, on `par`:",
            gap_class_table(rows, study, header, share),
        ]
    listed = [
        f"- {arm} {instance} ng{ng}: {'; '.join(said)}"
        for (arm, instance, ng), said in sorted(differ.items())
    ]
    if listed:
        parts.append("Second solve of another cost:\n" + "\n".join(listed))
    return "\n\n".join(parts)


MARK = re.compile(r"<!-- compute_means: (\S+) -->")
MARK_END = "<!-- compute_means: end -->"
# A claim inside a line of prose: its opening mark, the text, the end mark.
INLINE = re.compile(r"<!-- compute_means: (\S+) -->(.*?)<!-- compute_means: end -->")


class MarkError(Exception):
    """A marked file that cannot be read: a mark without its end, or naming
    nothing the script makes."""


# ── The prize-collecting family (#341) ──

PC_INSTANCES = 96
PC_ARMS = ("t2", "par", "PWBucket")
PC_SYMMETRIC = "sym-t1"  # an arm of the instances without time windows alone (#393)
PC_OPTIMA = ROOT / "prize_collecting_optima.csv"
PC_RECORD = ROOT / "instances" / "prize_collecting" / "PC_results.csv"
PC_DIR = ROOT / "prize-collecting"  # the committed run's {main,long}/ARM.csv
PC_SHIFT = SHIFT
PC_TOLERANCE = 1e-3 + 1e-9  # the costs are whole numbers, printed to 0.001
PC_PROFILE = (1, 2, 5, 10, 100)
PC_NAME = re.compile(r"-n(?P<size>\d+)-c(?P<capacity>\d+)-nl(?P<limit>\d+)-tw(?P<tw>\d)$")
PC_CLASSES = (
    ("tw", "time windows"),
    ("limit", "node limit"),
    ("capacity", "capacity"),
    ("size", "size"),
)

PcRows = dict[str, dict[str, Row]]  # arm -> instance -> row


def pc_references(record: Path) -> dict[str, float]:
    """The proven optima of the record's PC_results.csv, and those bgspprc
    proved beyond it (prize_collecting_optima.csv)."""
    with open(record, newline="") as f:
        optima = {
            r["instance"]: float(r["objective"])
            for r in csv.DictReader(f)
            if r["solution_status"] == "Optimal"
        }
    with open(PC_OPTIMA, newline="") as f:
        return optima | {r["instance"]: float(r["objective"]) for r in csv.DictReader(f)}


def pc_rows(results: Path, which: str) -> PcRows:
    """The rows of a pass, `main` or `long`: an arm without a CSV has none."""
    rows: PcRows = {arm: {} for arm in (*PC_ARMS, PC_SYMMETRIC)}
    for arm in rows:
        path = results / which / f"{arm}.csv"
        if path.exists():
            with open(path, newline="") as f:
                rows[arm] = {r["instance"]: r for r in csv.DictReader(f)}
    return rows


def pc_proven(rows: dict[str, Row]) -> set[str]:
    return {name for name, r in rows.items() if r["status"] == "OK"}


def pc_class(instance: str) -> dict[str, str]:
    m = PC_NAME.search(instance)
    if m is None:
        raise ValueError(f"{instance} is not named as the prize-collecting family is")
    return m.groupdict()


def pc_counts(main: PcRows, long: PcRows) -> str:
    """Instances proven at the main pass's limit, and by the end of the long
    pass, whose rows are those the main pass did not prove; then the statuses
    of the rest of the main pass."""
    ran = [a for a in PC_ARMS if main[a]]
    limit = next(iter(main[ran[0]].values()))["limit_s"]
    head = ["arm", f"proven in {limit} s", "no windows", "windows"]
    long_limit = next((r["limit_s"] for a in ran for r in long[a].values()), "")
    if long_limit:
        head += [f"proven in {long_limit} s", "no windows", "windows"]
    head.append(f"the others at {limit} s")

    def cells(proven: set[str], names: Iterable[str]) -> list[str]:
        out = [f"{len(proven)}/{len(set(names))}"]
        for tw in "01":
            half = {n for n in names if pc_class(n)["tw"] == tw}
            out.append(f"{len(proven & half)}/{len(half)}")
        return out

    body = []
    for arm in ran:
        proven = pc_proven(main[arm])
        line = [arm, *cells(proven, main[arm])]
        if long_limit:
            line += cells(proven | pc_proven(long[arm]), main[arm]) if long[arm] else ["", "", ""]
        rest = Counter(r["status"] for r in main[arm].values() if r["status"] != "OK")
        body.append([*line, ", ".join(f"{n} {s}" for s, n in sorted(rest.items()))])
    return "\n".join(markdown(head, body, 1))


def pc_means(main: PcRows) -> str:
    """Each bgspprc arm against PWBucket over the rows both prove: the setup
    and solve time's and the wall time's geometric means, shifted and not."""
    head = ["arm", "rows both prove", "time", f"arm sgm {PC_SHIFT:g} s", "PWBucket", "ratio"]
    head += ["arm geo", "PWBucket", "ratio"]
    body = []
    for arm in PC_ARMS[:-1]:
        both = sorted(pc_proven(main[arm]) & pc_proven(main["PWBucket"]))
        if not both:
            continue
        for column, name in (("time_s", "setup and solve"), ("wall_s", "wall")):
            line = [arm, str(len(both)), name]
            for shift in (PC_SHIFT, 0.0):
                ours, theirs = (
                    shifted_geomean([float(main[a][n][column]) for n in both], shift)
                    for a in (arm, "PWBucket")
                )
                ratio = f"{theirs / ours:.2f}" if ours > 0 else "–"
                line += [f"{ours:.3f}", f"{theirs:.3f}", ratio]
            body.append(line)
    return "\n".join(markdown(head, body, 3))


def pc_profile(main: PcRows) -> str:
    """The share of all instances an arm proves within a factor of the fastest
    arm's time: t2 and par each against PWBucket alone."""
    head = ["arms", "arm", *(f"≤ {f}×" for f in PC_PROFILE), "proven"]
    body = []
    for arm in PC_ARMS[:-1]:
        if not (main[arm] and main["PWBucket"]):
            continue
        pair = (arm, "PWBucket")
        times = {a: {n: float(main[a][n]["time_s"]) for n in pc_proven(main[a])} for a in pair}
        for a in pair:
            line = [f"{arm}, PWBucket", a]
            for factor in PC_PROFILE:
                within = sum(
                    t <= factor * min(times[b].get(n, math.inf) for b in pair)
                    for n, t in times[a].items()
                )
                line.append(f"{100 * within / len(main[a]):.0f}%")
            body.append([*line, f"{100 * len(times[a]) / len(main[a]):.0f}%"])
    return "\n".join(markdown(head, body, 2))


def pc_memory(main: PcRows) -> str:
    """Peak memory in MiB over the rows every arm proves, and over all rows."""
    ran = [a for a in PC_ARMS if main[a]]
    common = set.intersection(*(pc_proven(main[a]) for a in ran))
    body = []
    for arm in ran:
        peaks = {n: int(r["peak_kib"]) / 1024 for n, r in main[arm].items() if r["peak_kib"]}
        shared = [peaks[n] for n in sorted(common) if n in peaks]
        geo = f"{shifted_geomean(shared, 0.0):.0f}" if shared else ""
        most = f"{max(shared):.0f}" if shared else ""
        body.append([arm, geo, most, f"{max(peaks.values()):.0f}" if peaks else ""])
    head = ["arm", f"geo MiB, {len(common)} rows all prove", "max of them", "max of all"]
    return "\n".join(markdown(head, body, 1))


def pc_by_class(main: PcRows) -> str:
    """Per value of each class: the instances each arm proves, and t2 and
    PWBucket's shifted means over the rows both prove."""
    ran = [a for a in PC_ARMS if main[a]]
    means_of = [a for a in ("t2", "PWBucket") if a in ran]
    names = sorted(set().union(*(main[a] for a in ran)))
    both = set.intersection(*(pc_proven(main[a]) for a in means_of))
    head = ["class", "", "instances", *(f"{a} proven" for a in ran), "both"]
    head += [f"{a} sgm" for a in means_of]
    body = []
    for key, title in PC_CLASSES:
        for value in sorted({pc_class(n)[key] for n in names}, key=int):
            group = {n for n in names if pc_class(n)[key] == value}
            shown = {"0": "no", "1": "yes"}[value] if key == "tw" else value
            shared = sorted(group & both)
            line = [title, shown, str(len(group))]
            line += [str(len(group & pc_proven(main[a]))) for a in ran]
            line.append(str(len(shared)))
            for a in means_of:
                times = [float(main[a][n]["time_s"]) for n in shared]
                line.append(f"{shifted_geomean(times, PC_SHIFT):.3f}" if times else "")
            body.append(line)
    return "\n".join(markdown(head, body, 2))


def pc_symmetric(main: PcRows) -> str:
    """Symmetric mode on one thread beside the arms on two, over the instances
    without time windows: what each proves, all and per class, and the shifted
    means over the rows that all of them prove."""
    arms = [a for a in ("t2", PC_SYMMETRIC, "PWBucket") if main[a]]
    names = {n for n in main[PC_SYMMETRIC] if pc_class(n)["tw"] == "0"}
    if any(names - main[a].keys() for a in arms):
        raise ValueError("an arm lacks rows of the instances without time windows")
    every = names.intersection(*(pc_proven(main[a]) for a in arms))
    head = ["class", "", "instances", *(f"{a} proven" for a in arms), "all prove"]
    head += [f"{a} sgm" for a in arms]
    groups = [("all", "", names)]
    for key, title in PC_CLASSES:
        if key != "tw":
            for value in sorted({pc_class(n)[key] for n in names}, key=int):
                groups.append((title, value, {n for n in names if pc_class(n)[key] == value}))
    body = []
    for title, value, group in groups:
        line = [title, value, str(len(group))]
        line += [str(len(group & pc_proven(main[a]))) for a in arms]
        line.append(str(len(group & every)))
        for a in arms:
            times = [float(main[a][n]["time_s"]) for n in sorted(group & every)]
            line.append(f"{shifted_geomean(times, PC_SHIFT):.3f}" if times else "")
        body.append(line)
    return "\n".join(markdown(head, body, 2))


def pc_tables(results: Path) -> str:
    """Every table of the family, without the record."""
    main, long = pc_rows(results, "main"), pc_rows(results, "long")
    if not any(main.values()):
        raise ValueError(f"no rows in {results / 'main'}")
    symmetric = f"Without time windows, symmetric mode on one thread, shifted by {PC_SHIFT:g} s"
    if not any(main[a] for a in PC_ARMS):
        return f"{symmetric}:\n\n{pc_symmetric(main)}"
    parts = [
        ("Proven elementary optima", pc_counts(main, long)),
        (f"Times in seconds, geometric means shifted by {PC_SHIFT:g} s and not", pc_means(main)),
        ("Instances proven within a factor of the faster arm's time", pc_profile(main)),
        ("Peak memory", pc_memory(main)),
        (f"By class, times shifted by {PC_SHIFT:g} s", pc_by_class(main)),
    ]
    if main[PC_SYMMETRIC]:
        parts.append((symmetric, pc_symmetric(main)))
    return "\n\n".join(f"{title}:\n\n{table}" for title, table in parts)


def pc_claim(results: Path) -> str:
    """The headline, t2 against PWBucket: what each proves at the main pass's
    limit and by the end of the long pass, and their shifted means over the
    rows both prove."""
    main, long = pc_rows(results, "main"), pc_rows(results, "long")
    pair = ("t2", "PWBucket")
    if not main["t2"] or main["t2"].keys() != main["PWBucket"].keys():
        raise ValueError(f"t2 and PWBucket lack rows of the same instances in {results / 'main'}")
    proven = {a: pc_proven(main[a]) for a in pair}
    total = len(main["t2"])
    limit = next(iter(main["t2"].values()))["limit_s"]
    counts = [len(proven[a]) for a in pair]
    text = f"bgspprc proves {counts[0]} of the {total} optima in {limit} s and PathWyse {counts[1]}"
    long_limit = next((r["limit_s"] for a in pair for r in long[a].values()), "")
    if long_limit:
        late = [len(proven[a] | pc_proven(long[a])) for a in pair]
        text += f"; with {long_limit} s, {late[0]} and {late[1]}"
    if both := sorted(proven["t2"] & proven["PWBucket"]):
        ours, theirs = (
            shifted_geomean([float(main[a][n]["time_s"]) for n in both], PC_SHIFT) for a in pair
        )
        text += (
            f". On the {len(both)} that both prove in {limit} s, the mean times are"
            f" {ours:.3f} s and {theirs:.3f} s"
        )
    return text


def pc_new_claim() -> str:
    """The optima the record leaves open and bgspprc proved, and how many of
    them PathWyse 1.1.0 proves too, given longer: the CSV's pathwyse_s, which
    is entered only where the cost is the same."""
    rows = read_csv(PC_OPTIMA)
    times = [float(r["pathwyse_s"]) for r in rows if r["pathwyse_s"]]
    claim = f"bgspprc proves {len(rows)} optima that the published results leave open"
    if not times:
        return claim
    return (
        f"{claim}. PathWyse 1.1.0 confirms {len(times)} of the {len(rows)} at the same cost,"
        f" in up to {math.ceil(max(times) / 60)} minutes"
    )


def pc_class_claim(results: Path) -> str:
    """The classes where t2's shifted mean is below PWBucket's, over the rows
    both prove, and those where it is not."""
    main = pc_rows(results, "main")
    both = pc_proven(main["t2"]) & pc_proven(main["PWBucket"])
    if not both:
        raise ValueError(f"no row that t2 and PWBucket both prove in {results / 'main'}")
    faster: list[str] = []
    slower: list[str] = []
    for key, title in PC_CLASSES:
        for value in sorted({pc_class(n)[key] for n in both}, key=int):
            names = sorted(n for n in both if pc_class(n)[key] == value)
            ours, theirs = (
                shifted_geomean([float(main[a][n]["time_s"]) for n in names], PC_SHIFT)
                for a in ("t2", "PWBucket")
            )
            shown = f"{'with' if value == '1' else 'without'} {title}"
            if key != "tw":
                shown = f"at {title} {value}"
            (faster if ours < theirs else slower).append(shown)
    parts = [("faster", faster), ("not faster", slower)]
    return "; ".join(f"{name} {', '.join(found)}" for name, found in parts if found)


def pc_costs(results: Path, record: Path) -> tuple[str, bool]:
    """Every proven cost against the known optima and between the arms, and
    whether they agree."""
    optima = pc_references(record)
    found: dict[str, dict[str, float]] = defaultdict(dict)
    wrong = []
    for which in ("main", "long"):
        for arm, rows in pc_rows(results, which).items():
            wrong += [
                f"  {n}: {arm}, {r['tour']}" for n, r in rows.items() if r["status"] == "WRONG"
            ]
            for name in pc_proven(rows):
                found[name][arm] = float(rows[name]["cost"])
    known, new, bad = 0, [], []
    for name in sorted(found):
        costs = found[name]
        want = optima.get(name, min(costs.values()))
        if any(abs(c - want) > PC_TOLERANCE for c in costs.values()):
            said = ", ".join(f"{a} {c:.3f}" for a, c in costs.items())
            reference = f"{want:.3f}" if name in optima else "none"
            bad.append(f"  {name}: {said}; reference {reference}")
        elif name in optima:
            known += 1
        else:
            new.append(f"  {name}: {want:.0f} by {', '.join(costs)}")
    lines = [f"Costs: {len(found)} instances proven, {known} at the known optimum."]
    if new:
        lines += [f"{len(new)} without a known optimum, for {PC_OPTIMA.name}:", *new]
    if bad:
        lines += [f"{len(bad)} DIFFER:", *bad]
    if wrong:
        lines += [
            f"{len(wrong)} WRONG, a claimed optimum refuted by its tour or another run:",
            *wrong,
        ]
    return "\n".join(lines), not bad and not wrong


def pc_report(results: Path, record: Path) -> tuple[str, bool]:
    costs, ok = pc_costs(results, record)
    return f"{pc_tables(results)}\n\n{costs}", ok


# ── Symmetric labelling, VRPSolver and the overview ──

SYM_CSV = ROOT / "symmetric" / "medians.csv"
SYM_ARM = "sym-t1"
SYM_OTHERS = {"bidir-t1": "one thread", "bidir-t2": "two threads"}
VRPSOLVER_CSV = ROOT / "vrpsolver" / "groups.csv"


def read_csv(path: Path) -> list[Row]:
    with open(path, newline="") as f:
        return list(csv.DictReader(f))


def symmetric_groups(path: Path) -> list[tuple[str, str, list[Row], int]]:
    """Per (set, ng): the rows that every arm solves, and how many there are.
    The unbounded relaxation counts in neither."""
    groups = []
    rows = [r for r in read_csv(path) if (r["set"], r["instance"]) != UNBOUNDED_NG]
    for s in SET_ORDER:
        for ng in NG_ORDER:
            rs = [r for r in rows if (r["set"], r["ng"]) == (s, ng)]
            if rs:
                arms = (SYM_ARM, *SYM_OTHERS)
                groups.append((s, ng, [r for r in rs if all(r[f"s_{a}"] for a in arms)], len(rs)))
    return groups


def symmetric_ratios(
    rows: list[Row], arm: str, column: str = "s", shift: float = SHIFT
) -> list[float]:
    """An arm's value over the symmetric arm's, per row, both shifted."""
    return [
        (float(r[f"{column}_{arm}"]) + shift) / (float(r[f"{column}_{SYM_ARM}"]) + shift)
        for r in rows
    ]


def symmetric_table(path: Path, shift: float = SHIFT) -> str:
    """One row per (set, ng): the arms' sgm, then per arm in two directions its
    time and peak memory over the symmetric arm's, as geometric means."""
    head = ["set", "ng", "solved", "symmetric, one thread (s)"]
    head += [f"two directions, {t} (s)" for t in SYM_OTHERS.values()]
    head += [f"ratio, {t} (q1–q3)" for t in SYM_OTHERS.values()]
    head += ["memory ratio, one / two threads"]
    body = []
    for s, ng, rows, n in symmetric_groups(path):
        line = [s, ng, f"{len(rows)}/{n}"]
        for arm in (SYM_ARM, *SYM_OTHERS):
            line.append(f"{shifted_geomean([float(r[f's_{arm}']) for r in rows], shift):.3f}")
        for arm in SYM_OTHERS:
            ratios = symmetric_ratios(rows, arm, shift=shift)
            q1, _, q3 = quartiles(ratios)
            line.append(f"{shifted_geomean(ratios, 0.0):.2f} ({q1:.2f}–{q3:.2f})")
        memory = [
            shifted_geomean(symmetric_ratios(rows, arm, "peak_mib", 0.0), 0.0) for arm in SYM_OTHERS
        ]
        body.append([*line, " / ".join(f"{m:.2f}" for m in memory)])
    return "\n".join(markdown(head, body, 1))


def symmetric_claim(path: Path) -> str:
    """Two directions on one thread against symmetric mode, over the cells."""
    means = []
    slower = total = 0
    for _, _, rows, _ in symmetric_groups(path):
        ratios = symmetric_ratios(rows, "bidir-t1")
        means.append(shifted_geomean(ratios, 0.0))
        slower += sum(1 for x in ratios if x < 1)
        total += len(ratios)
    where = f"on all {total} solves" if not slower else f"on {total - slower} of {total} solves"
    return f"{min(means):.2f}×–{max(means):.2f}× faster than two directions, and faster {where}"


def vrpsolver_table(path: Path) -> str:
    """The groups of VRPSolver's pricing files. The rows per file are private,
    so the CSV has the groups alone."""
    head = ["cuts (memory, number)", "files", "bgspprc sgm (s)", "VRPSolver sgm (s)"]
    head += ["ratio (q1–q3)", "ratio, solve alone", "peak MiB, median / max"]
    body = [
        [
            r["group"],
            r["files"],
            f"{float(r['bgspprc_sgm_s']):.3f}",
            f"{float(r['vrpsolver_sgm_s']):.3f}",
            f"{float(r['ratio']):.2f} ({float(r['ratio_q1']):.2f}–{float(r['ratio_q3']):.2f})",
            f"{float(r['ratio_solve']):.2f}",
            f"{r['peak_mib_median']} / {r['peak_mib_max']}",
        ]
        for r in read_csv(path)
    ]
    return "\n".join(markdown(head, body, 1))


def overview(bg: Path, pw: Path, pc: Path, vrpsolver: Path, shift: float = SHIFT) -> str:
    """The README's table, a row per set and ng: bgspprc against the PathWyse
    algorithm with the smaller sgm there, both on two threads, and against
    VRPSolver. Ratios are the other solver's time over bgspprc's."""
    head = ["instances", "problem", "against", "bgspprc (s)", "other (s)", "ratio"]
    head += ["solved, bgspprc", "solved, other"]
    body = []
    for c in pathwyse11_cells(pathwyse11_rows(bg, pw)[0], shift):
        if c.line != PW11_README_LINE:
            continue
        best = min(PW11_ALGOS, key=lambda a: c.sgm[a])
        line = [f"{c.set} ({c.instances})", f"ng {c.ng}", f"PathWyse, {best}"]
        line += [f"{c.sgm['bgspprc']:.3f}", f"{c.sgm[best]:.3f}", f"{c.ratio[best][0]:.2f}"]
        body.append([*line, *(f"{c.solved[k]}/{c.instances}" for k in ("bgspprc", best))])
    main = pc_rows(pc, "main")
    proven = [pc_proven(main[a]) for a in ("t2", "PWBucket")]
    both = sorted(proven[0] & proven[1])
    times = [[float(main[a][n]["time_s"]) for n in both] for a in ("t2", "PWBucket")]
    n = len(main["t2"])
    ratios = [(t + shift) / (b + shift) for b, t in zip(*times, strict=True)]
    line = [f"prize-collecting ({n})", "elementary", "PathWyse, PWBucket"]
    line += [f"{shifted_geomean(t, shift):.3f}" for t in times]
    body.append([*line, f"{shifted_geomean(ratios, 0.0):.2f}", *(f"{len(p)}/{n}" for p in proven)])
    r = next(r for r in read_csv(vrpsolver) if r["group"] == "all")
    line = [f"VRPSolver ({r['files']})", "ng 8, rank-1 cuts", "VRPSolver"]
    line += [f"{float(r[k]):.3f}" for k in ("bgspprc_sgm_s", "vrpsolver_sgm_s")]
    solved = f"{r['files']}/{r['files']}"
    body.append([*line, f"{float(r['ratio']):.2f}", solved, solved])
    return "\n".join(markdown(head, body, 3))


def regenerate(
    path: Path, tables: dict[str, Callable[[], str]]
) -> tuple[list[str], list[str], int]:
    """`path`'s lines, the same lines with every mark's content generated anew,
    and the number of marks; a report on stderr per stale mark.

    A block mark is a line of its own: `<!-- compute_means: NAME -->`, the
    content, then a line `<!-- compute_means: end -->`; blank lines around the
    content are kept. An inline mark wraps a claim inside one line:
    `<!-- compute_means: NAME -->text<!-- compute_means: end -->`."""

    def make(name: str) -> str:
        if name not in tables:
            raise MarkError(f"{path}: no table `{name}` (one of {', '.join(tables)})")
        return tables[name]()

    lines = path.read_text().splitlines()
    out: list[str] = []
    marked = 0
    i = 0
    while i < len(lines):
        line = lines[i]
        i += 1
        m = MARK.fullmatch(line.strip())
        if not m or m[1] == "end":

            def inline(c: re.Match[str]) -> str:
                want = make(c[1])
                if c[2] != want:
                    print(
                        f"{path}: claim `{c[1]}` is stale:\n-{c[2]}\n+{want}",
                        file=sys.stderr,
                    )
                return f"<!-- compute_means: {c[1]} -->{want}{MARK_END}"

            new, n = INLINE.subn(inline, line)
            # Any other mark here is broken: an inline claim split over two
            # lines, an end missing or mistyped, an end with no opening.
            if "<!-- compute_means" in INLINE.sub("", line):
                raise MarkError(
                    f"{path}:{i}: a mark that is neither a block (marks on lines of"
                    " their own) nor an inline claim (both marks on one line)"
                )
            marked += n
            out.append(new)
            continue
        name = m[1]
        end = next((j for j in range(i, len(lines)) if lines[j].strip() == MARK_END), None)
        if end is None:
            raise MarkError(f"{path}: `{name}` has no `{MARK_END}`")
        # A mark inside the body: this block's end is missing, and the end
        # found is a later mark's.
        if any("<!-- compute_means" in b for b in lines[i:end]):
            raise MarkError(f"{path}: `{name}` has no `{MARK_END}` before the next mark")
        want = make(name).splitlines()
        # Blank lines around the content are the page's; one inside it, before
        # a table's footnote, is generated.
        body = lines[i:end]
        lead = next((k for k, b in enumerate(body) if b.strip()), len(body))
        trail = next((k for k, b in enumerate(reversed(body)) if b.strip()), 0)
        shown = body[lead : len(body) - trail]
        if shown != want:
            print(f"{path}: table `{name}` is stale:", file=sys.stderr)
            diff = difflib.unified_diff(shown, want, "shown", "generated", lineterm="")
            sys.stderr.writelines(d + "\n" for d in diff)
            body = body[:lead] + want + body[len(body) - trail :] if shown else want
        out += [line, *body, lines[end]]
        marked += 1
        i = end + 1
    return lines, out, marked


def check_files(
    files: list[Path], tables: dict[str, Callable[[], str]], write: bool = False
) -> int:
    """0 if every mark in `files` (`regenerate`) shows what `tables` gives
    now, else 1, with a report on stderr per stale mark; with `write`, the
    stale files are rewritten and 0 returned. A file that marks nothing, or a
    broken mark (`MarkError`), is 1, and then no file is written."""
    stale: list[tuple[Path, list[str]]] = []
    for path in files:
        try:
            lines, out, marked = regenerate(path, tables)
        except MarkError as e:
            print(e, file=sys.stderr)
            return 1
        if marked == 0:
            print(f"{path}: marks no table", file=sys.stderr)
            return 1
        if out != lines:
            stale.append((path, out))
    if not write:
        return 1 if stale else 0
    for path, out in stale:
        path.write_text("\n".join(out) + "\n")
        print(f"{path}: rewritten", file=sys.stderr)
    return 0


def dump_rows(rows: list[Row], columns: list[str]) -> None:
    """Write joined rows as CSV to stdout (spot-check / per-row inspection)."""
    w = csv.DictWriter(sys.stdout, fieldnames=columns, extrasaction="ignore")
    w.writeheader()
    w.writerows(rows)


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n", 1)[0])
    ap.add_argument(
        "table",
        nargs="?",
        choices=[
            "summary",
            "pathwyse",
            "pathwyse11",
            "pathwyse11-summary",
            "pathwyse11-profile",
            "rcspp-costs",
            "rcspp",
            "modes",
            "mode-ablation",
            "gap-fix",
            "gap-elim",
            "prize-collecting",
            "all",
        ],
    )
    ap.add_argument(
        "--gap",
        metavar="DIR",
        help="gap-fix and gap-elim: run_gap_study.py's --out, whose report merged the rows"
        " (default: the committed ones in gap-study/)",
    )
    ap.add_argument(
        "--pc",
        metavar="DIR",
        help="prize-collecting: run_prize_collecting.py's DIR/results, its merged rows",
    )
    ap.add_argument(
        "--pc-record",
        type=Path,
        default=PC_RECORD,
        metavar="CSV",
        help="prize-collecting: the record's PC_results.csv (default: the fetched one)",
    )
    pages_mode = ap.add_mutually_exclusive_group()
    pages_mode.add_argument(
        "--check",
        nargs="+",
        metavar="FILE",
        help="fail where a FILE shows a table or claim other than the one generated",
    )
    pages_mode.add_argument(
        "--write",
        nargs="+",
        metavar="FILE",
        help="rewrite every table and claim a FILE marks from the CSVs",
    )
    ap.add_argument("--bg", default=str(ROOT / "bgspprc.csv"))
    ap.add_argument("--pw", default=str(ROOT / "pathwyse.csv"))
    ap.add_argument("--paper", default=str(ROOT / "pull_algo_runtimes.csv"))
    ap.add_argument("--bg11", default=str(PW11_DIR / "bgspprc.csv"))
    ap.add_argument("--pw11", default=str(PW11_DIR / "pathwyse.csv"))
    ap.add_argument(
        "--theta-bg",
        nargs="+",
        default=[],
        metavar="CSV",
        help="rcspp-costs: bgspprc's rows at --theta",
    )
    ap.add_argument(
        "--theta-pw",
        nargs="+",
        default=[],
        metavar="CSV",
        help="rcspp-costs: PathWyse 1.1.0's rows on the same files",
    )
    ap.add_argument(
        "--rows",
        action="store_true",
        help="dump per-row joined data as CSV instead of aggregate tables",
    )
    ap.add_argument(
        "--shift",
        type=float,
        default=SHIFT,
        metavar="S",
        help="the pathwyse11 and rcspp tables' and claims' shift in seconds "
        f"(default: {SHIFT:g}, as on the pages)",
    )
    args = ap.parse_args()
    shift: float = args.shift
    if not 0 < shift < math.inf:  # at 0, a time recorded as 0 has no ratio
        ap.error("--shift takes seconds, more than 0")
    pages = args.check or args.write
    if pages and (args.table or args.rows):
        ap.error("--check and --write take no table and no --rows: they do every mark")
    args.table = args.table or "all"
    gap_study = args.table in ("gap-fix", "gap-elim")
    if args.gap is not None and not gap_study:
        ap.error("only gap-fix and gap-elim take --gap DIR")
    if gap_study:
        if args.rows:
            ap.error("gap-fix and gap-elim take no --rows")
        if args.gap is None and not (GAP_DIR / args.table.removeprefix("gap-")).is_dir():
            ap.error(f"{args.table} takes --gap DIR: none of its rows are committed")
        try:
            out = Path(args.gap) if args.gap is not None else None
            print(gap_report(out, args.table.removeprefix("gap-")))
        except ValueError as e:
            print(f"error: {e}", file=sys.stderr)
            return 1
        return 0
    if (args.pc is None) != (args.table != "prize-collecting"):
        ap.error("prize-collecting takes --pc DIR, and no other table does")
    if args.pc is not None:
        if args.rows:
            ap.error("prize-collecting takes no --rows")
        try:
            text, ok = pc_report(Path(args.pc), args.pc_record)
        except (ValueError, OSError) as e:
            print(f"error: {e}", file=sys.stderr)
            return 1
        print(text)
        return 0 if ok else 1
    if args.table == "mode-ablation":
        if args.rows:
            ap.error("mode-ablation takes no --rows: they are its CSV")
        try:
            for s in SET_ORDER:
                print(f"### {s}\n\n{mode_ablation_table(MODE_DIR / 'bgspprc.csv', s)}\n")
        except (ValueError, OSError) as e:
            print(f"error: {e}", file=sys.stderr)
            return 1
        return 0
    if args.table == "rcspp-costs":
        if args.rows or not (args.theta_bg and args.theta_pw):
            ap.error("rcspp-costs takes --theta-bg and --theta-pw, and no --rows")
        table, ok = rcspp_costs_table(
            [Path(p) for p in args.theta_bg], [Path(p) for p in args.theta_pw]
        )
        print(table)
        return 0 if ok else 1
    bg, pw, paper = Path(args.bg), Path(args.pw), Path(args.paper)
    bg11, pw11 = Path(args.bg11), Path(args.pw11)

    # Validate the inputs the chosen table actually reads, with a hint on how to
    # generate each one — beats a raw FileNotFoundError traceback.
    needed = {"bg11": bg11}
    if pages:
        needed.update(bg=bg, pw=pw, paper=paper, pw11=pw11, gap=GAP_DIR)
    elif args.table == "rcspp":
        needed["paper"] = paper
    elif args.table == "all":
        needed.update(pw11=pw11, paper=paper)
    elif args.table == "modes":
        needed = {"bg": bg}
    elif args.table in ("summary", "pathwyse"):
        needed = {"bg": bg, "pw": pw}
    else:
        needed["pw11"] = pw11
    hint = {
        "bg": "generate it with benchmarks/run_benchmarks.sh",
        "pw": "generate it with benchmarks/run_pathwyse.sh --pathwyse 0.2.0",
        "bg11": "generate it with BGSPPRC_CSV=<it> benchmarks/run_benchmarks.sh",
        "pw11": "generate it with benchmarks/run_pathwyse.sh",
        "paper": "checked-in reference data — see benchmarks/README.md",
        "gap": "the results of benchmarks/run_gap_study.py's report",
    }
    missing = [(k, p) for k, p in needed.items() if not p.exists()]
    if missing:
        for k, p in missing:
            print(f"error: {p} not found ({hint[k]})", file=sys.stderr)
        return 1

    if pages:
        return check_files(
            [Path(f) for f in pages],
            {
                "summary": lambda: summary_table(bg, pw),
                "pathwyse": lambda: pathwyse_table(bg, pw),
                "pathwyse11": lambda: pathwyse11_table(bg11, pw11, shift),
                "pathwyse11-summary": lambda: pathwyse11_summary(bg11, pw11, shift),
                "pathwyse11-profile": lambda: pathwyse11_profile(bg11, pw11),
                "pathwyse11-claim": lambda: pathwyse11_claim(bg11, pw11, shift),
                "pathwyse11-agreement": lambda: pathwyse11_agreement(bg11, pw11),
                "pathwyse11-agreement-rcspp": lambda: pathwyse11_agreement_rcspp(bg11, pw11),
                "pathwyse11-memory-claim": lambda: pathwyse11_memory_claim(bg11, pw11),
                "pathwyse11-threads-claim": lambda: pathwyse11_threads_claim(bg11, pw11, shift),
                "rcspp": lambda: rcspp_table(bg11, paper, shift),
                "modes": lambda: modes_table(bg),
                **{
                    f"mode-ablation-{s}": partial(mode_ablation_table, MODE_DIR / "bgspprc.csv", s)
                    for s in SET_ORDER
                },
                "mode-ablation-claim": lambda: mode_ablation_claim(MODE_DIR / "bgspprc.csv"),
                "mode-ablation-simd-claim": (
                    lambda: mode_ablation_simd_claim(MODE_DIR / "bgspprc.csv")
                ),
                "coverage": lambda: coverage_lines(bg11),
                "pathwyse-claim": lambda: pathwyse_claim(bg, pw),
                "pull-claim": lambda: pull_claim(bg11, paper, shift),
                **gap_elim_page(),
                **gap_fix_page(),
                "overview": lambda: overview(bg11, pw11, PC_DIR, VRPSOLVER_CSV, shift),
                "symmetric": lambda: symmetric_table(SYM_CSV, shift),
                "symmetric-claim": lambda: symmetric_claim(SYM_CSV),
                "vrpsolver": lambda: vrpsolver_table(VRPSOLVER_CSV),
                "prize-collecting-counts": lambda: pc_counts(
                    pc_rows(PC_DIR, "main"), pc_rows(PC_DIR, "long")
                ),
                "prize-collecting-by-class": lambda: pc_by_class(pc_rows(PC_DIR, "main")),
                "prize-collecting-symmetric": lambda: pc_symmetric(pc_rows(PC_DIR, "main")),
                "prize-collecting": lambda: pc_tables(PC_DIR),
                "prize-collecting-claim": lambda: pc_claim(PC_DIR),
                "prize-collecting-new-claim": pc_new_claim,
                "prize-collecting-class-claim": lambda: pc_class_claim(PC_DIR),
            },
            write=bool(args.write),
        )

    if args.rows:
        # Each join has its own column schema, so a row dump is for one table.
        if args.table == "pathwyse":
            dump_rows(
                join_pathwyse(bg, pw),
                [
                    "instance",
                    "ng",
                    "bgspprc_s",
                    "bgspprc_status",
                    "pathwyse_s",
                    "bgspprc_cost",
                    "pathwyse_cost",
                    "bg_leq",
                    "ratio",
                ],
            )
        elif args.table == "pathwyse11":
            dump_rows(
                join_pathwyse11(bg11, pw11),
                ["instance", "set", "ng", "line"]
                + [f"bgspprc_{c}" for c in ("s", "status", "cost", "kib")]
                + [f"{a}_{c}" for a in PW11_ALGOS for c in ("status", "s", "cost", "kib", "agree")],
            )
        elif args.table == "rcspp":
            dump_rows(
                join_rcspp(bg11, paper),
                ["instance", "ng", "bgspprc_s", "bgspprc_status", "paper_all_s", "ratio"],
            )
        else:
            print(
                "--rows requires an explicit table: pathwyse, pathwyse11 or rcspp",
                file=sys.stderr,
            )
            return 2
        return 0

    if args.table == "pathwyse11":
        print(pathwyse11_table(bg11, pw11, shift))
        return 0

    if args.table == "pathwyse11-summary":
        print(pathwyse11_summary(bg11, pw11, shift))
        return 0

    if args.table == "pathwyse11-profile":
        print(pathwyse11_profile(bg11, pw11))
        return 0

    if args.table == "summary":
        print(summary_table(bg, pw))
        return 0

    if args.table == "pathwyse":
        print(pathwyse_table(bg, pw))

    if args.table == "modes":
        print(modes_table(bg))

    if args.table == "rcspp":
        print(rcspp_table(bg11, paper, shift))

    # `all`: the published tables, as the pages show them.
    if args.table == "all":
        print("### PathWyse 1.1.0 comparison\n")
        print(pathwyse11_table(bg11, pw11, shift))
        print("\n### Paper comparison (rcspp)\n")
        print(rcspp_table(bg11, paper, shift))

    return 0


if __name__ == "__main__":
    sys.exit(main())
