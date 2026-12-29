#!/usr/bin/env python3
"""Run the ablation of labelling direction and SIMD, job by job (#378).

Usage:
    python3 benchmarks/run_mode_ablation.py --out DIR status
    xk lock -- python3 benchmarks/run_mode_ablation.py --out DIR JOB
    python3 benchmarks/run_mode_ablation.py --out DIR report [--against DIR2]

The jobs, the time guard, the exit codes, the repetitions, the scopes and the
CSVs are run_comparison.py's: a job that exits 3 is given again.

  build     bgspprc-solve and bgspprc-solve-nosimd, under DIR/builds
  checks    the instances against a fresh fetch, the memory measured, every arm
            on a few rows, the threads that work
  SET-ngK   the timed runs, on spprclib, roberti and rcspp at ng 8, 16 and 24
  smoke     a few short rows, not part of the run

Six arms: `mono`, `bidir` (--no-parallel-bidir), both with --threads 1 on the
first of `--cpus`, and `para_bidir`, on every thread; each `_vec`, with SIMD,
and `_base`, without. The two builds of a direction run back to back and swap
their order each repetition, and the directions shift by one.

After each job every cost is compared with the other arms' and the reference
tables', and one that differs is an error. A solve killed at the memory limit
is a row, unsolved like a timeout; `report` lists these.

`report` merges the repetitions into DIR/results/modes/bgspprc.csv and prints
the tables. `--against` takes a run_comparison.py directory: its `par` rows are
para_bidir_vec's configuration, run at another time, and show the drift.
"""

from __future__ import annotations

import argparse
import csv
import sys
import threading
import time
from collections import defaultdict
from collections.abc import Callable, Iterable
from pathlib import Path

import run_comparison as rc
from compute_means import TIMEOUT, Row, shifted_geomean
from merge_repetitions import COST_TOLERANCE, KILLED, MergeError, read_runs

NGS = ("8", "16", "24")
FAMILIES = ("spprclib", "roberti", "rcspp")
SHIFTS = (0.01, 1.0)  # seconds: the results page's, and the paper's
STOP_HOURS = 13.0  # the timed jobs stop here until the hub says go on

DIRECTIONS = {
    "mono": ("--threads", "1"),
    "bidir": ("--threads", "1"),
    "para_bidir": (),
}
ARMS = tuple(
    tuple(
        rc.Arm(f"{d}_{simd}", "bgspprc", "bench", ("--mode", f"{d}_{simd}", *args), bool(args))
        for simd in ("base", "vec")
    )
    for d, args in DIRECTIONS.items()
)
NAMES = [a.name for group in ARMS for a in group]

CHECK_ROWS = {
    ("spprclib", "8"): "P-n55-k15-88 B-n50-k8-40",
    ("roberti", "16"): "E-n76-k14_b",
    ("rcspp", "24"): "R101",
}
SMOKE_ROWS = {
    ("spprclib", "24"): "P-n55-k15-88",
    ("roberti", "8"): "P-n76-k4_b",
    ("rcspp", "16"): "R101 C201",
}

RowKey = tuple[str, str, str]
Line = Callable[[list[dict[str, Row]]], list[str]]  # a cell's instances to its columns


def key(r: Row) -> RowKey:
    return r["instance"], r["set"], r["ng"]


def family(csv_set: str) -> str:
    """The family of a CSV's set, which on rcspp is its directory, ngK."""
    return csv_set if csv_set in FAMILIES else "rcspp"


def all_jobs() -> list[rc.Job]:
    timed = [
        rc.Job(f"{f}-ng{ng}", "modes", ARMS, tuple(rc.every((f, ng))))
        for f in FAMILIES
        for ng in NGS
    ]
    return [*timed, rc.Job("smoke", "smoke", ARMS, tuple(rc.rows_of(SMOKE_ROWS)), 60)]


class ModeRun(rc.Run):
    """A run whose scripts know the solver without SIMD, and whose one-thread
    arms are pinned to one CPU."""

    def __init__(self, args: argparse.Namespace) -> None:
        super().__init__(args)
        self.cpus = args.cpus.split(",")[0]

    def nosimd(self) -> Path:
        return self.solver("bench").with_name("bgspprc-solve-nosimd")

    def command(self, arm: rc.Arm, csv_path: Path, ng: str, timeout: int) -> list[str]:
        command = super().command(arm, csv_path, ng, timeout)
        at = command.index("env") + 1
        return [*command[:at], f"SOLVE_NOSIMD={self.nosimd()}", *command[at:]]


# ── Builds and checks ──


def build(run: ModeRun) -> None:
    """Both solvers, from the commit checked out, which is recorded."""
    commit = rc.head()
    if commit.endswith("-dirty"):
        raise rc.JobError("the checkout has uncommitted changes: the build would be of no commit")
    where = str(run.solver("bench").parent)
    flags = ["-DBGSPPRC_BENCHMARK_BUILD=ON", "-DCMAKE_EXPORT_COMPILE_COMMANDS=ON"]
    run.call("build", ["cmake", "-S", str(rc.REPO), "-B", where, *flags])
    targets = ["--target", "bgspprc-solve", "bgspprc-solve-nosimd"]
    run.call("build", ["cmake", "--build", where, *targets, "-j4"])
    (run.out / "commit.txt").write_text(commit + "\n")


def reference_costs(csv_set: str, ng: str) -> dict[str, float]:
    where = rc.INSTANCES / ("rcspp" if family(csv_set) == "rcspp" else "") / csv_set
    with open(where / f"optimal-ng{ng}.csv") as f:
        rows = csv.DictReader(line for line in f if not line.startswith("#"))
        return {r["instance"]: float(r["optimal"]) for r in rows if r["optimal"]}


def experiment_rows(run: ModeRun, experiment: str) -> dict[str, list[Row]]:
    """Every row of every repetition so far, by arm."""
    return {
        name: [
            r
            for rep in rc.REPS
            if (p := run.out / experiment / rep / f"{name}.csv").exists()
            for r in read_runs(p)[1].values()
        ]
        for name in NAMES
    }


def cost_problems(rows: dict[str, list[Row]]) -> tuple[int, list[str]]:
    """How many solved rows there are, and a line for each instance and ng
    whose costs differ between arms or repetitions, and for each row off its
    reference cost."""
    seen: dict[RowKey, dict[str, float]] = defaultdict(dict)
    n, bad = 0, []
    references: dict[tuple[str, str], dict[str, float]] = {}
    for name, arm_rows in rows.items():
        for r in arm_rows:
            if r["status"] != "OK":
                continue
            n += 1
            cell = (r["set"], r["ng"])
            if cell not in references:
                references[cell] = reference_costs(*cell)
            optimal = references[cell].get(r["instance"])
            if optimal is not None and not rc.matches_reference(r, optimal):
                bad.append(f"{name} {' '.join(key(r))}: {r['cost']}, the reference is {optimal}")
            known = seen[key(r)]
            cost = float(r["cost"])
            if known and abs(cost - next(iter(known.values()))) > COST_TOLERANCE:
                bad.append(f"{' '.join(key(r))}: {name} {cost}, others {known}")
            known.setdefault(name, cost)
    return n, bad


def check_costs(run: ModeRun, experiment: str) -> None:
    n, bad = cost_problems(experiment_rows(run, experiment))
    if bad:
        raise rc.JobError("costs differ:\n  " + "\n  ".join(bad))
    print(f"costs: {n} solved rows of {experiment}, equal over arms and to the references")


def check_rows(run: ModeRun) -> str:
    """Every arm on a few rows: solved, each column filled."""
    job = rc.Job("checks", "checks", ARMS, tuple(rc.rows_of(CHECK_ROWS)), repeated=False)
    if not run.solve(job):
        raise rc.JobError("out of time")
    rows = experiment_rows(run, "checks")
    for name, arm_rows in rows.items():
        for r in arm_rows:
            not_due = set() if family(r["set"]) == "rcspp" else {"first_resource"}
            if empty := [c for c, v in r.items() if not v and c not in not_due]:
                raise rc.JobError(f"{name} {' '.join(key(r))}: nothing in {', '.join(empty)}")
    check_costs(run, "checks")
    return f"{sum(map(len, rows.values()))} solves with every column"


def check_threads(run: ModeRun) -> str:
    """The one-thread arms have one thread that works, `para_bidir` more."""
    solve = rc.named("spprclib", "24", "E-n76-k7-44")[0]
    said = []
    for arm in (a for group in ARMS for a in group):
        binary = run.solver("bench") if arm.name.endswith("_vec") else run.nosimd()
        seen: dict[str, int] = {}
        stop = threading.Event()
        watcher = threading.Thread(target=rc.watch_threads, args=(binary.resolve(), seen, stop))
        watcher.start()
        try:
            path = run.csv("checks", "threads", arm)
            run.call("checks", [*run.command(arm, path, solve[1], 120), str(solve[0])])
        finally:
            stop.set()
            watcher.join()
        # A solve shorter than a tick or two says nothing on the smaller shares.
        working = [t for t in seen.values() if t > 0]
        if not working or (len(working) == 1) != arm.pinned:
            raise rc.JobError(f"{arm.name}: {len(working)} threads work, of ticks {seen}")
        said.append(f"{arm.name} {len(working)}")
    return "threads that work: " + ", ".join(said)


def checks(run: ModeRun) -> None:
    print(f"instances: {rc.check_instances(run)}", flush=True)
    print(f"memory: {rc.check_memory()}", flush=True)
    print(f"rows: {check_rows(run)}", flush=True)
    print(check_threads(run), flush=True)
    (run.out / "checks.txt").write_text(rc.head() + "\n")


# ── Results ──


def seconds(r: Row) -> float:
    """Setup and solve; a row that is not solved at the time limit."""
    return float(r["time_s"]) if r["cost"] else TIMEOUT


def geomean(values: list[float]) -> float:
    return shifted_geomean(values, 0.0)


def cells(rows: dict[str, list[Row]]) -> dict[tuple[str, str], dict[str, dict[str, Row]]]:
    """The rows by family and ng, then instance, then arm."""
    by_cell: dict[tuple[str, str], dict[str, dict[str, Row]]] = {
        (f, ng): defaultdict(dict) for f in FAMILIES for ng in NGS
    }
    for name, arm_rows in rows.items():
        for r in arm_rows:
            by_cell[(family(r["set"]), r["ng"])][r["instance"]][name] = r
    return by_cell


def table(title: str, columns: list[str], lines: Iterable[list[str]]) -> str:
    head = f"\n{title}\n\n| {' | '.join(columns)} |\n|{'---|' * len(columns)}\n"
    return head + "\n".join(f"| {' | '.join(line)} |" for line in lines)


def tables(rows: dict[str, list[Row]]) -> str:
    """Times, solved rows, memory, the ratio of each axis, the worst cases."""
    by_cell = {c: v for c, v in cells(rows).items() if v}
    out = []

    def per_cell(title: str, columns: list[str], line: Line) -> None:
        body = [[f, ng, str(len(v)), *line(list(v.values()))] for (f, ng), v in by_cell.items()]
        out.append(table(title, ["set", "ng", "rows", *columns], body))

    def times(shift: float) -> Line:
        return lambda v: [
            f"{shifted_geomean([seconds(i[n]) for i in v], shift):.3f}" for n in NAMES
        ]

    for shift in SHIFTS:
        per_cell(
            f"Setup and solve, shifted geometric mean, shift {shift:g} s (s); unsolved at 120 s",
            NAMES,
            times(shift),
        )
    per_cell("Solved", NAMES, lambda v: [str(sum(bool(i[n]["cost"]) for i in v)) for n in NAMES])

    def memory(v: list[dict[str, Row]]) -> list[str]:
        # Over the instances every arm solves: a cut solve's peak is not its need.
        same = [i for i in v if all(i[n]["cost"] and i[n]["peak_kib"] for n in NAMES)]
        if not same:
            return ["-"] * len(NAMES)
        peaks = {n: [int(i[n]["peak_kib"]) / 1024 for i in same] for n in NAMES}
        return [f"{geomean(peaks[n]):.0f} / {max(peaks[n]):.0f}" for n in NAMES]

    per_cell("Peak memory where every arm solves, geometric mean / maximum (MiB)", NAMES, memory)

    pairs = [(f"{d}_base", f"{d}_vec") for d in DIRECTIONS]
    for simd in ("base", "vec"):
        pairs += [(f"mono_{simd}", f"bidir_{simd}"), (f"bidir_{simd}", f"para_bidir_{simd}")]

    def ratios(v: list[dict[str, Row]]) -> list[str]:
        said = []
        for slow, fast in pairs:
            both = [i for i in v if i[slow]["cost"] and i[fast]["cost"]]
            both = [i for i in both if min(seconds(i[slow]), seconds(i[fast])) >= rc.SHORT]
            r = [seconds(i[slow]) / seconds(i[fast]) for i in both]
            said.append(f"{geomean(r):.2f} ({min(r):.2f}-{max(r):.2f}; {len(r)})" if r else "-")
        return said

    per_cell(
        "Time of the first over the second where both solve in 5 ms or more: geometric mean"
        " (range; rows)",
        [f"{a} / {b}" for a, b in pairs],
        ratios,
    )

    def worst(v: list[dict[str, Row]]) -> list[str]:
        """The largest time over the instance's fastest arm, both shifted."""
        shift = SHIFTS[0]
        said = []
        for n in NAMES:
            solved = [i for i in v if any(i[m]["cost"] for m in NAMES)]
            r = [
                (seconds(i[n]) + shift) / (min(seconds(i[m]) for m in NAMES) + shift)
                for i in solved
            ]
            said.append(f"{max(r):.1f}" if r else "-")
        return said

    per_cell(
        "Worst case: the largest time over the instance's fastest arm (shift 0.01 s, unsolved at"
        " 120 s)",
        NAMES,
        worst,
    )
    return "\n".join(out)


def drift(rows: list[Row], other: Path) -> str:
    """para_bidir_vec's times over those of the comparison's `par` rows."""
    before: dict[RowKey, Row] = {}
    for experiment in ("main", "pull"):
        path = other / "results" / experiment / "bgspprc.csv"
        if path.exists():
            found = read_runs(path)[1].values()
            before.update({key(r): r for r in found if r["mode"] == "para_bidir_vec"})
    by_cell: dict[tuple[str, str], list[float]] = defaultdict(list)
    bad = []
    for r in rows:
        b = before.get(key(r))
        if b is None or not (b["cost"] and r["cost"]):
            continue
        if abs(float(b["cost"]) - float(r["cost"])) > COST_TOLERANCE:
            bad.append(f"  {' '.join(key(r))}: {b['cost']} there, {r['cost']} here")
        if min(seconds(b), seconds(r)) >= rc.SHORT:
            by_cell[(family(r["set"]), r["ng"])].append(seconds(r) / seconds(b))
    if bad:
        raise rc.JobError("costs differ from the comparison's:\n" + "\n".join(bad))
    return table(
        "Drift: para_bidir_vec here over `par` of the comparison, rows of 5 ms or more",
        ["set", "ng", "rows", "geometric mean", "range"],
        (
            [f, ng, str(len(r)), f"{geomean(r):.3f}", f"{min(r):.2f}-{max(r):.2f}"]
            for (f, ng), r in by_cell.items()
        ),
    )


def report(run: ModeRun, jobs: list[rc.Job], against: Path | None) -> bool:
    for experiment in ("smoke", "modes"):
        check_costs(run, experiment)
        if left := sum(run.solves_left(j) for j in jobs if j.experiment == experiment):
            print(f"{experiment}: {left} solves left")
            continue
        rows = rc.merged(run, rc.order(ARMS, 0), experiment)
        print(f"\n{experiment} ({run.out / 'results' / experiment})")
        print(tables(rows))
        killed = [
            f"  {n} {' '.join(key(r))}" for n in rows for r in rows[n] if r["status"] == KILLED
        ]
        print(f"\nMemory limit ({run.memory}): {len(killed)} rows", *killed, sep="\n")
        if against and experiment == "modes":
            print(drift(rows["para_bidir_vec"], against))
    return True


# ── The command line ──


def status(run: ModeRun, jobs: list[rc.Job]) -> None:
    rc.status(run, jobs)
    print(f"timed: {timed_hours(run, jobs):.2f} h of its {STOP_HOURS:g} h")


def timed_hours(run: ModeRun, jobs: list[rc.Job]) -> float:
    return rc.hours(run, {j.name for j in jobs if j.experiment == "modes"})


def run_job(run: ModeRun, name: str, jobs: list[rc.Job], over: bool) -> int:
    """A job by name: 0 when it is complete, 3 when some is left."""
    job = next((j for j in jobs if j.name == name), None)
    taken = timed_hours(run, jobs)
    if job is not None and job.experiment == "modes" and not over and taken >= STOP_HOURS:
        raise rc.JobError(
            f"the ablation has taken {taken:.1f} h, its stop is at {STOP_HOURS:g} h:"
            " ask first, then give --over"
        )
    if name != "build":
        rc.check_commit(run)
        rc.wait_for_idle(run.max_busy)
    start = time.monotonic()
    try:
        if name == "build":
            build(run)
            return 0
        if name == "checks":
            checks(run)
            return 0
        assert job is not None
        complete = run.solve(job)
    finally:
        rc.log_hours(run, name, start)
    print(f"{name}: " + ("complete" if complete else f"{run.solves_left(job)} solves left"))
    check_costs(run, job.experiment)
    return 0 if complete else 3


def main(argv: list[str] | None = None) -> int:
    assert __doc__ is not None
    ap = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    ap.add_argument("job", metavar="JOB", help="a job, `status` or `report`")
    ap.add_argument("--out", type=Path, required=True, metavar="DIR", help="the run's directory")
    ap.add_argument("--cpus", default="4", help="the one-thread arms' CPU, the first given")
    ap.add_argument("--minutes", type=float, default=45, help="start no call after (default: 45)")
    ap.add_argument(
        "--memory", default="64G", help="limit per call, or `none` without systemd (default: 64G)"
    )
    ap.add_argument(
        "--max-busy", type=float, default=0.05, help="CPU share in use at the start (default: 0.05)"
    )
    ap.add_argument("--over", action="store_true", help=f"go on past {STOP_HOURS:g} h")
    ap.add_argument("--against", type=Path, metavar="DIR", help="a comparison's run, for `report`")
    args = ap.parse_args(argv)
    try:
        run = ModeRun(args)
        run.out.mkdir(parents=True, exist_ok=True)
        jobs = all_jobs()
        if args.job == "status":
            status(run, jobs)
            return 0
        if args.job == "report":
            return 0 if report(run, jobs, args.against) else 1
        names = ["build", "checks", *(j.name for j in jobs)]
        if args.job not in names:
            ap.error(f"no job {args.job}: one of {', '.join(names)}")
        return run_job(run, args.job, jobs, args.over)
    except (rc.JobError, MergeError) as e:
        print(f"error: {e}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    sys.exit(main())
