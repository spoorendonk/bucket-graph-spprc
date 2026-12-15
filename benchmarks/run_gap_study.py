#!/usr/bin/env python3
"""Run the arc elimination (#265) and bucket fixing (#279) studies, job by job.

Usage:
    python3 benchmarks/run_gap_study.py --out DIR status
    xk lock -- python3 benchmarks/run_gap_study.py --out DIR JOB
    python3 benchmarks/run_gap_study.py --out DIR report

The rcspp instances are root pricing problems at column generation's end, so
the root gap θ = UB − LB of `root_bounds.csv` (#264, without the ng24 rows it
leaves out) is the gap at which branch-cut-and-price would fix buckets and
eliminate arcs. Each solve is the CLI's exact solve, then `--fix G` or
`--eliminate G`, then the solve again at the same costs; G is θ times 1, 1/2
or 1/4, the smaller gaps standing for a bound that cuts would tighten. A row
whose θ is 0 (most of C1 and C2) runs at 1× only, the three being one
command, and the report puts it apart. Every arm passes `--theta 1e-3`, so
both solves return the optimum (reduced cost 0) and `cost_check` compares
them.

The jobs, in the order to run them:

  build        the CLI with the benchmark flags, in DIR/builds/bench; every
               other job refuses another commit
  checks       the instances against a fresh fetch, the memory measured, and
               every arm on two ng8 rows (one of gap 0): every column, both
               costs equal
  fix-ngK      #279: fixing alone, on every thread (`par`) and on two (`t2`,
               pinned to --cpus), at each gap
  elim-ngK     #265: bound-based (`bound`) and label-based (`label`)
               elimination, with jump arcs (`jumps`) and without
               (`nojumps`, --no-jump-arcs: elimination then keeps the arcs
               they would stand in for, #274), on `par` at each gap and on
               `t2` at 1× only
  smoke        every arm on a few rows, once, untimed; not part of the run

K is 8, 24 and 16, in that order. A timed job has a warm-up and three
repetitions; a row that does not finish in the warm-up is not repeated. The
arms run back to back on up to 5 rows, and their order shifts by one each
repetition. A solve is the CLI run once (both solves and the step) under a
120 s limit and in a systemd scope with a memory limit and no swap; its peak
memory is measured (measure.py). A job starts no call once it is 45 min old
(`--minutes`) and exits 3 with some left: give the same command again. A
study stops once its jobs have taken its hours (`STOP_HOURS`, DIR/hours.csv)
and goes on only with --over.

`report` merges the repetitions (merge_repetitions.py, which takes the
medians of the step's and second solve's times too) of each complete job
into DIR/results/STUDY/ARM.csv, the rows of root gap 0 apart in
DIR/results/STUDY/gap0/ARM.csv, and checks every solved row: an exact first
solve, the second solve's cost equal to the first's (`cost_check=ok`), and
no rebuilt grid. It exits 1 where one fails. It then prints each study's
tables (compute_means.py's gap-fix and gap-elim).
"""

from __future__ import annotations

import argparse
import csv
import subprocess
import sys
import tempfile
import time
from collections import Counter
from collections.abc import Iterable
from dataclasses import dataclass
from datetime import datetime, timezone
from pathlib import Path

import run_comparison as rc
from compute_means import Row, gap_report
from merge_repetitions import MergeError, read_runs, write_rows

SCALES = (1.0, 0.5, 0.25)  # G as a share of the root gap
THETA = "1e-3"  # above the optimum 0, so both solves return a path
NGS = ("8", "24", "16")
# Hours a study's jobs may take before they stop: about 1.5 times the size
# plan's estimate (fix 2.2 h, elim 9.7 h), OK'd by the hub (#265, #279).
STOP_HOURS = {"fix": 4.0, "elim": 15.0}
# The rows `checks` runs every arm on: one of gap 0 and one not.
CHECK_ROWS = {"8": "C101 R101"}
SMOKE_ROWS = {"8": "C101 R101 RC105", "24": "R101"}

# run_benchmarks.sh's columns, then those of the CLI's row kept. Of a row that
# did not finish, only the first and the measured ones are filled.
BASE_COLUMNS = [
    "instance",
    "set",
    "ng",
    "mode",
    "cost",
    "paths",
    "time_s",
    "timestamp",
    "status",
    "solve_s",
    "wall_s",
    "peak_kib",
    "first_resource",
]
# The CLI's --csv columns with --fix or --eliminate (cli/main.cpp, kGapCsvColumns).
GAP_COLUMNS = [
    "gap",
    "gap_exact",
    "fix_ms",
    "elim_ms",
    "resolve_ms",
    "gap_fixed_buckets",
    "gap_fixed_share",
    "gap_closed_fw_buckets",
    "gap_closed_bw_buckets",
    "gap_bucket_arcs",
    "gap_eliminated_arcs",
    "gap_eliminated_share",
    "gap_jump_arcs",
    "gap_jump_share",
    "resolve_cost",
    "resolve_paths",
    "resolve_labels_created",
    "resolve_non_dominated",
    "resolve_dominance_checks",
    "resolve_rebuilt",
    "cost_check",
    "enum_paths",
    "enum_ms",
    "enum_complete",
]
# The CLI's columns that become run_benchmarks.sh's (merge_repetitions.py
# takes the medians of time_s and solve_s, in seconds).
CLI_MAPPED = {"name": "instance", "cost": "cost", "n_paths": "paths", "ms": "time_s"}
CLI_MAPPED["solve_ms"] = "solve_s"
# The rest of its --csv row, kept whole (cli/main.cpp, print_csv_header): a
# column the driver does not know stops the job, so none is dropped unseen.
CLI_COLUMNS = [
    "type",
    "n_verts",
    "n_arcs",
    "theta",
    "n_buckets",
    "n_labels_created",
    "n_dominance_checks",
    "n_non_dominated",
    "n_fixed_buckets",
    "n_eliminated_arcs",
    "label_state_bytes",
    "n_dominance_checks_fw",
    "n_dominance_checks_bw",
    "n_non_dominated_fw",
    "n_non_dominated_bw",
    "n_label_slots",
    *GAP_COLUMNS,
]
COLUMNS = [*BASE_COLUMNS, *CLI_COLUMNS]
# Columns a solved row leaves empty: the other step's, and the enumeration's.
EMPTY = {
    "--fix": {"elim_ms", "gap_eliminated_arcs", "gap_eliminated_share"},
    "--eliminate": {
        "fix_ms",
        "gap_fixed_buckets",
        "gap_fixed_share",
        "gap_closed_fw_buckets",
        "gap_closed_bw_buckets",
    },
}
NO_ENUMERATION = {"enum_paths", "enum_ms", "enum_complete"}
# The warnings cli/main.cpp prints when a cap cut the solve (solver_output.sh).
CAPPED = (": warning: the label cap cut the solve", ": warning: the memory limit stopped the solve")


@dataclass(frozen=True)
class GapArm(rc.Arm):
    """An arm of a study: its step and the share of the root gap it takes."""

    step: str = "--eliminate"  # or --fix
    scale: float = 1.0


def scale_name(scale: float) -> str:
    return f"x{scale:g}"


def gap_arm(threads: str, scale: float, step: str, *extra: str, name: str = "") -> GapArm:
    pinned = threads == "t2"
    args = ("--theta", THETA, *(("--threads", "2") if pinned else ()), *extra)
    full = "-".join(filter(None, (threads, name, scale_name(scale))))
    return GapArm(full, "bgspprc", "bench", args, pinned, step=step, scale=scale)


FIX_ARMS = tuple(gap_arm(t, s, "--fix") for s in SCALES for t in ("par", "t2"))
# Elimination on two threads at 1× only: the size plan's cut (#265).
ELIM_ARMS = tuple(
    gap_arm(t, s, "--eliminate", *by, *jumps, name=f"{method}-{jump}")
    for s in SCALES
    for t in ("par", "t2")
    if t == "par" or s == 1.0
    for method, by in (("bound", ()), ("label", ("--eliminate-label-based",)))
    for jump, jumps in (("jumps", ()), ("nojumps", ("--no-jump-arcs",)))
)
STUDIES = {"fix": FIX_ARMS, "elim": ELIM_ARMS}


def groups(arms: Iterable[GapArm]) -> tuple[tuple[rc.Arm, ...], ...]:
    """Each arm a group of its own, so that their order shifts."""
    return tuple((a,) for a in arms)


# ── The rows ──


def root_gaps() -> dict[tuple[str, str], float]:
    """θ by (instance, ng), in the instances' cost units, as --fix takes it."""
    path = rc.BENCH / "root_bounds.csv"
    if not path.exists():
        raise rc.JobError(f"no {path}: the root gaps come from it (#264)")
    with open(path) as f:
        return {(r["instance"], r["ng"]): float(r["theta"]) for r in csv.DictReader(f)}


def rows(ng: str, names: str = "") -> tuple[rc.Solve, ...]:
    """The rcspp files of an ng that have a root gap, or those named."""
    gaps = root_gaps()
    found = [(f, ng) for f in rc.files("rcspp", ng) if (f.stem, ng) in gaps]
    if names:
        by_name = {f.stem: (f, n) for f, n in found}
        if unknown := [n for n in names.split() if n not in by_name]:
            raise rc.JobError(f"ng{ng}: no instance with a root gap named {', '.join(unknown)}")
        return tuple(by_name[n] for n in names.split())
    return tuple(found)


def all_jobs() -> list[rc.Job]:
    """The jobs that solve, in the order to run them."""
    jobs = [
        rc.Job(f"{study}-ng{ng}", study, groups(STUDIES[study]), rows(ng))
        for ng in NGS
        for study in ("fix", "elim")
    ]
    smoke = tuple(s for ng, names in SMOKE_ROWS.items() for s in rows(ng, names))
    arms = groups((*FIX_ARMS, *ELIM_ARMS))
    return [*jobs, rc.Job("smoke", "smoke", arms, smoke, repeated=False)]


# ── The run ──


def parse(output: str) -> Row | None:
    """The first row the CLI's --csv printed, by column; None without one."""
    header: list[str] = []
    for line in output.splitlines():
        cells = line.split(",")
        if not header:
            if line.startswith("name,"):
                header = cells
        elif len(cells) == len(header):
            return dict(zip(header, cells, strict=True))
    return None


def seconds(ms: str) -> str:
    return f"{float(ms) / 1000:.6f}" if ms else ""


class GapRun(rc.Run):
    """run_comparison's run, solving row by row, each at its own gap."""

    def __init__(self, args: argparse.Namespace) -> None:
        super().__init__(args)
        self.gaps = root_gaps()

    def gap(self, solve: rc.Solve, arm: GapArm) -> float:
        return self.gaps[(solve[0].stem, solve[1])] * arm.scale

    def zero_gap(self, row: Row) -> bool:
        """Whether a result row's instance has a root gap of 0."""
        return self.gaps[(row["instance"], row["ng"])] == 0.0

    def left(
        self, job: rc.Job, rep: str, arm: rc.Arm, solves: Iterable[rc.Solve]
    ) -> list[rc.Solve]:
        """As in run_comparison, but a row of gap 0 only at 1×."""
        due = super().left(job, rep, arm, solves)
        if isinstance(arm, GapArm) and arm.scale != 1.0:
            due = [s for s in due if self.gaps[(s[0].stem, s[1])] != 0.0]
        return due

    def solve_command(
        self, arm: rc.Arm, measured: Path, solve: rc.Solve, timeout: int
    ) -> list[str]:
        """The CLI on one row, timed and measured as run_benchmarks.sh does."""
        assert isinstance(arm, GapArm)
        g = format(self.gap(solve, arm), ".10g")
        return [
            *self.limits(),
            *(("taskset", "-c", self.cpus) if arm.pinned else ()),
            sys.executable,
            str(rc.BENCH / "measure.py"),
            str(measured),
            "timeout",
            f"{timeout}s",
            str(self.solver(arm.build)),
            "--ng",
            solve[1],
            "--first-resource",
            "time",
            *arm.args,
            arm.step,
            g,
            "--csv",
            str(solve[0]),
        ]

    def solve_row(self, job: rc.Job, arm: rc.Arm, solve: rc.Solve, stamp: str) -> Row:
        """One row: the CLI's columns kept and its status, as run_benchmarks.sh
        gives them."""
        log = self.out / "log" / f"{job.name}.log"
        log.parent.mkdir(parents=True, exist_ok=True)
        with tempfile.TemporaryDirectory() as tmp:
            measured = Path(tmp) / "measured"
            command = self.solve_command(arm, measured, solve, job.timeout)
            with open(log, "a") as f:
                f.write(f"$ {' '.join(command)}\n")
            done = subprocess.run(command, capture_output=True, text=True, check=False)
            output = done.stdout + done.stderr
            with open(log, "a") as f:
                f.write(output)
            fields = measured.read_text().split() if measured.exists() else []
        row = dict.fromkeys(COLUMNS, "")
        row.update(instance=solve[0].stem, set=solve[0].parent.name, ng=solve[1], mode=arm.name)
        row.update(timestamp=stamp, first_resource="time")
        row.update(
            wall_s=fields[0] if fields else "", peak_kib=fields[1] if len(fields) > 1 else ""
        )
        code = done.returncode
        cli = parse(output) if code == 0 else None
        if code != 0:
            row["status"] = "TIMEOUT" if code == 124 else f"ERROR({code})"
        elif cli is None or not cli.get("cost") or not cli.get("ms"):
            row["status"] = "UNPARSED"
        elif any(w in output for w in CAPPED):
            row["status"] = "CAPPED"
        else:
            if missing := [c for c in (*CLI_MAPPED, *CLI_COLUMNS) if c not in cli]:
                raise rc.JobError(f"the solver has no column {', '.join(missing)}: an older build?")
            if unknown := [c for c in cli if c not in CLI_MAPPED and c not in CLI_COLUMNS]:
                raise rc.JobError(
                    f"the solver has columns {', '.join(unknown)} the driver does not keep:"
                    " add them to CLI_COLUMNS"
                )
            row.update({c: cli[c] for c in CLI_COLUMNS})
            row.update(status="OK", cost=cli["cost"], paths=cli["n_paths"])
            row.update(time_s=seconds(cli["ms"]), solve_s=seconds(cli["solve_ms"]))
        return row

    def run_call(self, job: rc.Job, arm: rc.Arm, path: Path, due: list[rc.Solve]) -> None:
        """Each row due, solved and written at once, replacing its row before."""
        stamp = datetime.now(timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ")
        for solve in due:
            row = self.solve_row(job, arm, solve, stamp)
            kept = list(read_runs(path)[1].values()) if path.exists() else []
            key = (row["instance"], row["set"], row["ng"])
            kept = [r for r in kept if (r["instance"], r["set"], r["ng"]) != key]
            write_rows(path, COLUMNS, [*kept, row])


# ── Builds and checks ──


def build(run: GapRun) -> None:
    """The bench build, from the commit checked out, which is recorded: the
    other jobs refuse to run at another."""
    commit = rc.head()
    if commit.endswith("-dirty"):
        raise rc.JobError("the checkout has uncommitted changes: the build would be of no commit")
    where = str(run.solver("bench").parent)
    flags = ["-DBGSPPRC_BENCHMARK_BUILD=ON", "-DCMAKE_EXPORT_COMPILE_COMMANDS=ON"]
    run.call("build", ["cmake", "-S", str(rc.REPO), "-B", where, *flags])
    run.call("build", ["cmake", "--build", where, "--target", "bgspprc-solve", "-j4"])
    (run.out / "commit.txt").write_text(commit + "\n")


def row_problems(arm: GapArm, r: Row) -> list[str]:
    """What is wrong with a solved row: an inexact first solve, a second solve
    of another cost, a rebuilt grid."""
    said = []
    if r["gap_exact"] != "1":
        said.append("the first solve is not exact")
    if r["cost_check"] != "ok":
        said.append(f"cost_check={r['cost_check']} ({r['cost']} then {r['resolve_cost']})")
    if r["resolve_rebuilt"] != "0":
        said.append("the second solve rebuilt the grid")
    return said


def check_rows(run: GapRun) -> str | None:
    """Every arm on `CHECK_ROWS`: each column filled, both costs equal; None
    when the time guard left some unsolved."""
    solves = tuple(s for ng, names in CHECK_ROWS.items() for s in rows(ng, names))
    arms = groups((*FIX_ARMS, *ELIM_ARMS))
    job = rc.Job("checks", "checks", arms, solves, repeated=False)
    if not run.solve(job):
        return None
    n = 0
    for (arm,) in arms:
        assert isinstance(arm, GapArm)
        for r in read_runs(run.csv("checks", rc.REPS[0], arm))[1].values():
            where = f"{arm.name} {r['instance']} ng{r['ng']}"
            if r["status"] != "OK":
                raise rc.JobError(f"{where}: {r['status']}")
            due = set(COLUMNS) - EMPTY[arm.step] - NO_ENUMERATION
            if empty := [c for c in COLUMNS if c in due and not r[c]]:
                raise rc.JobError(f"{where}: nothing in {', '.join(empty)}")
            if said := row_problems(arm, r):
                raise rc.JobError(f"{where}: {'; '.join(said)}")
            n += 1
    return f"{n} solves with every column and both costs equal"


def checks(run: GapRun) -> bool:
    """The checks; whether they are complete (else give the command again)."""
    print(f"instances: {rc.check_instances(run)}", flush=True)
    print(f"memory: {rc.check_memory()}", flush=True)
    if (said := check_rows(run)) is None:
        print("checks: rows left, as at the time guard", flush=True)
        return False
    print(f"rows: {said}", flush=True)
    (run.out / "checks.txt").write_text(rc.head() + "\n")
    return True


# ── Results ──


def verdict(
    run: GapRun, arms: Iterable[rc.Arm], rows_of: dict[str, list[Row]]
) -> tuple[list[str], bool]:
    """Lines on an experiment's rows by status, those of root gap 0 apart,
    and on each solved row that fails `row_problems`; whether none does."""
    statuses: dict[bool, Counter[str]] = {False: Counter(), True: Counter()}
    bad = []
    for arm in arms:
        assert isinstance(arm, GapArm)
        for r in rows_of[arm.name]:
            statuses[run.zero_gap(r)][r["status"]] += 1
            if r["status"] == "OK" and (said := row_problems(arm, r)):
                bad.append(f"  {arm.name} {r['instance']} ng{r['ng']}: {'; '.join(said)}")
    lines = [
        f"rows{label}: " + ", ".join(f"{n} {s}" for s, n in sorted(statuses[zero].items()))
        for zero, label in ((False, ""), (True, " of gap 0"))
        if statuses[zero]
    ]
    return [*lines, *bad], not bad


def split_zero_gap(run: GapRun, experiment: str, arms: Iterable[rc.Arm]) -> None:
    """Move the rows of root gap 0 out of each merged DIR/results/STUDY/ARM.csv
    into DIR/results/STUDY/gap0/ARM.csv: they run at 1× only, and the gap
    cannot fix or eliminate there what it can elsewhere."""
    where = run.out / "results" / experiment
    for arm in arms:
        path = where / f"{arm.name}.csv"
        columns, merged = read_runs(path)
        zero = [r for r in merged.values() if run.zero_gap(r)]
        if not zero:
            continue
        write_rows(path, columns, [r for r in merged.values() if not run.zero_gap(r)])
        write_rows(where / "gap0" / f"{arm.name}.csv", columns, zero)


def report(run: GapRun, jobs: list[rc.Job]) -> bool:
    """Merge every complete study and check its rows: whether all is well."""
    ok = True
    for experiment in ("fix", "elim", "smoke"):
        mine = [j for j in jobs if j.experiment == experiment]
        if left := sum(map(run.solves_left, mine)):
            print(f"{experiment}: {left} solves left")
            continue
        arms = [a for (a,) in mine[0].arms]
        if experiment != "smoke":
            rc.merged(run, arms, experiment, apart=True)
            split_zero_gap(run, experiment, arms)
        # Every run is checked, not the merged row, which keeps one run's.
        rows_of = {
            a.name: [
                r
                for rep in rc.REPS
                if (p := run.csv(experiment, rep, a)).exists()
                for r in read_runs(p)[1].values()
            ]
            for a in arms
        }
        lines, good = verdict(run, arms, rows_of)
        where = "" if experiment == "smoke" else f" ({run.out / 'results' / experiment})"
        print(f"\n{experiment}{where}")
        print("\n".join(lines))
        if experiment != "smoke":
            try:
                print(f"\n{gap_report(run.out, experiment)}")
            except ValueError as e:  # a row the tables cannot read
                print(f"\n{experiment}: no tables: {e}")
                good = False
        ok = ok and good
    return ok


# ── The command line ──


def status(run: GapRun, jobs: list[rc.Job]) -> None:
    for name, marker in (("build", "commit.txt"), ("checks", "checks.txt")):
        print(f"{name:<12} {'done' if (run.out / marker).exists() else 'not done'}")
    for job in jobs:
        n = run.solves_left(job)
        taken = rc.hours(run, {job.name})
        print(f"{job.name:<12} {f'{n} solves left' if n else 'done':<18} {taken:.2f} h")
    for study, stop in STOP_HOURS.items():
        taken = rc.hours(run, {j.name for j in jobs if j.experiment == study})
        print(f"{study}: {taken:.2f} h of its {stop:g} h")


def run_job(run: GapRun, name: str, jobs: list[rc.Job], over: bool) -> int:
    """A job by name: 0 when it is complete, 3 when some is left."""
    job = next((j for j in jobs if j.name == name), None)
    if job is not None and job.experiment in STOP_HOURS and not over:
        stop = STOP_HOURS[job.experiment]
        taken = rc.hours(run, {j.name for j in jobs if j.experiment == job.experiment})
        if taken >= stop:
            raise rc.JobError(
                f"{job.experiment} has taken {taken:.1f} h, its stop is at {stop:g} h:"
                " ask first, then give --over"
            )
        # A job under way stops there too, as at its time guard.
        run.deadline = min(run.deadline, time.monotonic() + 3600 * (stop - taken))
    rc.check_pinning(run.cpus)
    if name != "build":
        rc.check_commit(run)
        rc.wait_for_idle(run.max_busy)
    start = time.monotonic()
    try:
        if name == "build":
            build(run)
            return 0
        if name == "checks":
            return 0 if checks(run) else 3
        assert job is not None
        complete = run.solve(job)
    finally:
        rc.log_hours(run, name, start)
    print(f"{name}: " + ("complete" if complete else f"{run.solves_left(job)} solves left"))
    return 0 if complete else 3


def main(argv: list[str] | None = None) -> int:
    assert __doc__ is not None
    ap = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    ap.add_argument("job", metavar="JOB", help="a job, `status` or `report`")
    ap.add_argument("--out", type=Path, required=True, metavar="DIR", help="the run's directory")
    ap.add_argument("--cpus", default="4,5", help="the two-thread arms' CPUs (default: 4,5)")
    ap.add_argument("--minutes", type=float, default=45, help="start no call after (default: 45)")
    ap.add_argument(
        "--memory", default="64G", help="limit per solve, or `none` without systemd (default: 64G)"
    )
    ap.add_argument(
        "--max-busy", type=float, default=0.05, help="CPU share in use at the start (default: 0.05)"
    )
    ap.add_argument("--over", action="store_true", help="go on past a study's STOP_HOURS")
    args = ap.parse_args(argv)
    try:
        run = GapRun(args)
        run.out.mkdir(parents=True, exist_ok=True)
        jobs = all_jobs()
        if args.job == "status":
            status(run, jobs)
            return 0
        if args.job == "report":
            return 0 if report(run, jobs) else 1
        names = ["build", "checks", *(j.name for j in jobs)]
        if args.job not in names:
            ap.error(f"no job {args.job}: one of {', '.join(names)}")
        return run_job(run, args.job, jobs, args.over)
    except (rc.JobError, MergeError) as e:
        print(f"error: {e}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    sys.exit(main())
