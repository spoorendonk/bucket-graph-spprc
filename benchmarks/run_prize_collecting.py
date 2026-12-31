#!/usr/bin/env python3
"""Run the timed comparison on the prize-collecting family, job by job (#340).

Usage:
    python3 benchmarks/run_prize_collecting.py --out DIR status
    python3 benchmarks/run_prize_collecting.py --out DIR JOB
    python3 benchmarks/run_prize_collecting.py --out DIR report [--smoke]

Both solvers solve the elementary problem to a proof, each by its own method,
on the 96 instances fetch_prize_collecting.sh fetches (PC_MAIN=binding):

  t2         bgspprc on two-word ng sets, --ng 8 --dynamic-ng
             --dynamic-ng-cutoff (each round at the cost of the cheapest
             elementary path known, #337), two threads
  par        the same on every thread
  PWBucket   PathWyse 1.1.0 on the record's files as published: DSSR, two
             searches at once, with the record's pathwyse.set but for its join
             (`bucket_node`, faster here than the record's `ordered`), its time
             limit (the outer `timeout` decides) and its data collection (off)

With --symmetric, in a DIR of its own, one arm instead, on the 48 instances
without time windows, which alone are symmetric (#393), and no `long`:

  sym-t1     bgspprc as `t2` but for --symmetric and one thread

`t2` and `PWBucket` are pinned to --cpus, `sym-t1` to the first. The jobs, in the order to run them:

  build    both solvers with the benchmark flags, in DIR/builds; every other
           job refuses another commit
  checks   the record's files, one easy instance per arm with every column, the
           build records and the memory measured
  smoke    the 16 instances of one graph, two of each class but the size, per
           arm at 30 s: no timing, and no idle machine asked for
  warmup   all 96 at 120 s, once per arm; `status` then projects the rest
  main     three repetitions of what the warm-up proved; a row it did not
           prove is run once more, not three times
  long     600 s, once, `t2` and `PWBucket` on what that arm did not prove

A job starts no solve once it is 45 min old (`--minutes`), so it ends within 48
min, `long` within 56, and exits 3 with some left: give the same command again.
Rows are written as they finish. `warmup` and `main` stop once they have taken
8 h, and go on only with --over-8h.

A row is OK, a proven elementary optimum, only when its solver ends normally
and says so, and its path, walked through the instance, is elementary and
feasible and has its cost. Everything else has no cost and is named: TIMEOUT,
MEMORY (killed, 137, at half of --memory or more), CAPPED (bgspprc's label or
memory cap), CYCLIC (bgspprc stopped on a path with a cycle, a bound), BOUND
(PathWyse the same), NO_PATH, WRONG (a claimed optimum whose path does not
walk or costs something else, or that another repetition of the arm beats: the
report fails on it), and ERROR(rc) for another crash. Output the script does
not know, or a run stopped from outside, is no row: the job stops.

`report` merges the repetitions into DIR/results/{main,long}/ARM.csv, checks
every proven cost against the record's optima, prize_collecting_optima.csv and
the other arms, and prints the tables (`compute_means.py prize-collecting`).
"""

from __future__ import annotations

import argparse
import csv
import re
import shutil
import subprocess
import sys
import tempfile
import time
from collections.abc import Iterable
from datetime import datetime, timezone
from pathlib import Path

import compute_means as cm
import run_comparison as rc
from merge_repetitions import MergeError, merge_row
from pathwyse_to_sppg import FormatError, Sppg, parse_pathwyse, read_sppg, to_sppg, walk
from pathwyse_to_sppg import write_sppg as sppg_text

FAMILY = "prize_collecting"
STAMP = "22097942 main=binding"  # fetch_prize_collecting.sh's, of this record
SECONDS = 120
LONG_SECONDS = 600
SMOKE_SECONDS = 30
EASY = "Loggi-n401-k23.vrp-n50-c25-nl8-tw1"
EASY_SYMMETRIC = "Loggi-n401-k23.vrp-n50-c25-nl8-tw0"
SMOKE_BASE = "Loggi-n401-k23.vrp"
FIXTURE = rc.REPO / "tests" / "fixtures" / "spprclib" / "B-n45-k6-54.sppcc"
# What changes in the record's settings. The join is the one PathWyse's
# SUGGESTED_SETTINGS.md gives for PWBucket (#340 compares the two);
# problem/memory_threshold stays: by its documentation it is a node count, not
# a memory limit.
SETTINGS = {
    "algo/default/join/type": "bucket_node",
    "algo/default/timelimit": "0",
    "data_collection/level": "-1",
    "output/write": "0",
}
COLUMNS = [
    "instance",
    "limit_s",
    "status",
    "cost",
    "time_s",
    "solve_s",
    "wall_s",
    "peak_kib",
    "rounds",
    "tour",
    "timestamp",
]

# The cutoff is for one best path, which these instances ask for (#341). It is
# opt-in in the engine, as with --max-paths above 1 it returns fewer paths.
DYNAMIC = ("--ng", "8", "--dynamic-ng", "--dynamic-ng-cutoff")
T2 = rc.Arm("t2", "bgspprc", "bench", (*DYNAMIC, "--threads", "2"))
PAR = rc.Arm("par", "bgspprc", "bench", DYNAMIC, pinned=False)
PWBUCKET = rc.Arm("PWBucket", "pathwyse", "pathwyse-patched", ())
ARMS = (T2, PAR, PWBUCKET)
LONG_ARMS = (T2, PWBUCKET)
SYM = rc.Arm("sym-t1", "bgspprc", "bench", (*DYNAMIC, "--symmetric", "--threads", "1"))

Row = cm.Row


# ── What a solver's output says ──


def failure(code: int) -> str:
    """The status of an exit that is not 0."""
    if code == 124:
        return "TIMEOUT"
    return "MEMORY" if code == 137 else f"ERROR({code})"


def proven(instance: Sppg, cost: str, tour: str, cells: Row) -> Row:
    """The row of a claimed optimum, whose tour must walk at its cost."""
    row = {"status": "OK", "cost": f"{float(cost):.3f}", "tour": tour, **cells}
    try:
        walked = walk(instance, [int(v) for v in tour.split()])
    except ValueError as e:
        print(f"WRONG: the optimal tour {tour}: {e}", file=sys.stderr)
        return {"status": "WRONG", "tour": tour}
    if abs(walked - float(cost)) > cm.PC_TOLERANCE:
        print(f"WRONG: the optimal tour {tour} costs {walked}, not {cost}", file=sys.stderr)
        return {"status": "WRONG", "tour": tour}
    return row


def read_bgspprc(code: int, out: str, path: str, instance: Sppg) -> Row:
    """A row's cells from the output of `bgspprc-solve --csv --dynamic-ng` and
    the file --write-path wrote, empty without one."""
    if code != 0:
        return {"status": failure(code)}
    lines = out.splitlines()
    head = next((i for i, line in enumerate(lines) if line.startswith("name,")), None)
    if head is None:
        return {"status": "UNPARSED"}
    r = next(csv.DictReader(lines[head : head + 2]), None)
    if r is None or not r.get("ng_status") or not r.get("solve_ms"):
        return {"status": "UNPARSED"}
    # A capped solve exits 0 and may well say `elementary` of the path it has.
    if ": the result is not exact" in out:
        return {"status": "CAPPED", "rounds": r["ng_rounds"]}
    if r["ng_status"] == "no-path":
        return {"status": "NO_PATH", "rounds": r["ng_rounds"]}
    if "with a cycle on the best path" in out:
        return {"status": "CYCLIC", "rounds": r["ng_rounds"]}
    tour = re.search(r"^path ([\d ]+)$", path, re.MULTILINE)
    if r["ng_status"] != "elementary" or "# elementary: yes  exact: yes\n" not in path or not tour:
        return {"status": "UNPARSED"}
    times = {
        c: f"{float(r[ms]) / 1000:.6f}" for c, ms in (("time_s", "ms"), ("solve_s", "solve_ms"))
    }
    return proven(instance, r["cost"], tour[1], {**times, "rounds": r["ng_rounds"]})


def read_pathwyse(code: int, out: str, instance: Sppg) -> Row:
    """A row's cells from PathWyse 1.1.0's output."""
    if code != 0:
        return {"status": failure(code)}

    def value(label: str) -> str:
        m = re.search(rf"^\s*{label}\s*:\s*(\S.*?)\s*$", out, re.MULTILINE)
        return m[1] if m else ""

    solution = value("Solution Status")
    if solution == "Super optimal":
        return {"status": "BOUND"}
    cost, timer, solve = value("Obj"), value("Setup and solve time"), value("PWBucket Time")
    tour = value("Tour")
    ended = value("PWBucket Status") == "Optimization complete"
    if solution != "Optimal" or not (ended and cost and timer and solve and tour):
        return {"status": "UNPARSED"}
    return proven(instance, cost, tour, {"time_s": timer, "solve_s": solve})


def kib(size: str) -> int:
    """A systemd memory size, as 64G, in KiB."""
    m = re.fullmatch(r"(\d+)([MGT])", size)
    if m is None:
        raise rc.JobError(f"--memory {size}: give a size as 64G, or none")
    return int(m[1]) << 10 * " MGT".index(m[2])


def no_result(status: str) -> bool:
    """Whether a status is a failure of the scripts or from outside, to be run
    again, not scored."""
    return status == "UNPARSED" or (status.startswith("ERROR") and not cm.solver_failure(status))


def settings(record: str) -> str:
    """The record's pathwyse.set with SETTINGS in it."""
    left = dict(SETTINGS)
    lines = []
    for line in record.splitlines():
        key = line.partition("=")[0].strip()
        lines.append(f"{key} = {left.pop(key)}" if key in left else line)
    if left:
        raise rc.JobError(f"the record's pathwyse.set has no {', '.join(left)}")
    return "\n".join(lines) + "\n"


# ── The run ──


def read_rows(path: Path) -> dict[str, Row]:
    """An arm's rows by instance; none without the CSV."""
    if not path.exists():
        return {}
    with open(path, newline="") as f:
        return {r["instance"]: r for r in csv.DictReader(f)}


def write_rows(path: Path, rows: Iterable[Row]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    tmp = path.with_suffix(".tmp")
    with open(tmp, "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=COLUMNS, restval="", lineterminator="\n")
        w.writeheader()
        w.writerows(rows)
    tmp.replace(path)


class PrizeRun(rc.Run):
    """run_comparison's experiment directory, solving one instance a call."""

    def __init__(self, args: argparse.Namespace) -> None:
        super().__init__(args)
        self.data: Path = args.instances.resolve() / FAMILY
        self.symmetric: bool = args.symmetric
        self.arms: tuple[rc.Arm, ...] = (SYM,) if self.symmetric else ARMS
        self.long_arms: tuple[rc.Arm, ...] = () if self.symmetric else LONG_ARMS
        self.easy = EASY_SYMMETRIC if self.symmetric else EASY

    def checked(self) -> str:
        """What `checks` leaves for the jobs after it: the commit and the mode."""
        mode = "symmetric\n" if self.symmetric else ""
        return (self.out / "commit.txt").read_text() + mode

    def files(self) -> list[str]:
        return sorted(p.stem for p in (self.data / "sppg").glob("*.sppg"))

    def instances(self) -> list[str]:
        """Those the arms solve: a symmetric one has no time windows."""
        return [n for n in self.files() if not self.symmetric or cm.pc_class(n)["tw"] == "0"]

    def rows(self, experiment: str, rep: str, arm: rc.Arm) -> dict[str, Row]:
        return read_rows(self.csv(experiment, rep, arm))

    def pin(self, arm: rc.Arm) -> str:
        return self.cpus.split(",")[0] if arm == SYM else self.cpus

    def solver_command(self, arm: rc.Arm, name: str) -> list[str]:
        if arm.solver == "bgspprc":
            path = self.data / "sppg" / f"{name}.sppg"
            solver = [str(self.solver(arm.build)), "--csv", "--write-path", "."]
            return [*solver, *arm.args, str(path)]
        binary = self.out / "builds" / arm.build / "bin" / "pathwyse"
        return [str(binary), str(self.data / "pathwyse" / name)]

    def solve_one(self, job: str, arm: rc.Arm, name: str, limit: int) -> Row:
        """One solve in a directory of its own, where PathWyse reads its
        settings; the output goes to DIR/log/JOB.log."""
        timeout = shutil.which("timeout") or shutil.which("gtimeout")
        if timeout is None:
            raise rc.JobError("no timeout command (coreutils)")
        with tempfile.TemporaryDirectory(prefix="prize.") as tmp:
            measured = Path(tmp) / "measured"
            if arm.solver == "pathwyse":
                record = (self.data / "pathwyse.set").read_text()
                Path(tmp, "pathwyse.set").write_text(settings(record))
            command = [
                *self.limits(),
                *(("taskset", "-c", self.pin(arm)) if arm.pinned else ()),
                *(sys.executable, str(rc.BENCH / "measure.py"), str(measured)),
                # In the job's process group, so that Ctrl-C reaches the solver
                # and leaves none running on the CPUs of the next job.
                *(timeout, "--foreground", f"{limit}s"),
                *self.solver_command(arm, name),
            ]
            done = subprocess.run(
                command, cwd=tmp, text=True, stdout=subprocess.PIPE, stderr=subprocess.STDOUT
            )
            written = Path(tmp, f"{name}.path")
            path = written.read_text() if written.exists() else ""
            wall, _, peak = (measured.read_text() if measured.exists() else "").partition(" ")
        log = self.out / "log" / f"{job}.log"
        log.parent.mkdir(parents=True, exist_ok=True)
        with open(log, "a") as f:
            f.write(f"$ {' '.join(command)}\n{done.stdout}(exit {done.returncode})\n")
        # The `checks` job holds this file to be the converted PathWyse one.
        instance = read_sppg((self.data / "sppg" / f"{name}.sppg").read_text())
        if arm.solver == "bgspprc":
            row = read_bgspprc(done.returncode, done.stdout, path, instance)
        else:
            row = read_pathwyse(done.returncode, done.stdout, instance)
        # The kernel's kill at the limit comes near it, one from outside at any
        # size, or with no limit.
        limited = self.memory != "none" and int(peak or 0) >= kib(self.memory) / 2
        if row["status"] == "MEMORY" and not limited:
            raise rc.JobError(f"{arm.name} {name}: killed, not at the memory limit: see {log}")
        if no_result(row["status"]):
            raise rc.JobError(f"{arm.name} {name}: {row['status']} is no result: see {log}")
        stamp = datetime.now(timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ")
        row |= {"instance": name, "limit_s": str(limit), "timestamp": stamp}
        return row | {"wall_s": wall.strip(), "peak_kib": peak.strip()}

    # What is left of each job, as (repetition, arm, instance).

    def todo(self, job: str) -> list[tuple[str, rc.Arm, str]]:
        names = self.instances()
        if job == "smoke":
            picked = [n for n in names if n.startswith(SMOKE_BASE)]
            return self.missing(job, ["once"], self.arms, picked)
        if job == "warmup":
            return self.missing("main", rc.REPS[:1], self.arms, names)
        if job == "main":
            return self.missing("main", rc.REPS[1:], self.arms, names)
        return self.missing("long", ["once"], self.long_arms, names) if self.long_arms else []

    def missing(
        self, experiment: str, reps: Iterable[str], arms: tuple[rc.Arm, ...], names: list[str]
    ) -> list[tuple[str, rc.Arm, str]]:
        """The solves due without a row, instance by instance, the arms in
        another order each repetition."""
        found = []
        due_long = {a.name: self.unproven(a) for a in arms} if experiment == "long" else {}
        warm = {a.name: self.rows("main", rc.REPS[0], a) for a in arms}
        for i, rep in enumerate(reps):
            done = {a.name: self.rows(experiment, rep, a) for a in arms}
            k = i % len(arms)
            for name in names:
                for arm in arms[k:] + arms[:k]:
                    if name in done[arm.name]:
                        continue
                    if experiment == "long" and name not in due_long[arm.name]:
                        continue
                    # After an unproven warm-up, one more run and no third.
                    if rep in rc.REPS[2:]:
                        first = warm[arm.name].get(name, {"status": "OK"})
                        if first["status"] != "OK":
                            continue
                    found.append((rep, arm, name))
        return found

    def unproven(self, arm: rc.Arm) -> set[str]:
        """What an arm's main pass did not prove."""
        return {r["instance"] for r in self.merged(arm) if r["status"] != "OK"}

    def merged(self, arm: rc.Arm) -> list[Row]:
        """An arm's main pass: medians where the warm-up proved the row, else
        its second run (the warm-up is never a result)."""
        warm = self.rows("main", rc.REPS[0], arm)
        reps = [self.rows("main", rep, arm) for rep in rc.REPS[1:]]
        rows = []
        for name in sorted(warm):
            runs = [r[name] for r in reps if name in r]
            if len(runs) != (len(reps) if warm[name]["status"] == "OK" else 1):
                raise rc.JobError(f"{arm.name} {name}: the main pass is not complete")
            # One wrong answer is the row's, whatever the other runs say.
            if wrong := [r for r in (warm[name], *runs) if r["status"] == "WRONG"]:
                rows.append(wrong[0])
                continue
            if warm[name]["status"] != "OK":
                rows.append(runs[0])
                continue
            # Two claimed optima that both walk at their cost: the dearer one
            # is none.
            claims = [r for r in (warm[name], *runs) if r["status"] == "OK"]
            worst = max(claims, key=lambda r: float(r["cost"]))
            if float(worst["cost"]) - min(float(r["cost"]) for r in claims) > cm.PC_TOLERANCE:
                blank = dict.fromkeys(("cost", "time_s", "solve_s", "rounds"), "")
                rows.append(worst | blank | {"status": "WRONG"})
                continue
            rows.append(merge_row(f"{arm.name} {name}", warm[name], runs))
        return rows

    def work(self, job: str) -> bool:
        """Run what is left of a job until the time guard: whether it is
        complete."""
        limit = {"smoke": SMOKE_SECONDS, "long": LONG_SECONDS}.get(job, SECONDS)
        experiment = "main" if job == "warmup" else job
        for rep, arm, name in self.todo(job):
            if time.monotonic() >= self.deadline:
                return False
            row = self.solve_one(job, arm, name, limit)
            path = self.csv(experiment, rep, arm)
            write_rows(path, [*read_rows(path).values(), row])
            said = row.get("time_s") or row["wall_s"]
            print(f"{rep} {arm.name} {name}: {row['status']} {said}", flush=True)
        return True


# ── Build and checks ──


def build(run: PrizeRun) -> None:
    """Both solvers, from the commit checked out, which is recorded."""
    commit = rc.head()
    if commit.endswith("-dirty"):
        raise rc.JobError("the checkout has uncommitted changes: the builds would be of no commit")
    solver = run.solver("bench")
    options = ["-DBGSPPRC_BENCHMARK_BUILD=ON", "-DBGSPPRC_NG_WORDS=2", "-DBGSPPRC_BUILD_TESTS=OFF"]
    options += ["-DCMAKE_EXPORT_COMPILE_COMMANDS=ON"]
    run.call("build", ["cmake", "-S", str(rc.REPO), "-B", str(solver.parent), *options])
    run.call("build", ["cmake", "--build", str(solver.parent), "--target", solver.name, "-j4"])
    record = [sys.executable, str(rc.BENCH / "build_record.py"), str(run.out / "bgspprc.build.txt")]
    run.call("build", [*record, str(solver.parent), solver.name])
    if run.symmetric:
        (run.out / "commit.txt").write_text(commit + "\n")
        return
    # run_pathwyse.sh clones, patches and builds PathWyse, records its flags
    # and refuses others, then solves the instance it is given.
    env = {
        "SOLVE": solver,
        "PATHWYSE_DIR": run.out / "builds" / PWBUCKET.build,
        "PATHWYSE_CSV": run.out / "pathwyse.csv",
        "PATHWYSE_CONVERTED_DIR": run.out / "converted",
    }
    script = [str(rc.BENCH / "run_pathwyse.sh"), str(FIXTURE)]
    run.call("build", ["env", *(f"{k}={v}" for k, v in env.items()), *script])
    (run.out / "commit.txt").write_text(commit + "\n")


def check_record(run: PrizeRun) -> str:
    """The files are the record's, converted as the arms need them."""
    stamp = run.data / ".record"
    if not stamp.exists() or stamp.read_text().strip() != STAMP:
        raise rc.JobError(f"{run.data} is not `{STAMP}`: run fetch_prize_collecting.sh")
    names = run.files()
    if len(names) != cm.PC_INSTANCES:
        raise rc.JobError(f"{len(names)} instances, not {cm.PC_INSTANCES}")
    for name in names:
        pw = parse_pathwyse((run.data / "pathwyse" / name).read_text(), name)
        if (run.data / "sppg" / f"{name}.sppg").read_text() != sppg_text(to_sppg(pw, "binding")):
            raise rc.JobError(f"{name}.sppg is not what the converter writes: fetch again")
    return f"{len(names)} instances, converted with binding"


def checks(run: PrizeRun) -> None:
    done = run.out / "checks.txt"
    done.unlink(missing_ok=True)
    print(f"record: {check_record(run)}", flush=True)
    optimum = cm.pc_references(run.data / "PC_results.csv")[run.easy]
    for arm in run.arms:
        row = run.solve_one("checks", arm, run.easy, SECONDS)
        ours = arm.solver == "bgspprc"
        empty = [c for c in COLUMNS if (ours or c != "rounds") and not row.get(c)]
        if row["status"] != "OK" or empty:
            raise rc.JobError(f"{arm.name} {run.easy}: {row['status']}, nothing in {empty}")
        if abs(float(row["cost"]) - optimum) > cm.PC_TOLERANCE:
            raise rc.JobError(f"{arm.name} {run.easy}: {row['cost']}, the optimum is {optimum}")
    print(f"rows: {len(run.arms)} arms prove {run.easy}, every column filled", flush=True)
    for name in sorted({a.solver for a in run.arms}):
        last = (run.out / f"{name}.build.txt").read_text().splitlines()[-1]
        if last != "benchmark flags: yes":
            raise rc.JobError(f"{name}'s build record: {last}")
    print("builds: with the benchmark flags", flush=True)
    print(f"memory: {rc.check_memory()}", flush=True)
    done.write_text(run.checked())


# ── Status, report and the command line ──


def projected(run: PrizeRun, job: str) -> float:
    """At most what a job's solves take, in hours: by their warm-up wall time,
    or the whole limit in the long pass."""
    todo = run.todo(job)
    if job == "long":
        return len(todo) * LONG_SECONDS / 3600
    warm = {a.name: run.rows("main", rc.REPS[0], a) for a in run.arms}
    return sum(float(warm[a.name][n]["wall_s"] or SECONDS) for _, a, n in todo) / 3600


def status(run: PrizeRun) -> None:
    built = (run.out / "commit.txt").exists()
    print(f"{'build':<8} {'done' if built else 'not done'}")
    print(f"{'checks':<8} {'done' if (run.out / 'checks.txt').exists() else 'not done'}")
    ready = True  # each pass is planned from the one before
    for job in ("warmup", "main", "long"):
        if not ready:
            print(f"{job:<8} waits for the job before it")
            continue
        n = len(run.todo(job))
        line = f"{job:<8} {f'{n} solves left' if n else 'done':<18}"
        line += f" {rc.hours(run, {job}):.2f} h taken"
        if n and job != "warmup":
            line += f", at most {projected(run, job):.1f} h left"
        print(line)
        ready = n == 0


def report(run: PrizeRun, smoke: bool) -> bool:
    """The merged rows and their tables; whether every cost agrees."""
    results = run.out / ("results-smoke" if smoke else "results")
    if smoke:
        if left := len(run.todo("smoke")):
            raise rc.JobError(f"smoke has {left} solves left")
        for arm in run.arms:
            write_rows(
                results / "main" / f"{arm.name}.csv", run.rows("smoke", "once", arm).values()
            )
    else:
        for job in ("warmup", "main"):
            if left := len(run.todo(job)):
                raise rc.JobError(f"{job} has {left} solves left")
        for arm in run.arms:
            write_rows(results / "main" / f"{arm.name}.csv", run.merged(arm))
        for arm in run.long_arms:
            write_rows(results / "long" / f"{arm.name}.csv", run.rows("long", "once", arm).values())
        if left := len(run.todo("long")):
            print(f"The long pass has {left} solves left: its counts are not final.\n")
    text, ok = cm.pc_report(results, run.data / "PC_results.csv")
    print(text)
    return ok


def run_job(run: PrizeRun, name: str, over: bool) -> int:
    """A job by name: 0 when it is complete, 3 when some is left."""
    if name in ("warmup", "main") and not over:
        if (taken := rc.hours(run, {"warmup", "main"})) >= rc.MAIN_HOURS:
            raise rc.JobError(
                f"the main pass has taken {taken:.1f} h, its stop is at {rc.MAIN_HOURS:.0f} h:"
                " ask first, then give --over-8h"
            )
        run.deadline = min(run.deadline, time.monotonic() + 3600 * (rc.MAIN_HOURS - taken))
    if name != "build":
        rc.check_pinning(run.cpus)
        rc.check_commit(run)
    if name in ("warmup", "main", "long"):
        done = run.out / "checks.txt"
        if not done.exists() or done.read_text() != run.checked():
            raise rc.JobError("the checks are not done on this build: run the job `checks` first")
        before = {"main": ("warmup",), "long": ("warmup", "main")}.get(name, ())
        for job in before:
            if left := len(run.todo(job)):
                raise rc.JobError(f"{job} has {left} solves left: {name} is planned from it")
        rc.wait_for_idle(run.max_busy)
    start = time.monotonic()
    try:
        if name == "build":
            build(run)
            return 0
        if name == "checks":
            checks(run)
            return 0
        complete = run.work(name)
    finally:
        rc.log_hours(run, name, start)
    print(f"{name}: " + ("complete" if complete else f"{len(run.todo(name))} solves left"))
    return 0 if complete else 3


def main(argv: list[str] | None = None) -> int:
    assert __doc__ is not None
    ap = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    jobs = ("build", "checks", "smoke", "warmup", "main", "long")
    ap.add_argument("job", choices=(*jobs, "status", "report"), metavar="JOB", help="see above")
    ap.add_argument("--out", type=Path, required=True, metavar="DIR", help="the run's directory")
    ap.add_argument(
        "--instances", type=Path, default=rc.INSTANCES, help="fetch script's INSTANCES_DIR"
    )
    ap.add_argument("--cpus", default="4,5", help="the two-thread arms' CPUs (default: 4,5)")
    ap.add_argument("--minutes", type=float, default=45, help="start no solve after (default: 45)")
    ap.add_argument(
        "--memory", default="64G", help="limit per solve, or `none` without systemd (default: 64G)"
    )
    ap.add_argument(
        "--max-busy", type=float, default=0.05, help="CPU share in use at the start (default: 0.05)"
    )
    ap.add_argument("--over-8h", action="store_true", help="go on past the main pass's 8 h stop")
    ap.add_argument(
        "--symmetric",
        action="store_true",
        help="run sym-t1 alone, on the instances without time windows",
    )
    ap.add_argument("--smoke", action="store_true", help="report: on the smoke's rows")
    args = ap.parse_args(argv)
    run = PrizeRun(args)
    run.out.mkdir(parents=True, exist_ok=True)
    try:
        if args.job == "status":
            status(run)
            return 0
        if args.job == "report":
            return 0 if report(run, args.smoke) else 1
        return run_job(run, args.job, args.over_8h)
    except (rc.JobError, MergeError, FormatError) as e:
        print(f"error: {e}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    sys.exit(main())
