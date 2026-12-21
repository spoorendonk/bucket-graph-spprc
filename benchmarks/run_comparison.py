#!/usr/bin/env python3
"""Run the comparison with PathWyse 1.1.0 and its side runs, job by job (#254).

Usage:
    python3 benchmarks/run_comparison.py --out DIR status
    xk lock -- python3 benchmarks/run_comparison.py --out DIR JOB
    python3 benchmarks/run_comparison.py --out DIR report

`status` lists the jobs in the order to run them and what each has left. A job
starts no call of a run script once it is 45 min old (`--minutes`), and a call
has at most 5 solves of at most 120 s, so it ends within an hour; it exits 0
when it is complete and 3 when some is left: give the same command again. What
is done is read from the CSVs under DIR. The timed comparison stops the same way
once its jobs have taken 8 h (DIR/hours.csv), and goes on only with --over-8h.

  build      both solvers' builds, under DIR/builds
  checks     the instances against a fresh fetch, the build records, every
             column, the memory measured, the threads that work, the costs
  patch      PathWyse with and without its timer patch, one solve each, for
             the costs
  builds-N   48 fixed rows on the benchmark builds and on plain ones
  SET-ngK-N  the timed comparison: bgspprc on every thread (`par`) and on two
             (`t2`), PWDefault and PWBucket on two
  rcspp-ng16 bgspprc on every thread, for the pull labelling table
  rcspp-capacity
             24 fixed rcspp rows with capacity as the first resource instead of
             time, to set against the timed comparison's
  rcspp-theta, rcspp-ng4
             untimed: the costs on rcspp, see `compute_means.py rcspp-costs`
  smoke      a few rows of each family, not part of the run

A timed job has a warm-up and three repetitions; a row that does not finish in
the warm-up is not repeated. The arms run back to back on the same instances
and their order shifts by one each repetition; where an arm is one of several
builds of a solver, so does the order of those.

`report` merges the repetitions (merge_repetitions.py) of what is complete into
DIR/results, and prints the tables, the build comparison and, apart from the
tables, the capacity-first rows.

On rcspp every solver lists time first, but in rcspp-capacity.

Arms on two threads are pinned to `--cpus`, two physical cores. Each call has a
systemd scope with a memory limit and no swap. A job does not start on a busy
machine.
"""

from __future__ import annotations

import argparse
import csv
import hashlib
import subprocess
import sys
import tempfile
import threading
import time
from collections import defaultdict
from collections.abc import Callable, Iterable
from dataclasses import dataclass, replace
from datetime import datetime, timezone
from pathlib import Path
from typing import TypeVar

from compute_means import (
    PW11_DIR,
    TIMEOUT,
    Row,
    first_resource,
    rcspp_costs_table,
    script_failure,
    shifted_geomean,
)
from merge_repetitions import COST_TOLERANCE, MergeError, merge, read_runs, write_rows

BENCH = Path(__file__).resolve().parent
REPO = BENCH.parent
INSTANCES = BENCH / "instances"
PER_CALL = 5  # solves in one call of a run script
REPS = ("warmup", "rep1", "rep2", "rep3")
MAIN_HOURS = 8.0  # the timed comparison stops here until the hub says go on
SHORT = 0.005  # seconds: a row this quick says nothing on a build's speed
PATCH_BAND = 0.02  # how far the timer patch may move a mean time

Cell = tuple[str, str]  # family and ng
Solve = tuple[Path, str]  # instance file and ng
T = TypeVar("T")


class JobError(Exception):
    """The job cannot go on: the message says why."""


@dataclass(frozen=True)
class Arm:
    """One solver configuration, with a CSV of its own."""

    name: str
    solver: str  # bgspprc or pathwyse
    build: str  # its directory under DIR/builds
    args: tuple[str, ...]
    pinned: bool = True
    first_resource: str = "time"  # on rcspp


def bgspprc(name: str, *args: str, build: str = "bench", pinned: bool = True) -> Arm:
    return Arm(name, "bgspprc", build, ("--mode", "para_bidir_vec", *args), pinned)


def pathwyse(algo: str, build: str = "patched", name: str = "") -> Arm:
    args = ("--algo", algo, "--parallel", "1", "--skip-build")
    return Arm(name or algo, "pathwyse", f"pathwyse-{build}", args)


PAR = bgspprc("par", pinned=False)
T2 = bgspprc("t2", "--threads", "2")
THETA = bgspprc("theta", "--threads", "2", "--theta", "1e-3")
PW = (pathwyse("PWDefault"), pathwyse("PWBucket"))
FOUR = ((PAR,), (T2,), (PW[0],), (PW[1],))
CAPACITY = tuple((replace(arm, first_resource="capacity"),) for arm in (T2, *PW))
# Each solver's builds are a group, so that their order shifts within it.
BUILDS = (
    (bgspprc("bg-bench", "--threads", "2"), bgspprc("bg-plain", "--threads", "2", build="plain")),
    *(
        tuple(pathwyse(a, b, f"{a}-{b}") for b in ("patched", "flags", "released"))
        for a in ("PWDefault", "PWBucket")
    ),
)
PATCH = tuple(
    tuple(pathwyse(a, b, f"{a}-{b}") for b in ("patched", "flags"))
    for a in ("PWDefault", "PWBucket")
)


@dataclass(frozen=True)
class Job:
    name: str
    experiment: str  # its CSVs' directory under DIR, shared by its parts
    arms: tuple[tuple[Arm, ...], ...]  # in groups, see `order`
    solves: tuple[Solve, ...]
    timeout: int = int(TIMEOUT)
    repeated: bool = True


def files(family: str, ng: str) -> list[Path]:
    """A family's instance files for an ng; rcspp has a directory per ng."""
    path, pattern = {
        "spprclib": (INSTANCES / "spprclib", "*.sppcc"),
        "roberti": (INSTANCES / "roberti", "*.vrp"),
        "rcspp": (INSTANCES / "rcspp" / f"ng{ng}", "*.graph"),
    }[family]
    found = sorted(path.glob(pattern))
    if not found:
        raise JobError(f"no instances in {path}: run benchmarks/fetch_instances.sh")
    return found


def named(family: str, ng: str, names: str) -> list[Solve]:
    by_name = {f.stem: f for f in files(family, ng)}
    return [(by_name[n], ng) for n in names.split()]


def every(*cells: Cell) -> list[Solve]:
    return [(f, ng) for family, ng in cells for f in files(family, ng)]


def published_times() -> dict[tuple[str, str, str], float]:
    """What a solve took every published arm together, warm-up and repetitions,
    by (instance, set, ng), as far as the committed CSVs know."""
    total: dict[tuple[str, str, str], float] = defaultdict(float)
    for path in (PW11_DIR / "bgspprc.csv", PW11_DIR / "pathwyse.csv", BENCH / "bgspprc.csv"):
        with open(path) as f:
            for r in csv.DictReader(f):
                if path.parent == PW11_DIR or (
                    r["set"].startswith("ng") and r["mode"] == "para_bidir_vec"
                ):
                    time_s = float(r["time_s"]) * len(REPS) if r["cost"] else TIMEOUT
                    total[(r["instance"], r["set"], r["ng"])] += time_s
    return total


def spread(solves: list[Solve], parts: int) -> list[tuple[Solve, ...]]:
    """Solves dealt to so many jobs of about equal published time, the longest
    first, each to the shortest job. Within a job they keep their order."""
    times = published_times()

    def weight(s: Solve) -> float:
        return times.get((s[0].stem, s[0].parent.name, s[1]), 0.0)

    jobs: list[list[Solve]] = [[] for _ in range(parts)]
    for s in sorted(solves, key=lambda s: (-weight(s), solves.index(s))):
        min(jobs, key=lambda j: (sum(map(weight, j)), len(j))).append(s)
    return [tuple(sorted(j, key=solves.index)) for j in jobs]


# The build comparison's rows, fixed before any timing (#254, the size plan's
# section 5): per family and ng, 8 evenly spaced ranks by published time.
BUILD_ROWS = {
    ("spprclib", "8"): "P-n55-k15-88 P-n50-k7-92 B-n50-k8-40 P-n55-k7-116 A-n69-k9-42"
    " E-n76-k10-72 P-n76-k5-16 M-n200-k17-12",
    ("spprclib", "24"): "P-n55-k15-88 B-n57-k7-20 E-n76-k14-102 A-n63-k10-44 B-n50-k8-40"
    " B-n67-k10-26 B-n68-k9-65 E-n76-k7-44",
    ("roberti", "8"): "E-n76-k14_b E-n76-k10_b E-n76-k8_a P-n76-k4_b E-n101-k8_a M-n151-k12_a"
    " M-n200-k16_a F-n135-k7_a",
    ("roberti", "24"): "E-n76-k14_a P-n70-k10_b E-n76-k10_b E-n76-k8_b E-n76-k8_a E-n101-k8_b"
    " F-n45-k4_a E-n101-k8_a",
    ("rcspp", "8"): "R101 RC102 R103 RC104 RC201 RC202 R203 R208",
    ("rcspp", "24"): "R101 RC106 R106 C201 C205 RC205 R209 R211",
}
# The rows to run with capacity first too, fixed before any timing (#290's
# decision): the first and the fourth instance of each Solomon class.
CAPACITY_ROWS = {
    ("rcspp", ng): "C101 C104 C201 C204 R101 R104 R201 R204 RC101 RC104 RC201 RC204"
    for ng in ("8", "24")
}
SMOKE_ROWS = {
    ("spprclib", "8"): "P-n55-k15-88 B-n50-k8-40",
    ("spprclib", "24"): "P-n55-k15-88",
    ("roberti", "8"): "E-n76-k14_b P-n76-k4_b",
    ("rcspp", "8"): "R101 R202 C201 RC201 RC202",
    ("rcspp", "24"): "R101",
}
MAIN_PARTS = {
    ("spprclib", "8"): 1,
    ("spprclib", "24"): 2,
    ("roberti", "8"): 1,
    ("roberti", "24"): 3,
    ("rcspp", "8"): 1,
    ("rcspp", "24"): 3,
}


def rows_of(table: dict[Cell, str]) -> list[Solve]:
    return [s for (family, ng), names in table.items() for s in named(family, ng, names)]


def all_jobs() -> list[Job]:
    """The jobs that solve, in the order to run them."""
    jobs = [Job("patch", "patch", PATCH, tuple(every(*MAIN_PARTS)), 10, repeated=False)]
    for i, part in enumerate(spread(rows_of(BUILD_ROWS), 2), 1):
        jobs.append(Job(f"builds-{i}", "builds", BUILDS, part))
    for (family, ng), parts in MAIN_PARTS.items():
        for i, part in enumerate(spread(every((family, ng)), parts), 1):
            name = f"{family}-ng{ng}" + (f"-{i}" if parts > 1 else "")
            jobs.append(Job(name, "main", FOUR, part))
    at_4 = tuple((f, "4") for f in files("rcspp", "24"))
    return [
        *jobs,
        Job("rcspp-ng16", "pull", ((PAR,),), tuple(every(("rcspp", "16")))),
        Job("rcspp-capacity", "capacity", CAPACITY, tuple(rows_of(CAPACITY_ROWS))),
        Job(
            "rcspp-theta",
            "theta",
            ((THETA,),),
            tuple(every(("rcspp", "8"), ("rcspp", "24"))),
            repeated=False,
        ),
        Job("rcspp-ng4", "ng4", ((THETA,), (PW[0],), (PW[1],)), at_4, 20, repeated=False),
        Job("smoke", "smoke", FOUR, tuple(rows_of(SMOKE_ROWS)), 60),
    ]


def order(groups: tuple[tuple[Arm, ...], ...], rep: int) -> list[Arm]:
    """The arms in repetition `rep`'s order: the groups shifted by one per
    repetition, and the arms in each group too."""

    def shifted(items: tuple[T, ...]) -> tuple[T, ...]:
        k = rep % len(items)
        return items[k:] + items[:k]

    return [arm for group in shifted(groups) for arm in shifted(group)]


def calls(solves: Iterable[Solve]) -> list[list[Solve]]:
    """Solves in groups of at most `PER_CALL` of one ng, a script's `--ng`."""
    by_ng: dict[str, list[Solve]] = defaultdict(list)
    for s in solves:
        by_ng[s[1]].append(s)
    return [g[i : i + PER_CALL] for g in by_ng.values() for i in range(0, len(g), PER_CALL)]


def statuses(path: Path) -> dict[Solve, str]:
    """The status of each solve in a run script's CSV, by file name without
    its directory's parents (`SET/NAME`) and ng; none without the CSV."""
    if not path.exists():
        return {}
    _, rows = read_runs(path)
    return {(Path(r["set"], r["instance"]), r["ng"]): r["status"] for r in rows.values()}


def row_key(s: Solve) -> Solve:
    return Path(s[0].parent.name, s[0].stem), s[1]


class Run:
    """An experiment directory, the machine's settings, and the clock."""

    def __init__(self, args: argparse.Namespace) -> None:
        self.out: Path = args.out.resolve()
        self.cpus: str = args.cpus
        self.memory: str = args.memory
        self.max_busy: float = args.max_busy
        self.deadline = time.monotonic() + 60 * args.minutes

    def csv(self, experiment: str, rep: str, arm: Arm) -> Path:
        return self.out / experiment / rep / f"{arm.name}.csv"

    def left(self, job: Job, rep: str, arm: Arm, solves: Iterable[Solve]) -> list[Solve]:
        """The solves without a result yet. After the warm-up, those it did
        not finish are not due."""
        done = statuses(self.csv(job.experiment, rep, arm))
        solves = [s for s in solves if script_failure(done.get(row_key(s), "none"))]
        if rep == REPS[0]:
            return solves
        warm = statuses(self.csv(job.experiment, REPS[0], arm))
        return [s for s in solves if warm.get(row_key(s), "OK") == "OK"]

    def reps(self, job: Job) -> tuple[str, ...]:
        return REPS if job.repeated else REPS[:1]

    def solves_left(self, job: Job) -> int:
        arms = order(job.arms, 0)
        return sum(len(self.left(job, r, a, job.solves)) for r in self.reps(job) for a in arms)

    def solver(self, build: str) -> Path:
        return self.out / "builds" / build / "bgspprc-solve"

    def command(self, arm: Arm, csv_path: Path, ng: str, timeout: int) -> list[str]:
        """The run script's command line, without the instances; `--ng` only
        with an ng, as a file with ng sets of its own takes none."""
        env = {
            "SOLVE": self.solver(arm.build if arm.solver == "bgspprc" else "bench"),
            "RUN_PREFIX": f"taskset -c {self.cpus}" if arm.pinned else "",
            "BGSPPRC_CSV": csv_path,
            "PATHWYSE_CSV": csv_path,
            "PATHWYSE_DIR": self.out / "builds" / arm.build,
            # A converted file has one order.
            "PATHWYSE_CONVERTED_DIR": self.out / f"converted-{arm.first_resource}",
        }
        script = "run_benchmarks.sh" if arm.solver == "bgspprc" else "run_pathwyse.sh"
        return [
            *self.limits(),
            "env",
            *(f"{k}={v}" for k, v in env.items()),
            str(BENCH / script),
            *arm.args,
            "--first-resource",
            arm.first_resource,
            *(("--ng", ng) if ng else ()),
            "--timeout",
            str(timeout),
        ]

    def limits(self) -> list[str]:
        """A scope of its own per call: the kernel kills the solver in it that
        passes the limit, and nothing else."""
        if self.memory == "none":
            return []
        limits = (f"MemoryMax={self.memory}", "MemorySwapMax=0", "OOMPolicy=continue")
        scope = ["systemd-run", "--user", "--scope", "--quiet"]
        return [*scope, *(a for limit in limits for a in ("-p", limit)), "--"]

    def call(self, job: str, command: list[str]) -> None:
        """Run a command, its output in DIR/log/JOB.log; its failure is the
        job's."""
        log = self.out / "log" / f"{job}.log"
        log.parent.mkdir(parents=True, exist_ok=True)
        with open(log, "a") as f:
            f.write(f"$ {' '.join(command)}\n")
            f.flush()
            rc = subprocess.run(command, stdout=f, stderr=subprocess.STDOUT, check=False).returncode
        if rc != 0:
            raise JobError(f"a call exited with {rc}: see {log}")

    def solve(self, job: Job) -> bool:
        """Run what is left of a job until the time guard: whether it is
        complete."""
        for i, rep in enumerate(self.reps(job)):
            for group in calls(job.solves):
                for arm in order(job.arms, i):
                    due = self.left(job, rep, arm, group)
                    if not due:
                        continue
                    if time.monotonic() >= self.deadline:
                        return False
                    ng = due[0][1]
                    where = f"{rep} {arm.name}" + (f" ng{ng}" if ng else "")
                    print(f"{where}: {' '.join(map(self.name, due))}", flush=True)
                    path = self.csv(job.experiment, rep, arm)
                    self.run_call(job, arm, path, due)
                    if failed := self.left(job, rep, arm, due):
                        done = statuses(path)
                        what = ", ".join(
                            f"{self.name(s)} {done.get(row_key(s), 'no row')}" for s in failed
                        )
                        raise JobError(f"{where} has no result: {what}")
        return True

    def run_call(self, job: Job, arm: Arm, path: Path, due: list[Solve]) -> None:
        """One call of a run script: the solves `due`, of one ng, into `path`."""
        command = self.command(arm, path, due[0][1], job.timeout)
        self.call(job.name, [*command, *(str(s[0]) for s in due)])

    def name(self, solve: Solve) -> str:
        """How a job's output names a solve."""
        return solve[0].stem


# ── The machine ──


def cpu_times() -> tuple[int, int]:
    """Idle and total ticks of all CPUs since boot."""
    with open("/proc/stat") as f:
        ticks = [int(t) for t in f.readline().split()[1:9]]
    return ticks[3] + ticks[4], sum(ticks)


def wait_for_idle(max_busy: float, seconds: float = 5.0, tries: int = 12) -> None:
    """Refuse a busy machine. Not by its load average, which still shows the
    job before."""
    busy = 1.0
    for _ in range(tries):
        idle, total = cpu_times()
        time.sleep(seconds)
        idle2, total2 = cpu_times()
        busy = 1 - (idle2 - idle) / max(1, total2 - total)
        if busy <= max_busy:
            return
    raise JobError(f"the machine is {busy:.0%} busy (--max-busy {max_busy:.0%})")


def cpu_list(text: str) -> set[int]:
    """A kernel CPU list, as 0-3,8."""
    cpus: set[int] = set()
    for part in text.strip().split(","):
        first, _, last = part.partition("-")
        cpus.update(range(int(first), int(last or first) + 1))
    return cpus


def check_pinning(cpus: str, topology: str = "/sys/devices/system/cpu/cpu{}/topology") -> None:
    """Refuse anything but two CPUs on two cores."""
    chosen = cpu_list(cpus)
    if len(chosen) != 2:
        raise JobError(f"--cpus {cpus}: the two-thread arms take two CPUs")
    first, second = sorted(chosen)
    siblings = Path(topology.format(first), "thread_siblings_list").read_text()
    if second in cpu_list(siblings):
        raise JobError(f"--cpus {cpus}: one core (its CPUs are {siblings.strip()})")


def head() -> str:
    """The commit checked out, `-dirty` after it with tracked changes."""
    command = ["git", "-C", str(REPO), "describe", "--always", "--abbrev=40", "--dirty"]
    command += ["--exclude", "*"]
    return subprocess.run(command, capture_output=True, text=True, check=True).stdout.strip()


# ── Builds and checks ──


def build(run: Run) -> None:
    """Every build, from the commit checked out, which is recorded: the other
    jobs refuse to run at another."""
    commit = head()
    if commit.endswith("-dirty"):
        raise JobError("the checkout has uncommitted changes: the builds would be of no commit")
    for name, option in (("bench", "ON"), ("plain", "OFF")):
        where = str(run.solver(name).parent)
        flag = f"-DBGSPPRC_BENCHMARK_BUILD={option}"
        export = "-DCMAKE_EXPORT_COMPILE_COMMANDS=ON"
        run.call("build", ["cmake", "-S", str(REPO), "-B", where, flag, export])
        run.call("build", ["cmake", "--build", where, "--target", "bgspprc-solve", "-j4"])
    small = named("spprclib", "8", "P-n55-k15-88")[0]
    for name in ("patched", "flags", "released"):
        # The script builds before it solves: --build in place of --skip-build.
        arm = pathwyse("PWBucket", name)
        arm = replace(arm, args=("--build", name))
        path = run.out / "builds" / f"{name}.csv"
        run.call("build", [*run.command(arm, path, small[1], 120), str(small[0])])
    (run.out / "commit.txt").write_text(commit + "\n")


def check_commit(run: Run) -> None:
    built = run.out / "commit.txt"
    if not built.exists():
        raise JobError("nothing is built: run the job `build` first")
    if (want := built.read_text().strip()) != (now := head()):
        raise JobError(f"the builds are of {want}, the checkout is at {now}")


def digests(root: Path) -> dict[str, str]:
    """The SHA-256 of every instance file under root, and of rcspp-dataset's
    optima tables and optimal paths that come with them."""
    patterns = (
        *("spprclib/*.sppcc", "roberti/*.vrp", "rcspp/ng*/*.graph"),
        *("spprclib/optimal*.csv", "roberti/optimal*.csv", "rcspp/ng*/optimal*.csv"),
        *("spprclib/solutions/*.sol", "roberti/solutions/*.sol", "rcspp/ng*/solutions/*.sol"),
    )
    return {
        str(f.relative_to(root)): hashlib.sha256(f.read_bytes()).hexdigest()
        for pattern in patterns
        for f in root.glob(pattern)
    }


def check_instances(run: Run) -> str:
    with tempfile.TemporaryDirectory(dir=run.out) as tmp:
        fetch = ["env", f"INSTANCES_DIR={tmp}", str(BENCH / "fetch_instances.sh")]
        run.call("checks", fetch)
        fresh, ours = digests(Path(tmp)), digests(INSTANCES)
    if bad := sorted(k for k in fresh.keys() | ours.keys() if fresh.get(k) != ours.get(k)):
        raise JobError(f"{len(bad)} files are not the fetched ones: {', '.join(bad[:5])}")
    (run.out / "instances.sha256").write_text(
        "".join(f"{d}  {name}\n" for name, d in sorted(ours.items()))
    )
    return f"{len(ours)} files as fetched now"


CHECK_ROWS = {
    ("spprclib", "8"): "P-n55-k15-88 B-n50-k8-40",
    ("spprclib", "24"): "A-n63-k10-44",
    ("roberti", "8"): "E-n76-k14_b P-n76-k4_b",
    ("roberti", "24"): "E-n76-k14_a",
}


def check_rows(run: Run) -> str:
    """Every arm on a few rows: each column filled, the reference costs."""
    job = Job("checks", "checks", (*FOUR, *BUILDS), tuple(rows_of(CHECK_ROWS)), repeated=False)
    if not run.solve(job):
        raise JobError("out of time")
    n = 0
    for arm in order(job.arms, 0):
        for r in read_runs(run.csv("checks", REPS[0], arm))[1].values():
            where = f"{arm.name} {r['instance']} ng{r['ng']}"
            # No row here is of a .graph file, and only the patch times the setup.
            not_due = {"first_resource"}
            if arm.build in ("pathwyse-flags", "pathwyse-released"):
                not_due.add("setup_solve_s")
            empty = [c for c, v in r.items() if not v and c not in not_due]
            if empty:
                raise JobError(f"{where}: nothing in {', '.join(empty)} ({r['status']})")
            with open(INSTANCES / r["set"] / f"optimal-ng{r['ng']}.csv") as f:
                # rcspp-dataset's tables open with `#` comment lines.
                rows = csv.DictReader(line for line in f if not line.startswith("#"))
                optimal = {o["instance"]: o["optimal"] for o in rows}.get(r["instance"])
            if optimal is None:
                raise JobError(f"{where}: no reference cost in {f.name}")
            if not matches_reference(r, float(optimal)):
                raise JobError(f"{where}: cost {r['cost']}, the reference is {optimal}")
            n += 1
    return f"{n} solves with every column and the reference cost"


def matches_reference(row: Row, optimal: float) -> bool:
    """Whether a row's cost is the reference one. A reference is the cheapest
    path's cost whatever its sign (rcspp-dataset#6), and bgspprc at its default
    theta returns only paths below 0: its row of no path (`paths` 0, cost 0)
    matches a reference of 0 or more."""
    if row.get("paths") == "0" and optimal >= -COST_TOLERANCE:
        return True
    return abs(float(row["cost"]) - optimal) <= COST_TOLERANCE


def check_records(run: Run) -> str:
    """The builds' records, as the scripts wrote them beside `check_rows`' CSVs."""
    for arm in order((*FOUR, *BUILDS), 0):
        record = run.csv("checks", REPS[0], arm).with_suffix(".build.txt")
        last = record.read_text().splitlines()[-1]
        benchmark = arm.build in ("bench", "pathwyse-patched", "pathwyse-flags")
        if (
            not last.startswith("benchmark flags: ")
            or (last == "benchmark flags: yes") != benchmark
        ):
            raise JobError(f"{record}: {last}")
    return "the benchmark builds have the flags, the plain ones do not"


def check_memory() -> str:
    """The peak memory measured, against a process that touches 256 MiB."""
    mib = 256
    with tempfile.TemporaryDirectory() as tmp:
        line = Path(tmp) / "measured"
        touch = [sys.executable, "-c", f"b = b'x' * ({mib} << 20)"]
        subprocess.run([sys.executable, str(BENCH / "measure.py"), str(line), *touch], check=True)
        fields = line.read_text().split()
    if len(fields) != 2:
        raise JobError("no peak memory measured: is GNU time installed as /usr/bin/time?")
    peak = int(fields[1]) / 1024
    if not mib <= peak <= mib + 32:
        raise JobError(f"a process that touches {mib} MiB is measured at {peak:.0f} MiB")
    return f"{mib} MiB touched, {peak:.0f} MiB measured"


def thread_ticks(binary: Path) -> dict[str, int]:
    """CPU ticks of each thread of the processes that run `binary`."""
    ticks: dict[str, int] = {}
    for exe in Path("/proc").glob("[0-9]*/exe"):
        try:
            if exe.resolve() != binary:
                continue
            for stat in (exe.parent / "task").glob("*/stat"):
                # After the name, which may hold spaces: state is field 3,
                # utime 14 and stime 15.
                fields = stat.read_text().rpartition(")")[2].split()
                ticks[stat.parent.name] = int(fields[11]) + int(fields[12])
        except OSError:  # another user's, or gone meanwhile
            continue
    return ticks


def watch_threads(binary: Path, seen: dict[str, int], stop: threading.Event) -> None:
    """Keep each thread's last ticks in `seen` until `stop`."""
    while not stop.wait(0.02):
        seen.update(thread_ticks(binary))


def check_threads(run: Run) -> str:
    """Each two-thread arm has two threads that work, as in #206: PathWyse has
    a third, which waits."""
    solve = named("spprclib", "24", "E-n76-k7-44")[0]
    said = []
    for arm in (T2, *PW):
        binary = run.solver(arm.build)
        if arm.solver == "pathwyse":
            binary = run.out / "builds" / arm.build / "bin" / "pathwyse"
        seen: dict[str, int] = {}
        stop = threading.Event()

        watcher = threading.Thread(target=watch_threads, args=(binary.resolve(), seen, stop))
        watcher.start()
        try:
            path = run.csv("checks", "threads", arm)
            run.call("checks", [*run.command(arm, path, solve[1], 120), str(solve[0])])
        finally:
            stop.set()
            watcher.join()
        total = sum(seen.values())
        working = [t for t in seen.values() if t > 0.05 * total]
        if len(working) != 2:
            raise JobError(f"{arm.name}: {len(working)} threads work, of ticks {seen}")
        said.append(f"{arm.name} {min(working) / total:.0%} + {max(working) / total:.0%}")
    return "two threads work: " + ", ".join(said)


def checks(run: Run) -> None:
    print(f"instances: {check_instances(run)}", flush=True)
    print(f"rows: {check_rows(run)}", flush=True)
    print(f"builds: {check_records(run)}", flush=True)
    print(f"memory: {check_memory()}", flush=True)
    print(f"threads: {check_threads(run)}", flush=True)
    (run.out / "checks.txt").write_text(head() + "\n")


# ── Results ──


def merged(
    run: Run, arms: Iterable[Arm], experiment: str, *, apart: bool = False
) -> dict[str, list[Row]]:
    """Each arm's rows, the repetitions merged, and all of a solver's in
    DIR/results/EXPERIMENT/SOLVER.csv, or with `apart` each arm's in ARM.csv:
    the builds of a solver have the same keys."""
    rows: dict[str, list[Row]] = {}
    by_file: dict[str, tuple[list[str], list[Row]]] = {}
    for arm in arms:
        paths = [run.csv(experiment, rep, arm) for rep in REPS]
        # No row of the arm was due again: the warm-up stands for all.
        for p in paths[1:]:
            if not p.exists() and paths[0].exists():
                write_rows(p, read_runs(paths[0])[0], [])
        columns, rows[arm.name] = merge(paths[0], paths[1:])
        name = arm.name if apart else arm.solver
        by_file.setdefault(name, (columns, []))[1].extend(rows[arm.name])
    for name, (columns, file_rows) in by_file.items():
        write_rows(run.out / "results" / experiment / f"{name}.csv", columns, file_rows)
    return rows


def ratio_lines(name: str, base: list[Row], other: list[Row]) -> list[str]:
    """Table rows on how much longer `other` takes than `base`, over the rows
    both solve and `base` needs 5 ms for: all of them, and per family and ng."""
    others = {(r["instance"], r["set"], r["ng"]): r for r in other}
    ratios: dict[str, list[float]] = defaultdict(list)
    solved: dict[str, int] = defaultdict(int)
    for b in base:
        o = others[(b["instance"], b["set"], b["ng"])]
        for cell in ("all", f"{b['set']} ng{b['ng']}"):
            if b["cost"] and o["cost"]:
                solved[cell] += 1
                if float(b["time_s"]) >= SHORT:
                    ratios[cell].append(float(o["time_s"]) / float(b["time_s"]))
    return [
        f"| {name} | {cell} | {solved[cell]} | {len(rs)} | {shifted_geomean(rs, 0.0):.3f} |"
        f" {min(rs):.2f}-{max(rs):.2f} |"
        for cell, rs in ratios.items()
    ]


def builds_report(rows: dict[str, list[Row]]) -> tuple[str, bool]:
    """The build comparison's table, and whether the timer patch passes."""
    lines = [
        "| time of / over | rows | both solve | in mean | mean ratio | range |",
        "|----------------|------|-----------:|--------:|-----------:|-------|",
    ]
    lines += ratio_lines("bgspprc plain / bench", rows["bg-bench"], rows["bg-plain"])
    ok = True
    for algo in ("PWDefault", "PWBucket"):
        patched, flags, released = (rows[f"{algo}-{b}"] for b in ("patched", "flags", "released"))
        patch = ratio_lines(f"{algo} patched / flags", flags, patched)
        ok = ok and bool(patch) and abs(float(patch[0].split("|")[5]) - 1) <= PATCH_BAND
        lines += patch
        lines += ratio_lines(f"{algo} released / flags", flags, released)
        lines += ratio_lines(f"{algo} released / patched", patched, released)
    return "\n".join(lines), ok


def cost_differences(rows: dict[str, list[Row]], base: str, other: str) -> tuple[int, list[str]]:
    """How many rows both arms solve, and those where the costs differ."""
    others = {(r["instance"], r["set"], r["ng"]): r["cost"] for r in rows[other]}
    n, bad = 0, []
    for b in rows[base]:
        cost = others.get((b["instance"], b["set"], b["ng"]), "")
        if b["cost"] and cost:
            n += 1
            if abs(float(b["cost"]) - float(cost)) > COST_TOLERANCE:
                bad.append(f"{b['instance']} {b['set']} ng{b['ng']}: {b['cost']} and {cost}")
    return n, bad


def capacity_report(main: dict[str, list[Row]], capacity: dict[str, list[Row]]) -> tuple[str, bool]:
    """Every row of `CAPACITY_ROWS` with time first, from the comparison, and
    with capacity first, per solver, each time as its tables have it; and
    whether the orders' costs are equal. A row not solved shows its status and
    counts as the timeout in a ratio."""
    lines = [
        "| files | instance | solver | time first (s) | capacity first (s) | capacity / time |",
        "|-------|----------|--------|---------------:|-------------------:|----------------:|",
    ]
    ok = True
    means, costs = [], []
    for name, capacity_rows in capacity.items():
        by_key = {(r["instance"], r["set"], r["ng"]): r for r in main[name]}
        pairs = [(by_key[(r["instance"], r["set"], r["ng"])], r) for r in capacity_rows]
        ratios = []
        for pair in pairs:
            if [first_resource(r) for r in pair] != ["time", "capacity"]:
                raise JobError(f"{name} {pair[0]['instance']}: not a row of each resource order")
            cells = [r.get("setup_solve_s") or r["time_s"] if r["cost"] else "" for r in pair]
            seconds = [float(c or TIMEOUT) for c in cells]
            ratios.append(seconds[1] / seconds[0])
            said = [c or r["status"] for c, r in zip(cells, pair, strict=True)]
            r = pair[0]
            lines.append(
                f"| {r['set']} | {r['instance']} | {name} | {said[0]} | {said[1]} |"
                f" {ratios[-1]:.2f} |"
            )
        means.append(f"| all | geometric mean | {name} | | | {shifted_geomean(ratios, 0.0):.2f} |")
        n, bad = cost_differences(
            {"time": main[name], "capacity": capacity_rows}, "time", "capacity"
        )
        costs.append(f"Costs: {name} equal in both orders on {n - len(bad)} of {n} rows both solve")
        costs += [f"  {b}" for b in bad]
        ok = ok and not bad
    return "\n".join([*lines, *means, "", *costs]), ok


def report(run: Run, jobs: list[Job]) -> bool:
    """Print every complete experiment's results: whether all is well."""
    ok = True
    by_experiment: dict[str, list[Job]] = defaultdict(list)
    for job in jobs:
        by_experiment[job.experiment].append(job)
    left = {e: sum(map(run.solves_left, js)) for e, js in by_experiment.items()}
    for e, n in left.items():
        if n:
            print(f"{e}: {n} solves left")

    def rows_once(experiment: str, arms: Iterable[Arm]) -> dict[str, list[Row]]:
        return {a.name: list(read_runs(run.csv(experiment, REPS[0], a))[1].values()) for a in arms}

    if not left["patch"]:
        rows = rows_once("patch", order(PATCH, 0))
        for algo in ("PWDefault", "PWBucket"):
            n, bad = cost_differences(rows, f"{algo}-flags", f"{algo}-patched")
            print(f"\nTimer patch, costs: {algo} equal on {n - len(bad)} of {n} rows")
            print("".join(f"  {b}\n" for b in bad), end="")
            ok = ok and not bad
    if not left["builds"]:
        rows = merged(run, order(BUILDS, 0), "builds", apart=True)
        table, passes = builds_report(rows)
        print(f"\nBuilds (PathWyse on its own time)\n\n{table}\n")
        print(f"Timer patch within {PATCH_BAND:.0%}: {'yes' if passes else 'NO'}")
        ok = ok and passes
    for experiment in ("main", "smoke"):
        if not left[experiment]:
            merged(run, order(FOUR, 0), experiment)
            where = run.out / "results" / experiment
            print(f"\n{experiment}\n", flush=True)
            tables = [sys.executable, str(BENCH / "compute_means.py"), "pathwyse11"]
            tables += ["--shift", "0.01", "--bg11", str(where / "bgspprc.csv")]
            subprocess.run([*tables, "--pw11", str(where / "pathwyse.csv")], check=True)
    if not (left["main"] or left["capacity"]):
        table, costs_ok = capacity_report(
            merged(run, order(FOUR, 0), "main"), merged(run, order(CAPACITY, 0), "capacity")
        )
        print(f"\nCapacity first on rcspp, not part of the tables above\n\n{table}")
        ok = ok and costs_ok
    if not left["pull"]:
        merged(run, (PAR,), "pull")
        print(f"\npull: {run.out / 'results' / 'pull' / 'bgspprc.csv'}")
    if not (left["main"] or left["theta"] or left["ng4"]):
        table, costs_ok = rcspp_costs_table(
            [run.csv(e, REPS[0], THETA) for e in ("theta", "ng4")],
            [
                run.out / "results" / "main" / "pathwyse.csv",
                *(run.csv("ng4", REPS[0], a) for a in PW),
            ],
        )
        print(f"\nCosts on rcspp\n\n{table}")
        ok = ok and costs_ok
    return ok


# ── The command line ──


def hours(run: Run, names: set[str]) -> float:
    """What the jobs named have taken so far."""
    log = run.out / "hours.csv"
    if not log.exists():
        return 0.0
    with open(log) as f:
        return sum(float(r["hours"]) for r in csv.DictReader(f) if r["job"] in names)


def log_hours(run: Run, name: str, start: float) -> None:
    log = run.out / "hours.csv"
    new = not log.exists()
    stamp = datetime.now(timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ")
    with open(log, "a") as f:
        if new:
            f.write("job,ended,hours\n")
        f.write(f"{name},{stamp},{(time.monotonic() - start) / 3600:.3f}\n")


def status(run: Run, jobs: list[Job]) -> None:
    built = (run.out / "commit.txt").exists()
    checked = (run.out / "checks.txt").exists()
    print(f"{'build':<16} {'done' if built else 'not done'}")
    print(f"{'checks':<16} {'done' if checked else 'not done'}")
    for job in jobs:
        n = run.solves_left(job)
        taken = hours(run, {job.name})
        print(f"{job.name:<16} {f'{n} solves left' if n else 'done':<18} {taken:.2f} h")


def run_job(run: Run, name: str, jobs: list[Job], over: bool) -> int:
    """A job by name: 0 when it is complete, 3 when some is left."""
    main_jobs = {j.name for j in jobs if j.experiment == "main"}
    if name in main_jobs and not over:
        if (taken := hours(run, main_jobs)) >= MAIN_HOURS:
            raise JobError(
                f"the comparison has taken {taken:.1f} h, its stop is at {MAIN_HOURS:.0f} h:"
                " ask first, then give --over-8h"
            )
        # A job under way stops there too, as at its time guard.
        run.deadline = min(run.deadline, time.monotonic() + 3600 * (MAIN_HOURS - taken))
    check_pinning(run.cpus)
    actions: dict[str, Callable[[Run], None]] = {"build": build, "checks": checks}
    if name != "build":
        check_commit(run)
        wait_for_idle(run.max_busy)
    start = time.monotonic()
    try:
        if action := actions.get(name):
            action(run)
            return 0
        job = next(j for j in jobs if j.name == name)
        complete = run.solve(job)
    finally:
        log_hours(run, name, start)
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
        "--memory", default="64G", help="limit per call, or `none` without systemd (default: 64G)"
    )
    ap.add_argument(
        "--max-busy", type=float, default=0.05, help="CPU share in use at the start (default: 0.05)"
    )
    ap.add_argument("--over-8h", action="store_true", help="go on past the comparison's 8 h stop")
    args = ap.parse_args(argv)
    run = Run(args)
    run.out.mkdir(parents=True, exist_ok=True)
    try:
        jobs = all_jobs()
        if args.job == "status":
            status(run, jobs)
            return 0
        if args.job == "report":
            return 0 if report(run, jobs) else 1
        names = ["build", "checks", *(j.name for j in jobs)]
        if args.job not in names:
            ap.error(f"no job {args.job}: one of {', '.join(names)}")
        return run_job(run, args.job, jobs, args.over_8h)
    except (JobError, MergeError) as e:
        print(f"error: {e}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    sys.exit(main())
