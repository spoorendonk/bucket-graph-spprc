#!/usr/bin/env python3
"""Run the timed comparison on VRPSolver's pricing problems, job by job (#278).

Usage:
    python3 benchmarks/run_pricing_comparison.py --data PKG --out DIR status
    python3 benchmarks/run_pricing_comparison.py --data PKG --out DIR JOB
    python3 benchmarks/run_pricing_comparison.py --data PKG --out DIR report

PKG is the package of pricing files as shared, outside every repository: its
`instances/*.json` and `tools/check_routes.py`. Nothing from it goes into the
repository: this script names a file in what it prints and logs only by its id
in DIR/files.json (`f017`), and holds no list of files, only rules.

The jobs, in the order to run them:

  build          the CLI with the benchmark flags and cut states of 1 to 5
                 words, in DIR/builds/bench; every other job refuses another
                 commit
  checks         the files' SHA-256 against --digests (`shasum -a 256`
                 output, made where the files came from), the manifest
                 DIR/files.json, one solve per arm with every column and the
                 reference cost, the build record, the memory measured, the
                 threads that work (`t1` one, `par` two or more), and `t1`,
                 `t1-grid` and `t1-sym-grid` on the 18 extremes (fewest and
                 most cuts of each memory type and call), as counts by status
  validate-arcs, validate-grid, validate-sym-grid
                 the CLI on every file, on every thread, at most 150 paths,
                 `last` files with --theta 1, 120 s each; every route through
                 the package's checker, the best at most the reference on
                 whole arcs and the reference on the file's grid
                 (--bucket-arcs --file-step), there also with --symmetric.
                 Results in DIR/validate/; any file that does not pass exits
                 1, and the blocks do not start. A call that never reached
                 the solver (systemd-run failed) is tried again, 5 times in
                 all, and then stops the job with nothing recorded: give the
                 same command again
  block-01 ... block-20
                 the timed comparison: `par` on every thread and `t1` on one
                 (--cpu), the same on the file's grid (`par-grid`,
                 `t1-grid`), and `t1-grid` with --symmetric, one direction
                 joined with its own mirror (`t1-sym-grid`), as VRPSolver's
                 reference times were taken; 150 paths, 120 s, a warm-up and
                 three repetitions, as in run_comparison.py

The blocks are the manifest, sorted by memory type, call, cut count, customers
and name, dealt over 20 blocks back and forth (0 to 19, 19 to 0, ...), so that
each has the same mix. A job starts no call once it is 45 min old (`--minutes`)
and exits 3 with some left: give the same command again. The blocks stop once
they have taken 15 h (DIR/hours.csv), and go on only with --over-15h; `status`
projects their total from the solves done.

`report` merges the repetitions of all 20 blocks into DIR/results/timed/ARM.csv
and checks `par` against `t1` on each grid, and the costs against the
reference. Where `t1-grid` and `t1-sym-grid` differ it only says so: when the
step does not divide the capacity they are different relaxations
(dev/formats.md).
"""

from __future__ import annotations

import argparse
import contextlib
import csv
import hashlib
import importlib.util
import io
import json
import re
import subprocess
import sys
import threading
import time
from collections import Counter
from dataclasses import asdict, dataclass
from pathlib import Path
from typing import Any

import run_comparison as rc
from merge_repetitions import COST_TOLERANCE, MergeError, read_runs

BLOCKS = 20
STOP_HOURS = 15.0  # the blocks stop here until the hub says go on
SECONDS = 120  # a solve's limit, timed or not
REFERENCE_TOLERANCE = 1e-5  # the validation's, against the reference
MAX_PATHS = "150"
DEFAULT_THETA = -1e-6  # the CLI's cutoff
GRID = ("--bucket-arcs", "--file-step")
SYM_GRID = ("--symmetric", *GRID)
# The CLI's version line, on stderr before it reads a file: without it a call
# did not reach the solver.
BANNER = re.compile(r"^bgspprc \S+ \(", re.MULTILINE)
LAUNCH_TRIES = 5
LAUNCH_WAIT = 5.0  # seconds between two tries


def pricing(name: str, *args: str, pinned: bool = True) -> rc.Arm:
    return rc.Arm(
        name,
        "bgspprc",
        "bench",
        ("--mode", "para_bidir_vec", "--max-paths", MAX_PATHS, *args),
        pinned,
    )


PAR = pricing("par", pinned=False)
T1 = pricing("t1", "--threads", "1")
PAR_GRID = pricing("par-grid", *GRID, pinned=False)
T1_GRID = pricing("t1-grid", "--threads", "1", *GRID)
T1_SYM_GRID = pricing("t1-sym-grid", "--threads", "1", *SYM_GRID)
ARMS = (PAR, T1, PAR_GRID, T1_GRID, T1_SYM_GRID)
GROUPS = tuple((arm,) for arm in ARMS)  # each its own, so that the order shifts by an arm
GRID_ARMS = (PAR_GRID, T1_GRID, T1_SYM_GRID)
EXTREME_ARMS = (T1, T1_GRID, T1_SYM_GRID)
VALIDATIONS = {"validate-arcs": (), "validate-grid": GRID, "validate-sym-grid": SYM_GRID}


# ── The files ──


@dataclass(frozen=True)
class Entry:
    """A file of the manifest."""

    id: str
    name: str
    memory: str  # the cuts' memory type, or none
    call: str  # the column generation call it was taken at: first, last, ...
    cuts: int
    customers: int
    reference: float | None  # the best reduced cost
    sha256: str


def file_names(data: Path) -> list[str]:
    return sorted(p.name for p in (data / "instances").glob("*.json"))


def scan(data: Path) -> list[Entry]:
    """The manifest of the files in PKG/instances, in the blocks' order."""
    found = []
    for name in file_names(data):
        raw = (data / "instances" / name).read_bytes()
        d = json.loads(raw)
        cuts = d["cuts"]
        found.append(
            (
                cuts[0]["memory_type"] if cuts else "none",
                d["origin"]["call"],
                len(cuts),
                int(d["num_customers"]),
                name,
                d["reference"]["best_reduced_cost"],
                hashlib.sha256(raw).hexdigest(),
            )
        )
    found.sort(key=lambda f: f[:5])
    return [
        Entry(f"f{i:03d}", n, m, c, k, u, r, h) for i, (m, c, k, u, n, r, h) in enumerate(found)
    ]


def manifest_path(run: rc.Run) -> Path:
    return run.out / "files.json"


def write_manifest(run: rc.Run, entries: list[Entry]) -> None:
    manifest_path(run).write_text(json.dumps([asdict(e) for e in entries], indent=1) + "\n")


def read_manifest(run: rc.Run, data: Path) -> list[Entry]:
    """The manifest the job `checks` wrote, checked against PKG's files."""
    path = manifest_path(run)
    if not path.exists():
        raise rc.JobError("no manifest: run the job `checks` first")
    entries = [Entry(**e) for e in json.loads(path.read_text())]
    listed, there = {e.name for e in entries}, set(file_names(data))
    changed = sum(
        hashlib.sha256((data / "instances" / e.name).read_bytes()).hexdigest() != e.sha256
        for e in entries
        if e.name in there
    )
    if listed != there or changed:
        raise rc.JobError(
            f"PKG/instances differs from the manifest: {len(there - listed)} files new,"
            f" {len(listed - there)} gone, {changed} changed"
        )
    return entries


def blocks(entries: list[Entry]) -> list[list[Entry]]:
    """The entries dealt over the blocks back and forth: 0 to 19, 19 to 0, ..."""
    dealt: list[list[Entry]] = [[] for _ in range(BLOCKS)]
    for i, e in enumerate(entries):
        lap, k = divmod(i, BLOCKS)
        dealt[k if lap % 2 == 0 else BLOCKS - 1 - k].append(e)
    return dealt


def extremes(entries: list[Entry]) -> list[Entry]:
    """The fewest and most cuts of each memory type and call, ties by
    customers and name: the manifest's order."""
    groups: dict[tuple[str, str], list[Entry]] = {}
    for e in entries:
        groups.setdefault((e.memory, e.call), []).append(e)
    return [e for g in groups.values() for e in dict.fromkeys((g[0], g[-1]))]


def expected_cost(e: Entry) -> float:
    """The cost the CLI prints at its default cutoff: none below 0 is 0.000."""
    if e.reference is None:
        raise rc.JobError(f"{e.id} has no reference cost")
    return min(e.reference, 0.0)


# ── The run ──


class PricingRun(rc.Run):
    """run_comparison's run, its output with ids for the files."""

    def __init__(self, args: argparse.Namespace) -> None:
        super().__init__(args)
        self.data: Path = args.data.resolve()
        self.checker_path: Path = (
            args.checker or self.data / "tools" / "check_routes.py"
        ).resolve()
        self.entries: list[Entry] = []
        self.ids: dict[str, str] = {}
        self.names: list[tuple[str, str]] = []

    def use(self, entries: list[Entry]) -> None:
        self.entries = entries
        self.ids = {e.name: e.id for e in entries}
        names: dict[str, str] = {}
        for e in entries:
            path = self.data / "instances" / e.name
            names |= {str(path): e.id, e.name: e.id, path.stem: e.id}
        self.names = sorted(names.items(), key=lambda kv: -len(kv[0]))

    def path(self, e: Entry) -> Path:
        return self.data / "instances" / e.name

    def solves(self, entries: list[Entry]) -> tuple[rc.Solve, ...]:
        return tuple((self.path(e), "") for e in entries)

    def redact(self, text: str) -> str:
        """The text with each file named by its id."""
        for name, id_ in self.names:
            text = text.replace(name, id_)
        # A file the manifest does not know yet, as in an error of the scan.
        return re.sub(r"instances/[^\s'\"]+", "instances/<file>", text)

    def name(self, solve: rc.Solve) -> str:
        return self.ids.get(solve[0].name, "?")

    def log(self, job: str, text: str) -> None:
        """Text into DIR/log/JOB.log, redacted."""
        log = self.out / "log" / f"{job}.log"
        log.parent.mkdir(parents=True, exist_ok=True)
        with open(log, "a") as f:
            f.write(self.redact(text))

    def capture(
        self, job: str, command: list[str], timeout: float | None = None
    ) -> tuple[int | None, str, str]:
        """Run a command, its output redacted into DIR/log/JOB.log: its exit
        code, None when it timed out, and its output."""
        log = self.out / "log" / f"{job}.log"
        log.parent.mkdir(parents=True, exist_ok=True)
        with open(log, "a") as f:
            f.write(self.redact(f"$ {' '.join(command)}") + "\n")
            f.flush()
            try:
                done = subprocess.run(command, capture_output=True, text=True, timeout=timeout)
            except subprocess.TimeoutExpired as e:
                out = e.stdout.decode() if isinstance(e.stdout, bytes) else e.stdout or ""
                err = e.stderr.decode() if isinstance(e.stderr, bytes) else e.stderr or ""
                f.write(self.redact(out + err) + f"(stopped at {timeout} s)\n")
                return None, out, err
            f.write(self.redact(done.stdout + done.stderr))
        return done.returncode, done.stdout, done.stderr

    def call(self, job: str, command: list[str]) -> None:
        code, _, _ = self.capture(job, command)
        if code != 0:
            raise rc.JobError(f"a call exited with {code}: see {self.out / 'log' / f'{job}.log'}")


def jobs(run: PricingRun) -> list[rc.Job]:
    return [
        rc.Job(f"block-{b + 1:02d}", "timed", GROUPS, run.solves(block), SECONDS)
        for b, block in enumerate(blocks(run.entries))
    ]


# ── Build and checks ──


def build(run: PricingRun) -> None:
    """The build, from the commit checked out, which is recorded."""
    commit = rc.head()
    if commit.endswith("-dirty"):
        raise rc.JobError("the checkout has uncommitted changes: the build would be of no commit")
    where = str(run.solver("bench").parent)
    run.call(
        "build",
        [
            "cmake",
            "-S",
            str(rc.REPO),
            "-B",
            where,
            "-DBGSPPRC_BENCHMARK_BUILD=ON",
            "-DBGSPPRC_R1C_WORDS=1;2;3;4;5",
            "-DBGSPPRC_BUILD_TESTS=OFF",
            "-DCMAKE_EXPORT_COMPILE_COMMANDS=ON",
        ],
    )
    run.call("build", ["cmake", "--build", where, "--target", "bgspprc-solve", "-j4"])
    (run.out / "commit.txt").write_text(commit + "\n")


def check_digests(run: PricingRun, digests: Path | None) -> str:
    if digests is None:
        raise rc.JobError("checks needs --digests, the files' SHA-256 where they came from")
    theirs: dict[str, str] = {}
    for line in digests.read_text().splitlines():
        if line.strip():
            digest, _, name = line.strip().partition(" ")
            theirs[Path(name.strip().lstrip("*")).name] = digest
    ours = {e.name: e.sha256 for e in run.entries}
    differ = sum(ours[n] != d for n, d in theirs.items() if n in ours)
    missing, extra = len(theirs.keys() - ours.keys()), len(ours.keys() - theirs.keys())
    if differ or missing or extra:
        raise rc.JobError(
            f"the files differ from --digests: {differ} differ, {missing} missing,"
            f" {extra} not listed"
        )
    return f"{len(ours)} files as listed"


def small_first(entries: list[Entry]) -> Entry:
    """The file of the first call with cuts and the fewest customers."""
    candidates = [e for e in entries if e.call == "first" and e.cuts]
    if not candidates:
        raise rc.JobError("no file of the first call has cuts")
    return min(candidates, key=lambda e: (e.customers, e.cuts, e.id))


def check_rows(run: PricingRun) -> str | None:
    """Every arm on one small file: each column filled, the reference cost;
    None when out of time."""
    e = small_first(run.entries)
    job = rc.Job("checks", "checks", GROUPS, run.solves([e]), SECONDS, repeated=False)
    if not run.solve(job):
        return None
    want = expected_cost(e)
    costs: dict[str, float] = {}
    for arm in ARMS:
        for r in read_runs(run.csv("checks", rc.REPS[0], arm))[1].values():
            # A pricing file has no order and its own ng sets.
            empty = [c for c, v in r.items() if not v and c not in ("first_resource", "ng")]
            if empty or r["status"] != "OK":
                raise rc.JobError(
                    f"{arm.name} {e.id}: nothing in {', '.join(empty)} ({r['status']})"
                )
            costs[arm.name] = cost = float(r["cost"])
            if arm in GRID_ARMS:
                bad = abs(cost - want) > COST_TOLERANCE
            else:
                bad = cost > want + COST_TOLERANCE
            if bad:
                raise rc.JobError(f"{arm.name} {e.id}: cost {cost}, the reference gives {want}")
    for a, b in (("par", "t1"), ("par-grid", "t1-grid")):
        if abs(costs[a] - costs[b]) > COST_TOLERANCE:
            raise rc.JobError(f"{e.id}: {a} costs {costs[a]}, {b} {costs[b]}")
    return f"{len(costs)} solves of {e.id} with every column and the reference cost"


def check_records(run: PricingRun) -> str:
    for arm in ARMS:
        record = run.csv("checks", rc.REPS[0], arm).with_suffix(".build.txt")
        last = record.read_text().splitlines()[-1]
        if last != "benchmark flags: yes":
            raise rc.JobError(f"{arm.name}'s build record: {last}")
    return "the build has the benchmark flags"


def check_threads(run: PricingRun) -> str:
    """`t1` has one thread that works, `par` two or more."""
    with_cuts = [e for e in run.entries if e.cuts] or run.entries
    e = sorted(with_cuts, key=lambda e: (e.customers, e.id))[len(with_cuts) // 2]
    said = []
    for arm in (T1, PAR):
        seen: dict[str, int] = {}
        stop = threading.Event()
        binary = run.solver("bench").resolve()
        watcher = threading.Thread(target=rc.watch_threads, args=(binary, seen, stop))
        watcher.start()
        try:
            path = run.csv("checks", "threads", arm)
            run.call("checks", [*run.command(arm, path, "", SECONDS), str(run.path(e))])
        finally:
            stop.set()
            watcher.join()
        total = sum(seen.values())
        working = [t for t in seen.values() if t > 0.05 * total]
        if len(working) != 1 if arm is T1 else len(working) < 2:
            raise rc.JobError(f"{arm.name} on {e.id}: {len(working)} threads work")
        said.append(f"{arm.name} {len(working)}")
    return f"threads that work on {e.id}: " + ", ".join(said)


def check_extremes(run: PricingRun) -> str | None:
    """The arms on one thread on the extremes, as counts by status; None when
    out of time."""
    picked = extremes(run.entries)
    groups = tuple((arm,) for arm in EXTREME_ARMS)
    job = rc.Job("checks", "extremes", groups, run.solves(picked), SECONDS, False)
    if not run.solve(job):
        return None
    said = []
    for arm in EXTREME_ARMS:
        rows = read_runs(run.csv("extremes", rc.REPS[0], arm))[1].values()
        counts = Counter(r["status"] for r in rows)
        said.append(f"{arm.name} " + ", ".join(f"{n} {s}" for s, n in sorted(counts.items())))
    return f"{len(picked)} files: " + "; ".join(said)


def checks(run: PricingRun, digests: Path | None) -> bool:
    """Job 1 with the build: whether it is complete."""
    (run.out / "checks.txt").unlink(missing_ok=True)
    run.use(scan(run.data))
    print(f"files: {check_digests(run, digests)}", flush=True)
    # What is done in DIR (validations, timed rows) is of these files only.
    if manifest_path(run).exists():
        old = {e["name"]: e["sha256"] for e in json.loads(manifest_path(run).read_text())}
        if old != {e.name: e.sha256 for e in run.entries}:
            raise rc.JobError("DIR has a manifest of other files: give a new --out")
    write_manifest(run, run.entries)
    if (rows := check_rows(run)) is None:
        return False
    print(f"rows: {rows}", flush=True)
    print(f"build: {check_records(run)}", flush=True)
    print(f"memory: {rc.check_memory()}", flush=True)
    print(f"threads: {check_threads(run)}", flush=True)
    if (said := check_extremes(run)) is None:
        return False
    print(f"extremes: {said}", flush=True)
    (run.out / "checks.txt").write_text(built(run) + "\n")
    return True


def built(run: rc.Run) -> str:
    """The commit of the build."""
    path = run.out / "commit.txt"
    return path.read_text().strip() if path.exists() else ""


def checked(run: rc.Run) -> bool:
    """Whether the checks are done on this build."""
    path = run.out / "checks.txt"
    return path.exists() and path.read_text().strip() == built(run)


# ── The validations ──


def load_checker(path: Path) -> Any:
    spec = importlib.util.spec_from_file_location("check_routes", path)
    if spec is None or spec.loader is None:
        raise rc.JobError("the checker cannot be loaded")
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def csv_row(stdout: str) -> dict[str, str] | None:
    lines = [line for line in stdout.splitlines() if line]
    for i, line in enumerate(lines[:-1]):
        if line.startswith("name,"):
            return next(csv.DictReader(lines[i : i + 2]))
    return None


def launch(
    run: PricingRun, e: Entry, name: str, command: list[str]
) -> tuple[float, tuple[int | None, str, str]]:
    """One file's call, tried again while it does not reach the solver: when
    the call that did started, and its result."""
    why = ""
    for i in range(LAUNCH_TRIES):
        if i:
            print(f"{e.id} launch failed, trying again in {LAUNCH_WAIT:.0f} s", flush=True)
            time.sleep(LAUNCH_WAIT)
        start = time.monotonic()
        code, stdout, stderr = run.capture(name, command, SECONDS)
        if BANNER.search(stderr):
            return start, (code, stdout, stderr)
        said = (stdout + stderr).strip().splitlines()
        why = f"timed out at {SECONDS} s" if code is None else f"exit code {code}"
        why += f": {said[-1]}" if said else ""
    raise rc.JobError(
        f"{e.id}: the launch of the solver failed {LAUNCH_TRIES} times, so nothing is"
        f" recorded for it (`{command[0]}`, {why})"
    )


def verdict(
    run: PricingRun, e: Entry, name: str, checker: Any, result: tuple[int | None, str, str]
) -> dict[str, Any]:
    """What one file's validation found: its verdict, and what it rests on."""
    grid = bool(VALIDATIONS[name])
    code, stdout, stderr = result
    text = stdout + stderr
    routes_file = run.out / "validate" / "routes" / f"{Path(e.name).stem}.routes.json"
    found: dict[str, Any] = {"verdict": "pass"}
    if code is None:
        return found | {"verdict": "timeout"}
    if code != 0:
        if "wider state" in text:
            return found | {"verdict": "refused"}
        return found | {"verdict": "FAIL reprice" if "reprice" in text else "FAIL error"}
    row = csv_row(stdout)
    if row is None or not routes_file.exists():
        return found | {"verdict": "FAIL error"}
    found["n_labels_created"] = int(row["n_labels_created"])
    capped = ": warning: the label cap" in text or "memory limit stopped" in text
    routes = json.loads(routes_file.read_text())
    # The checker's own output, warnings too, goes to the log redacted.
    said = io.StringIO()
    with contextlib.redirect_stdout(said), contextlib.redirect_stderr(said):
        instance = checker.load_instance(str(run.path(e)))
        results = [checker.evaluate(instance, r) for r in routes]
    if said.getvalue():
        run.log(name, said.getvalue())
    found["routes"] = len(routes)
    if bad := [m for ok, _, m in results if not ok]:
        return found | {"verdict": "FAIL infeasible", "why": bad[:3]}
    if not routes:
        # None below the cutoff: the CLI's default, or --theta 1.
        cutoff = 1.0 if e.call == "last" else DEFAULT_THETA
        if not capped and e.reference is not None and e.reference >= cutoff - REFERENCE_TOLERANCE:
            return found | {"reference": e.reference}
        return found | {"verdict": "capped" if capped else "FAIL no route"}
    best = min(c for _, c, _ in results)
    found |= {"best": best, "printed": float(row["cost"]), "reference": e.reference}
    if abs(best - float(row["cost"])) > COST_TOLERANCE:
        return found | {"verdict": "FAIL cost differs"}
    if capped:
        return found | {"verdict": "capped"}
    if e.reference is None:
        return found | {"verdict": "FAIL no reference"}
    if grid and abs(best - e.reference) > REFERENCE_TOLERANCE:
        return found | {"verdict": "FAIL not the reference"}
    if not grid and best > e.reference + REFERENCE_TOLERANCE:
        return found | {"verdict": "FAIL above reference"}
    return found


def validated(run: rc.Run, name: str) -> dict[str, dict[str, Any]]:
    """The files a validation has done on this build, by name."""
    path = run.out / "validate" / f"{name.removeprefix('validate-')}.jsonl"
    if not path.exists():
        return {}
    rows = [json.loads(line) for line in path.read_text().splitlines() if line]
    return {r["file"]: r for r in rows if r["commit"] == built(run)}


def validate(run: PricingRun, name: str) -> int:
    """Every file with one validation's options: 0 when all pass, 1 when one
    does not, 3 with some left."""
    checker = load_checker(run.checker_path)
    routes = run.out / "validate" / "routes"
    routes.mkdir(parents=True, exist_ok=True)
    done = validated(run, name)
    results = run.out / "validate" / f"{name.removeprefix('validate-')}.jsonl"
    with open(results, "a") as sink:
        for e in run.entries:
            if e.name in done:
                continue
            if time.monotonic() >= run.deadline:
                break
            command = [*run.limits(), str(run.solver("bench")), "--max-paths", MAX_PATHS]
            command += [*VALIDATIONS[name], "--csv", "--write-routes", str(routes)]
            command += ["--theta", "1"] if e.call == "last" else []
            # No routes of an earlier call are read, and none is left behind.
            routes_file = routes / f"{Path(e.name).stem}.routes.json"
            routes_file.unlink(missing_ok=True)
            try:
                start, result = launch(run, e, name, [*command, str(run.path(e))])
                found = verdict(run, e, name, checker, result)
            finally:
                routes_file.unlink(missing_ok=True)
            found = {"file": e.name, "id": e.id, "commit": built(run), **found}
            found["seconds"] = round(time.monotonic() - start, 3)
            sink.write(json.dumps(found) + "\n")
            sink.flush()
            done[e.name] = found
            print(f"{e.id} {found['verdict']}", flush=True)
    counts = Counter(r["verdict"] for r in done.values())
    print(
        f"{name}: {len(done)} of {len(run.entries)} files: "
        + ", ".join(f"{n} {v}" for v, n in sorted(counts.items()))
    )
    if counts.keys() - {"pass"}:
        return 1
    return 0 if len(done) == len(run.entries) else 3


def check_ready(run: PricingRun) -> None:
    """The blocks start only once the checks are done and every file passes
    every validation."""
    if not checked(run):
        raise rc.JobError("the checks are not done on this build: run the job `checks` first")
    for name in VALIDATIONS:
        done = validated(run, name)
        passed = sum(r["verdict"] == "pass" for r in done.values())
        if passed != len(run.entries):
            raise rc.JobError(f"{name}: {passed} of {len(run.entries)} files pass")


# ── Status, report and the command line ──


def status(run: PricingRun, timed: list[rc.Job]) -> None:
    print(f"{'build':<18} {'done' if built(run) else 'not done'}")
    print(f"{'checks':<18} {'done' if checked(run) else 'not done'}")
    if not run.entries:
        print("no manifest yet: the job `checks` writes it")
        return
    for name in VALIDATIONS:
        done = validated(run, name)
        passed = sum(r["verdict"] == "pass" for r in done.values())
        print(f"{name:<18} {len(done)} of {len(run.entries)} files, {passed} pass")
    planned = left = 0
    for job in timed:
        n = run.solves_left(job)
        planned += len(job.solves) * len(ARMS) * len(rc.REPS)
        left += n
        taken = rc.hours(run, {job.name})
        print(f"{job.name:<18} {f'{n} solves left' if n else 'done':<18} {taken:.2f} h")
    taken = rc.hours(run, {j.name for j in timed})
    if planned > left:
        projected = taken * planned / (planned - left)
        print(
            f"blocks: {taken:.2f} h for {planned - left} of {planned} solves,"
            f" {projected:.1f} h projected"
        )


def report(run: PricingRun, timed: list[rc.Job]) -> bool:
    """The merged rows of all blocks and their checks, as counts."""
    if left := sum(run.solves_left(j) for j in timed):
        raise rc.JobError(f"the blocks have {left} solves left")
    rows = rc.merged(run, ARMS, "timed", apart=True)
    by_stem = {Path(e.name).stem: e for e in run.entries}
    if unknown := sum(r["instance"] not in by_stem for arm in ARMS for r in rows[arm.name]):
        raise rc.JobError(f"{unknown} rows of files not in the manifest: give a new --out")
    ok = True
    for arm in ARMS:
        counts = Counter(r["status"] if r["cost"] else "no cost" for r in rows[arm.name])
        print(f"{arm.name}: " + ", ".join(f"{n} {s}" for s, n in sorted(counts.items())))
    for a, b in (("par", "t1"), ("par-grid", "t1-grid")):
        n, bad = rc.cost_differences(rows, a, b)
        print(f"{a} and {b}: {n} files both solve, {len(bad)} costs differ")
        for line in bad:
            print(f"  {run.redact(line)}")
        ok = ok and not bad
    # Two relaxations when the step does not divide the capacity: no failure.
    n, bad = rc.cost_differences(rows, "t1-grid", "t1-sym-grid")
    print(f"t1-grid and t1-sym-grid: {n} files both solve, {len(bad)} costs differ, no failure")
    for line in bad:
        print(f"  {run.redact(line)}")
    for arm in ARMS:
        grid = arm in GRID_ARMS
        bad_ids = []
        for r in rows[arm.name]:
            if r["status"] != "OK" or not r["cost"]:
                continue
            want, cost = expected_cost(by_stem[r["instance"]]), float(r["cost"])
            if abs(cost - want) > COST_TOLERANCE if grid else cost > want + COST_TOLERANCE:
                bad_ids.append(by_stem[r["instance"]].id)
        what = "the reference" if grid else "at most the reference"
        print(
            f"{arm.name}: {len(bad_ids)} costs not {what}"
            + (f": {' '.join(bad_ids)}" if bad_ids else "")
        )
        ok = ok and not bad_ids
    return ok


def check_cpu(cpus: str) -> None:
    if len(rc.cpu_list(cpus)) != 1:
        raise rc.JobError(f"--cpu {cpus}: `t1` takes one CPU")


def run_job(run: PricingRun, name: str, timed: list[rc.Job], args: argparse.Namespace) -> int:
    """A job by name: 0 when it is complete, 1 when a validation fails, 3
    when some is left."""
    block_names = {j.name for j in timed}
    if name in block_names:
        check_ready(run)
        if not args.over_15h:
            if (taken := rc.hours(run, block_names)) >= STOP_HOURS:
                raise rc.JobError(
                    f"the blocks have taken {taken:.1f} h, their stop is at {STOP_HOURS:.0f} h:"
                    " ask first, then give --over-15h"
                )
            # A block under way stops there too, as at its time guard.
            run.deadline = min(run.deadline, time.monotonic() + 3600 * (STOP_HOURS - taken))
    check_cpu(run.cpus)
    if name != "build":
        rc.check_commit(run)
        rc.wait_for_idle(run.max_busy)
    start = time.monotonic()
    try:
        if name == "build":
            build(run)
            return 0
        if name == "checks":
            code = 0 if checks(run, args.digests) else 3
        elif name in VALIDATIONS:
            if not checked(run):
                raise rc.JobError("the checks are not done on this build: run `checks` first")
            code = validate(run, name)
        else:
            job = next(j for j in timed if j.name == name)
            code = 0 if run.solve(job) else 3
            print(
                f"{name}: " + ("complete" if code == 0 else f"{run.solves_left(job)} solves left")
            )
    finally:
        rc.log_hours(run, name, start)
    return code


def main(argv: list[str] | None = None) -> int:
    assert __doc__ is not None
    ap = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    ap.add_argument("job", metavar="JOB", help="a job, `status` or `report`")
    ap.add_argument("--data", type=Path, required=True, metavar="PKG", help="the files' package")
    ap.add_argument("--out", type=Path, required=True, metavar="DIR", help="the run's directory")
    ap.add_argument("--checker", type=Path, help="default: PKG/tools/check_routes.py")
    ap.add_argument("--digests", type=Path, help="`shasum -a 256` of the files, for `checks`")
    ap.add_argument("--cpu", dest="cpus", default="4", help="the one CPU of `t1` (default: 4)")
    ap.add_argument("--minutes", type=float, default=45, help="start no call after (default: 45)")
    ap.add_argument(
        "--memory", default="64G", help="limit per call, or `none` without systemd (default: 64G)"
    )
    ap.add_argument(
        "--max-busy", type=float, default=0.05, help="CPU share in use at the start (default: 0.05)"
    )
    ap.add_argument("--over-15h", action="store_true", help="go on past the blocks' 15 h stop")
    args = ap.parse_args(argv)
    run = PricingRun(args)
    run.out.mkdir(parents=True, exist_ok=True)
    names = ["build", "checks", *VALIDATIONS, *(f"block-{b + 1:02d}" for b in range(BLOCKS))]
    if args.job not in (*names, "status", "report"):
        ap.error(f"no job {args.job}: one of {', '.join(names)}, status or report")
    try:
        if args.job not in ("build", "checks") and (
            args.job != "status" or manifest_path(run).exists()
        ):
            run.use(read_manifest(run, run.data))
        timed = jobs(run)
        if args.job == "status":
            status(run, timed)
            return 0
        if args.job == "report":
            return 0 if report(run, timed) else 1
        return run_job(run, args.job, timed, args)
    except (rc.JobError, MergeError) as e:
        print(f"error: {run.redact(str(e))}", file=sys.stderr)
        return 1
    except Exception as e:  # a traceback could name a file
        print(f"error: {type(e).__name__}: {run.redact(str(e))}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    sys.exit(main())
