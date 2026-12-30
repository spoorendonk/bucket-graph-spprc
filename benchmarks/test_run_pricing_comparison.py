"""Tests for run_pricing_comparison.py: the blocks' rule, the whole job list in
order on stand-ins, what stops it, and that no file name reaches a log."""

import argparse
import json
import os
import shutil
import sys
from pathlib import Path
from typing import Any

import pytest
import run_comparison as rc
import run_pricing_comparison as prc

FIXTURES = Path(__file__).resolve().parent.parent / "tests" / "fixtures" / "pricing"

# Stands in for run_benchmarks.sh: a row per file in the CSV the driver names,
# its cost the one the file's reference gives at the CLI's default cutoff, and
# the build record beside it. `offsets.json` moves an arm's costs, by its name. A
# call goes to calls.txt as "REP ARM STEMS", and the progress line names the
# file, as the script's does.
FAKE_SCRIPT = """#!{python}
import csv, json, os, sys
from pathlib import Path

args = sys.argv[1:]
assert "--ng" not in args
files = [Path(a) for a in args[args.index("--timeout") + 2 :]]
out = Path(os.environ["BGSPPRC_CSV"])
one = out.stem.startswith("t1")
assert (args[args.index("--threads") + 1] if "--threads" in args else "") == ("1" if one else "")
assert os.environ["RUN_PREFIX"] == ("taskset -c 4" if one else "")
assert ("--symmetric" in args) == (out.stem == "t1-sym-grid")
assert ("--file-step" in args) == out.stem.endswith("-grid")
assert ("--bucket-arcs" in args) == out.stem.endswith(("-grid", "-arcs"))
offsets = Path(__file__).parent / "offsets.json"
offset = json.loads(offsets.read_text()).get(out.stem, 0.0) if offsets.exists() else 0.0
with open(Path(__file__).parent / "calls.txt", "a") as f:
    print(out.parent.name, out.stem, *(p.stem for p in files), file=f)
columns = (
    "instance,set,ng,mode,cost,paths,time_s,timestamp,status,solve_s,wall_s,peak_kib"
    ",first_resource"
).split(",")
rows = list(csv.DictReader(open(out))) if out.exists() else []
for p in files:
    print(p.stem, "OK")
    ref = json.loads(p.read_text())["reference"]["best_reduced_cost"]
    row = dict.fromkeys(columns, "")
    row.update(instance=p.stem, set=p.parent.name, mode=args[args.index("--mode") + 1])
    row.update(cost=f"{{min(ref, 0.0) + offset:.3f}}", paths="1", time_s="0.25", timestamp="t")
    row.update(status="OK", solve_s="0.2", wall_s="0.5", peak_kib="2048")
    rows = [r for r in rows if r["instance"] != p.stem]
    rows.append(row)
out.parent.mkdir(parents=True, exist_ok=True)
with open(out, "w", newline="") as f:
    w = csv.DictWriter(f, fieldnames=columns, lineterminator="\\n")
    w.writeheader()
    w.writerows(rows)
out.with_suffix(".build.txt").write_text("benchmark flags: yes\\n")
"""

# Stands in for the CLI in the validations: the version line on stderr, one
# route, its cost the reference (or the reference plus `plan.json`'s offset for
# the file's stem), a CSV row, and a line on stderr that names the file. The
# offset 99 fails the solve.
FAKE_SOLVER = """#!{python}
import json, sys
from pathlib import Path

args = sys.argv[1:]
path = Path(args[-1])
plan = json.loads((Path(__file__).parent / "plan.json").read_text())
print("bgspprc 0.0.0 (stand-in) [cut states: 1 words]", file=sys.stderr)
if plan.get(path.stem) == 99:
    sys.exit(f"{{path}}: failed")
ref = json.loads(path.read_text())["reference"]["best_reduced_cost"]
cost = ref + plan.get(path.stem, 0.0)
# A file whose reference is past the cutoff (the offset 10) has no route.
found = [] if plan.get(path.stem) == 10 else [[0, 1, 7]]
routes = Path(args[args.index("--write-routes") + 1]) / f"{{path.stem}}.routes.json"
routes.write_text(json.dumps(found) + "\\n")
(Path(__file__).parent / "theta.txt").open("a").write(
    f"{{path.stem}} {{'--theta' in args}} {{'--file-step' in args}} {{'--symmetric' in args}}"
    f" {{'--bucket-arcs' in args}} {{'--threads' in args}}\\n"
)
print(f"{{path}}: solved", file=sys.stderr)
print("name,type,cost,n_paths,n_labels_created")
print(f"{{path.stem}},json,{{cost if found else 0.0:.3f}},{{len(found)}},42")
"""

# Stands in for the package's checker: every route feasible, at the cost
# the stand-in solver gave it. It names the file on stdout.
FAKE_CHECKER = """
import json
from pathlib import Path

def load_instance(path):
    print("loading", path)
    d = json.loads(Path(path).read_text())
    plan = json.loads((Path(path).parent.parent / "plan.json").read_text())
    return d["reference"]["best_reduced_cost"] + plan.get(Path(path).stem, 0.0)

def evaluate(instance, route):
    return True, instance, ""
"""

# Stands in for systemd-run: it refuses as many calls as failures.txt beside it
# says, as on a user manager that refuses connections, and runs the others.
FAKE_LAUNCHER = """#!{python}
import os, sys
from pathlib import Path

failures = Path(__file__).parent / "failures.txt"
left = int(failures.read_text())
if left:
    failures.write_text(str(left - 1))
    sys.exit("Failed to connect to user scope bus via local transport: Connection refused")
command = sys.argv[sys.argv.index("--") + 1 :]
os.execv(command[0], command)
"""

MEMORY = ("arc", "vertex", "none")
CALLS = ("first", "last")
PER_GROUP = 4
VALIDATIONS = ("validate-arcs", "validate-grid", "validate-sym-grid")  # the blocks'


def synthetic(memory: str, call: str, i: int) -> dict[str, Any]:
    """A copy of #281's synthetic fixtures with the fields the manifest reads."""
    source = "tiny_vertex" if memory == "vertex" else "tiny_arc"
    d: dict[str, Any] = json.loads((FIXTURES / f"{source}.json").read_text())
    d["origin"] = {"call": call}
    d["cuts"] = [] if memory == "none" else d["cuts"][: 1 + i]
    d["num_customers"] = 6 + i
    # Not at the CLI's 3 decimals: its rounding is within the tolerances.
    d["reference"]["best_reduced_cost"] = -27.0004 + i if call == "first" else 0.5004
    return d


class Fake:
    """A package of synthetic files under names that must not leak, stand-in
    scripts, and a run directory built at the commit checked out."""

    def __init__(self, tmp_path: Path) -> None:
        self.bench = tmp_path / "benchmarks"
        self.data = tmp_path / "pkg"
        self.out = tmp_path / "out"
        (self.data / "instances").mkdir(parents=True)
        (self.data / "tools").mkdir()
        (self.data / "tools" / "check_routes.py").write_text(FAKE_CHECKER)
        self.stems = []
        for memory in MEMORY:
            for call in CALLS:
                for i in range(PER_GROUP):
                    stem = f"secret-{memory}-{call}-{i}"
                    self.stems.append(stem)
                    path = self.data / "instances" / f"{stem}.json"
                    path.write_text(json.dumps(synthetic(memory, call, i)))
        self.bench.mkdir()
        script = self.bench / "run_benchmarks.sh"
        script.write_text(FAKE_SCRIPT.format(python=sys.executable))
        script.chmod(0o755)
        solver = self.out / "builds" / "bench" / "bgspprc-solve"
        solver.parent.mkdir(parents=True)
        solver.write_text(FAKE_SOLVER.format(python=sys.executable))
        solver.chmod(0o755)
        self.solver_dir = solver.parent
        (self.out / "commit.txt").write_text(rc.head() + "\n")
        self.plan()
        self.digests = tmp_path / "digests.txt"
        self.write_digests()

    def plan(self, **offsets: float) -> None:
        for where in (self.solver_dir, self.data):
            (where / "plan.json").write_text(json.dumps(offsets))

    def write_digests(self) -> None:
        lines = [f"{e.sha256}  instances/{e.name}" for e in prc.scan(self.data)]
        self.digests.write_text("\n".join(lines) + "\n")

    def calls(self) -> list[list[str]]:
        path = self.bench / "calls.txt"
        lines = path.read_text().splitlines() if path.exists() else []
        path.unlink(missing_ok=True)
        return [line.split() for line in lines]

    def run(self, job: str, *options: str) -> int:
        common = ["--data", str(self.data), "--out", str(self.out), "--memory", "none"]
        return prc.main([job, *common, "--digests", str(self.digests), *options])

    def logs(self) -> str:
        return "".join(p.read_text() for p in sorted((self.out / "log").glob("*.log")))


@pytest.fixture
def fake(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> Fake:
    f = Fake(tmp_path)
    monkeypatch.setattr(rc, "BENCH", f.bench)
    monkeypatch.setattr(rc, "wait_for_idle", lambda max_busy: None)
    monkeypatch.setattr(rc, "check_memory", lambda: "stubbed")
    monkeypatch.setattr(prc, "check_threads", lambda run: "stubbed")
    return f


def _entry(i: int, memory: str = "arc", call: str = "first", cuts: int = 1) -> prc.Entry:
    return prc.Entry(f"f{i:03d}", f"n{i}.json", memory, call, cuts, 10, -1.0, "0")


# ── The rules ──


def test_blocks_deal_the_manifest_back_and_forth() -> None:
    entries = [_entry(i) for i in range(311)]
    dealt = prc.blocks(entries)
    assert [len(b) for b in dealt] == [15] * 9 + [16] * 11
    ids = [[int(e.id[1:]) for e in b] for b in dealt]
    assert ids[0][:3] == [0, 39, 40] and ids[19][:3] == [19, 20, 59]
    assert sorted(i for b in ids for i in b) == list(range(311))


def test_extremes_are_the_ends_of_each_memory_type_and_call() -> None:
    entries = [
        _entry(i, memory, call, cuts)
        for i, (memory, call, cuts) in enumerate(
            (m, c, k) for m in MEMORY for c in CALLS for k in range(3)
        )
    ]
    picked = prc.extremes(entries)
    assert len(picked) == 2 * len(MEMORY) * len(CALLS)
    assert {e.cuts for e in picked} == {0, 2}
    assert prc.extremes([_entry(0)]) == [_entry(0)]


def test_the_manifest_is_sorted_by_memory_call_cuts_customers(fake: Fake) -> None:
    entries = prc.scan(fake.data)
    keys = [(e.memory, e.call, e.cuts, e.customers, e.name) for e in entries]
    assert keys == sorted(keys)
    assert [e.id for e in entries] == [f"f{i:03d}" for i in range(len(fake.stems))]


# ── The job list ──


def test_the_whole_job_list_runs_in_order_and_names_no_file(
    fake: Fake, capsys: pytest.CaptureFixture[str]
) -> None:
    assert fake.run("status") == 0
    assert fake.run("checks") == 0
    calls = fake.calls()
    # One solve per arm, then those on one thread on the extremes.
    arms = ["par", "t1", "par-grid", "t1-grid", "t1-sym-grid"]
    assert [c[:2] for c in calls[:6]] == [["warmup", a] for a in (*arms, "t1-arcs")]
    extremes = 2 * len(MEMORY) * len(CALLS)
    assert {c[1] for c in calls[6:]} == {"t1", "t1-grid", "t1-sym-grid"}
    assert sum(len(c) - 2 for c in calls[6:]) == 3 * extremes
    assert fake.run("block-01") == 1  # before the validations
    for name in VALIDATIONS:
        assert fake.run(name) == 0
    seen = (fake.solver_dir / "theta.txt").read_text().splitlines()
    assert all((s.split()[1] == "True") == ("-last-" in s) for s in seen)
    # The options --file-step and --symmetric of each validation, on every file.
    options = [("False", "False"), ("True", "False"), ("True", "True")]
    assert [tuple(s.split()[2:4]) for s in seen] == [o for o in options for _ in fake.stems]
    for b in range(prc.BLOCKS):
        assert fake.run(f"block-{b + 1:02d}") == 0
    calls = fake.calls()
    for arm in arms:
        rep3 = [s for c in calls if c[:2] == ["rep3", arm] for s in c[2:]]
        assert sorted(rep3) == sorted(fake.stems)
    # The arms' order shifts by one per repetition.
    for i, rep in enumerate(rc.REPS):
        first = [c[1] for c in calls if c[0] == rep][: len(arms)]
        assert first == arms[i:] + arms[:i]
    assert fake.run("status") == 0
    assert fake.run("report") == 0
    out, err = capsys.readouterr()
    planned = len(fake.stems) * len(arms) * len(rc.REPS)
    assert f"for {planned} of {planned} solves" in out
    assert out.count(" 0 costs differ") == 3
    assert all(f"{arm}: 24 OK" in out for arm in arms)
    assert (fake.out / "results" / "timed" / "t1-sym-grid.csv").exists()
    for text in (out, err, fake.logs(), (fake.out / "hours.csv").read_text()):
        assert "secret" not in text
    assert "f000" in fake.logs()


def test_the_arcs_jobs_run_on_their_own_validation_and_a_sample_of_t1(
    fake: Fake, capsys: pytest.CaptureFixture[str]
) -> None:
    assert fake.run("checks") == 0
    fake.calls()
    assert fake.run("arcs-01") == 1  # before the validation
    assert "validate-t1-arcs: 0 of 24 files pass" in capsys.readouterr().err
    assert fake.run("validate-t1-arcs") == 0
    seen = (fake.solver_dir / "theta.txt").read_text().splitlines()
    # On VRPSolver's arcs, not on its step, on one thread.
    assert [s.split()[2:] for s in seen] == [["False", "False", "True", "True"]] * len(fake.stems)
    assert fake.run("report-arcs") == 1
    assert "the arcs jobs have" in capsys.readouterr().err
    for b in range(prc.ARCS_JOBS):
        assert fake.run(f"arcs-{b + 1:02d}") == 0
    calls = fake.calls()
    sample = [Path(e.name).stem for e in prc.scan(fake.data)[:: prc.SAMPLE_EVERY]]
    assert len(sample) == 3
    for rep in rc.REPS:
        for arm, stems in (("t1-arcs", fake.stems), ("t1", sample)):
            ran = [s for c in calls if c[:2] == [rep, arm] for s in c[2:]]
            assert sorted(ran) == sorted(stems)
    capsys.readouterr()
    assert fake.run("status") == 0
    planned = (len(fake.stems) + len(sample)) * len(rc.REPS)
    assert f"for {planned} of {planned} solves" in capsys.readouterr().out
    assert fake.run("report-arcs") == 0
    out = capsys.readouterr().out
    assert "t1-arcs: 24 OK" in out and "t1: 3 OK" in out
    assert "t1-arcs: 0 costs not the reference" in out and "secret" not in out
    assert (fake.out / "results" / "arcs" / "t1-arcs.csv").exists()
    # The blocks' rows and validations are their own.
    assert not (fake.out / "timed").exists()
    assert fake.run("block-01") == 1


def test_the_arcs_arm_must_cost_the_reference(
    fake: Fake, capsys: pytest.CaptureFixture[str]
) -> None:
    offsets = fake.bench / "offsets.json"
    offsets.write_text(json.dumps({"t1-arcs": -0.01}))
    assert fake.run("checks") == 1
    assert "t1-arcs f000: cost -0.01 from the reference\n" in capsys.readouterr().err
    shutil.rmtree(fake.out / "checks")
    offsets.unlink()
    assert fake.run("checks") == 0
    # Below the reference too: a route the file's arcs do not allow.
    fake.plan(**{"secret-arc-first-2": -0.5})
    assert fake.run("validate-t1-arcs") == 1
    assert "1 FAIL not the reference, 23 pass" in capsys.readouterr().out
    fake.plan()
    (fake.out / "validate" / "t1-arcs.jsonl").unlink()
    assert fake.run("validate-t1-arcs") == 0
    # `t1` on whole arcs may cost less, `t1-arcs` may not.
    offsets.write_text(json.dumps({"t1-arcs": -0.01, "t1": -0.01}))
    for b in range(prc.ARCS_JOBS):
        assert fake.run(f"arcs-{b + 1:02d}") == 0
    capsys.readouterr()
    assert fake.run("report-arcs") == 1
    out = capsys.readouterr().out
    assert "t1-arcs: 24 costs not the reference" in out
    assert "t1: 0 costs not at most the reference" in out


def test_the_arcs_jobs_stop_at_an_hour_and_a_half(
    fake: Fake, capsys: pytest.CaptureFixture[str]
) -> None:
    for job in ("checks", "validate-t1-arcs"):
        assert fake.run(job) == 0
    with open(fake.out / "hours.csv", "a") as f:
        f.write("block-01,t,9.0\narcs-01,t,0.9\n")
    assert fake.run("arcs-02") == 0
    with open(fake.out / "hours.csv", "a") as f:
        f.write("arcs-02,t,0.6\n")
    assert fake.run("arcs-03") == 1
    assert "stop is at 1.5 h" in capsys.readouterr().err
    assert fake.run("arcs-03", "--over-stop") == 0


def test_a_validation_failure_stops_the_plan(
    fake: Fake, capsys: pytest.CaptureFixture[str]
) -> None:
    assert fake.run("checks") == 0
    fake.plan(**{"secret-arc-first-2": 0.5})
    assert fake.run("validate-arcs") == 1
    assert fake.run("validate-grid") == 1
    assert fake.run("validate-sym-grid") == 1
    out, _ = capsys.readouterr()
    assert "validate-arcs: 24 of 24 files: 1 FAIL above reference, 23 pass" in out
    assert "validate-grid: 24 of 24 files: 1 FAIL not the reference, 23 pass" in out
    assert "validate-sym-grid: 24 of 24 files: 1 FAIL not the reference, 23 pass" in out
    # A failure is kept: the job is not run again on it.
    fake.plan()
    assert fake.run("validate-arcs") == 1
    assert fake.run("block-01") == 1
    _, err = capsys.readouterr()
    assert "validate-arcs: 23 of 24 files pass" in err


def test_the_blocks_wait_for_the_symmetric_validation(
    fake: Fake, capsys: pytest.CaptureFixture[str]
) -> None:
    for job in ("checks", "validate-arcs", "validate-grid"):
        assert fake.run(job) == 0
    assert fake.run("block-01") == 1
    assert "validate-sym-grid: 0 of 24 files pass" in capsys.readouterr().err


def test_the_symmetric_arm_fails_on_the_reference_not_on_t1_grid(
    fake: Fake, capsys: pytest.CaptureFixture[str]
) -> None:
    # References the CLI prints exactly, so that an offset is all of the difference.
    for path in (fake.data / "instances").iterdir():
        d = json.loads(path.read_text())
        d["reference"]["best_reduced_cost"] = round(d["reference"]["best_reduced_cost"], 1)
        path.write_text(json.dumps(d))
    fake.write_digests()
    offsets = fake.bench / "offsets.json"
    # Past the tolerance from the reference, the check on one small file stops.
    offsets.write_text(json.dumps({"t1-sym-grid": -0.01}))
    assert fake.run("checks") == 1
    assert "t1-sym-grid f000: cost -0.01 from the reference\n" in capsys.readouterr().err
    shutil.rmtree(fake.out / "checks")
    offsets.unlink()
    for job in ("checks", *VALIDATIONS):
        assert fake.run(job) == 0
    # Within it on either side, the two arms differ by more: only reported.
    offsets.write_text(json.dumps({"t1-grid": -0.001, "t1-sym-grid": 0.001}))
    for b in range(prc.BLOCKS):
        assert fake.run(f"block-{b + 1:02d}") == 0
    capsys.readouterr()
    assert fake.run("report") == 0
    out = capsys.readouterr().out
    assert "t1-grid and t1-sym-grid: 24 files both solve, 24 costs differ, no failure" in out
    assert "t1-sym-grid: 0 costs not the reference" in out
    assert "secret" not in out


def test_a_stopped_validation_goes_on_where_it_was(fake: Fake) -> None:
    assert fake.run("checks") == 0
    assert fake.run("validate-arcs", "--minutes", "0") == 3
    assert not (fake.solver_dir / "theta.txt").exists()
    assert fake.run("validate-arcs") == 0
    lines = (fake.out / "validate" / "arcs.jsonl").read_text().splitlines()
    assert len(lines) == len(fake.stems)


@pytest.fixture
def failures(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> Path:
    """The stand-in systemd-run on PATH: the file with the calls it refuses."""
    launcher = tmp_path / "bin" / "systemd-run"
    launcher.parent.mkdir()
    launcher.write_text(FAKE_LAUNCHER.format(python=sys.executable))
    launcher.chmod(0o755)
    monkeypatch.setenv("PATH", str(launcher.parent), prepend=os.pathsep)
    monkeypatch.setattr(prc, "LAUNCH_WAIT", 0.0)
    path = launcher.parent / "failures.txt"
    path.write_text("0")
    return path


def _verdicts(fake: Fake) -> list[str]:
    path = fake.out / "validate" / "grid.jsonl"
    return [json.loads(line)["verdict"] for line in path.read_text().splitlines()]


def test_a_failed_launch_is_tried_again(
    fake: Fake, failures: Path, capsys: pytest.CaptureFixture[str]
) -> None:
    assert fake.run("checks") == 0
    failures.write_text("1")
    assert fake.run("validate-grid", "--memory", "1G") == 0
    assert _verdicts(fake) == ["pass"] * len(fake.stems)
    out, _ = capsys.readouterr()
    assert out.count("f000 launch failed, trying again") == 1
    assert "Connection refused" in fake.logs()


def test_a_launch_that_keeps_failing_stops_the_job_and_records_nothing(
    fake: Fake, failures: Path, capsys: pytest.CaptureFixture[str]
) -> None:
    assert fake.run("checks") == 0
    failures.write_text(str(prc.LAUNCH_TRIES))
    assert fake.run("validate-grid", "--memory", "1G") == 1
    assert failures.read_text() == "0"
    assert _verdicts(fake) == []
    _, err = capsys.readouterr()
    assert f"f000: the launch of the solver failed {prc.LAUNCH_TRIES} times" in err
    assert "systemd-run" in err and "Connection refused" in err
    assert "secret" not in err
    # The same command goes on from there.
    assert fake.run("validate-grid", "--memory", "1G") == 0
    assert _verdicts(fake) == ["pass"] * len(fake.stems)


def test_a_solver_that_fails_is_recorded_and_not_tried_again(
    fake: Fake, failures: Path, capsys: pytest.CaptureFixture[str]
) -> None:
    assert fake.run("checks") == 0
    fake.plan(**{"secret-arc-first-2": 99})
    assert fake.run("validate-grid", "--memory", "1G") == 1
    assert sorted(_verdicts(fake)) == ["FAIL error"] + ["pass"] * (len(fake.stems) - 1)
    assert "launch failed" not in capsys.readouterr().out


def test_a_stopped_block_leaves_a_continuation(fake: Fake) -> None:
    for job in ("checks", *VALIDATIONS):
        assert fake.run(job) == 0
    fake.calls()
    assert fake.run("block-01", "--minutes", "0") == 3
    assert fake.calls() == []
    assert fake.run("block-01") == 0
    assert fake.calls()
    assert fake.run("block-01") == 0
    assert fake.calls() == []


def test_the_blocks_stop_at_15_hours(fake: Fake, capsys: pytest.CaptureFixture[str]) -> None:
    for job in ("checks", *VALIDATIONS):
        assert fake.run(job) == 0
    with open(fake.out / "hours.csv", "a") as f:
        f.write("block-01,t,9.0\nvalidate-arcs,t,9.0\nblock-02,t,6.0\n")
    assert fake.run("block-03") == 1
    assert "stop is at 15 h" in capsys.readouterr().err
    assert fake.run("block-03", "--over-stop") == 0


def test_checks_refuse_other_digests(fake: Fake, capsys: pytest.CaptureFixture[str]) -> None:
    lines = fake.digests.read_text().splitlines()
    fake.digests.write_text("\n".join(["0" * 64 + lines[0][64:], *lines[2:]]) + "\n")
    assert fake.run("checks") == 1
    err = capsys.readouterr().err
    assert "1 differ, 0 missing, 1 not listed" in err and "secret" not in err


def test_later_jobs_refuse_a_changed_directory(
    fake: Fake, capsys: pytest.CaptureFixture[str]
) -> None:
    assert fake.run("checks") == 0
    (fake.data / "instances" / "secret-arc-first-0.json").unlink()
    assert fake.run("validate-arcs") == 1
    err = capsys.readouterr().err
    assert "0 files new, 1 gone" in err and "secret" not in err


def test_t1_takes_one_cpu(fake: Fake, capsys: pytest.CaptureFixture[str]) -> None:
    assert fake.run("checks", "--cpu", "4,5") == 1
    assert "`t1` takes one CPU" in capsys.readouterr().err


def test_redact_names_files_by_id(fake: Fake) -> None:
    run = prc.PricingRun(
        argparse.Namespace(
            out=fake.out,
            data=fake.data,
            checker=None,
            cpus="4",
            memory="none",
            max_busy=0.05,
            minutes=45,
        )
    )
    run.use(prc.scan(fake.data))
    e = run.entries[0]
    text = f"{run.path(e)} {e.name} {Path(e.name).stem}: x"
    assert run.redact(text) == f"{e.id} {e.id} {e.id}: x"
    assert run.redact(f"'{fake.data}/instances/other.json'") == f"'{fake.data}/instances/<file>'"


def test_no_route_passes_only_past_the_cutoff(
    fake: Fake, capsys: pytest.CaptureFixture[str]
) -> None:
    path = fake.data / "instances" / "secret-arc-last-0.json"
    d = json.loads(path.read_text())
    d["reference"]["best_reduced_cost"] = 1.5  # above --theta 1
    path.write_text(json.dumps(d))
    fake.write_digests()
    assert fake.run("checks") == 0
    fake.plan(**{"secret-arc-last-0": 10, "secret-arc-first-1": 10})
    assert fake.run("validate-arcs") == 1
    out, err = capsys.readouterr()
    assert "validate-arcs: 24 of 24 files: 1 FAIL no route, 23 pass" in out
    assert "secret" not in out + err + fake.logs()
    assert "loading" in fake.logs()


def test_files_changed_after_the_checks_stop_the_jobs(
    fake: Fake, capsys: pytest.CaptureFixture[str]
) -> None:
    assert fake.run("checks") == 0
    path = fake.data / "instances" / "secret-arc-first-0.json"
    path.write_text(path.read_text() + " ")
    assert fake.run("validate-arcs") == 1
    assert "0 files new, 0 gone, 1 changed" in capsys.readouterr().err
    # Checked again, they are other files than DIR's.
    fake.write_digests()
    assert fake.run("checks") == 1
    assert "a manifest of other files" in capsys.readouterr().err
    assert not (fake.out / "checks.txt").exists()


def test_an_unexpected_error_names_no_file(
    fake: Fake, monkeypatch: pytest.MonkeyPatch, capsys: pytest.CaptureFixture[str]
) -> None:
    def scan(data: Path) -> list[prc.Entry]:
        raise PermissionError(f"denied: '{data}/instances/secret-x.json'")

    monkeypatch.setattr(prc, "scan", scan)
    assert fake.run("checks") == 1
    err = capsys.readouterr().err
    assert "PermissionError" in err and "secret" not in err


def test_a_new_build_needs_new_checks_and_validations(
    fake: Fake, capsys: pytest.CaptureFixture[str]
) -> None:
    for job in ("checks", *VALIDATIONS):
        assert fake.run(job) == 0
    checks = fake.out / "checks.txt"
    head = checks.read_text()
    checks.write_text("another\n")
    assert fake.run("validate-arcs") == 1
    assert fake.run("block-01") == 1
    assert capsys.readouterr().err.count("checks are not done on this build") == 2
    checks.write_text(head)
    # The rows of another build are not done.
    arcs = fake.out / "validate" / "arcs.jsonl"
    rows = [json.loads(line) | {"commit": "another"} for line in arcs.read_text().splitlines()]
    arcs.write_text("".join(json.dumps(r) + "\n" for r in rows))
    assert fake.run("block-01") == 1
    assert "validate-arcs: 0 of 24 files pass" in capsys.readouterr().err
    (fake.solver_dir / "theta.txt").unlink()
    assert fake.run("validate-arcs") == 0
    assert len((fake.solver_dir / "theta.txt").read_text().splitlines()) == len(fake.stems)
    assert fake.run("block-01") == 0
    assert list((fake.out / "validate" / "routes").iterdir()) == []
