"""Tests for run_mode_ablation.py: its arms, the solver each one runs, the cost
checks, the stop, and the report, on a fake run script."""

import csv
import json
import sys
from pathlib import Path

import pytest
import run_comparison as rc
import run_mode_ablation as ma
from compute_means import ABLATION_MODES, Row

# The runner pins arms with taskset, as the Linux machine its timed runs go to
# has it.
pytestmark = pytest.mark.skipif(
    not sys.platform.startswith("linux"), reason="the ablation runs on Linux only"
)

COLUMNS = (
    "instance,set,ng,mode,cost,paths,time_s,timestamp,status,solve_s,wall_s,peak_kib,first_resource"
)
# Stands in for run_benchmarks.sh: a row per instance, cost -1.5, unless
# `plan.json` has a status or a cost for "REP/ARM/INSTANCE". A call goes to
# calls.txt as "REP ARM PREFIX NOSIMD ARGS...", the arguments up to --timeout.
FAKE_SCRIPT = """#!{python}
import csv, json, os, sys
from pathlib import Path

here = Path(__file__).parent
args = sys.argv[1:]
at = args.index("--timeout")
out = Path(os.environ["BGSPPRC_CSV"])
prefix = os.environ["RUN_PREFIX"].replace(" ", "_") or "-"
with open(here / "calls.txt", "a") as f:
    print(out.parent.name, out.stem, prefix, os.environ["SOLVE_NOSIMD"], *args[:at], file=f)
plan = json.loads((here / "plan.json").read_text())
columns = {columns!r}.split(",")
rows = list(csv.DictReader(open(out))) if out.exists() else []
for p in map(Path, args[at + 2 :]):
    said = plan.get(f"{{out.parent.name}}/{{out.stem}}/{{p.stem}}", -1.5)
    row = dict.fromkeys(columns, "")
    row.update(instance=p.stem, set=p.parent.name, ng=args[args.index("--ng") + 1])
    row.update(mode=args[args.index("--mode") + 1], timestamp="t", wall_s="0.5", peak_kib="2048")
    if isinstance(said, str):
        row.update(status=said)
    else:
        row.update(status="OK", cost=str(said), paths="1", time_s="0.25", solve_s="0.2")
    rows.append(row)
out.parent.mkdir(parents=True, exist_ok=True)
with open(out, "w", newline="") as f:
    w = csv.DictWriter(f, fieldnames=columns, lineterminator="\\n")
    w.writeheader()
    w.writerows(rows)
"""


class Fake:
    """A benchmarks directory with the fake script, the smoke rows' instances
    and their reference costs, and a run directory of the commit checked out."""

    def __init__(self, tmp_path: Path) -> None:
        self.bench = tmp_path / "benchmarks"
        self.out = tmp_path / "out"
        self.bench.mkdir()
        self.out.mkdir()
        script = self.bench / "run_benchmarks.sh"
        script.write_text(FAKE_SCRIPT.format(python=sys.executable, columns=COLUMNS))
        script.chmod(0o755)
        cells = {**ma.SMOKE_ROWS, ("rcspp", "8"): "R101", ("rcspp", "24"): "R101"}
        for (family, ng), names in cells.items():
            where, suffix = {
                "spprclib": ("spprclib", ".sppcc"),
                "roberti": ("roberti", ".vrp"),
                "rcspp": (f"rcspp/ng{ng}", ".graph"),
            }[family]
            directory = self.bench / "instances" / where
            directory.mkdir(parents=True)
            lines = ["# a comment", "instance,optimal"]
            for n in names.split():
                (directory / f"{n}{suffix}").touch()
                lines.append(f"{n},-1.5")
            (directory / f"optimal-ng{ng}.csv").write_text("\n".join(lines) + "\n")
        (self.out / "commit.txt").write_text(rc.head() + "\n")
        self.plan()

    def plan(self, **said: str | float) -> None:
        (self.bench / "plan.json").write_text(json.dumps(said))

    def calls(self) -> list[list[str]]:
        """The calls made since the last time this was asked."""
        path = self.bench / "calls.txt"
        lines = path.read_text().splitlines() if path.exists() else []
        path.unlink(missing_ok=True)
        return [line.split() for line in lines]

    def run(self, job: str, *options: str) -> int:
        return ma.main([job, "--out", str(self.out), "--memory", "none", *options])


@pytest.fixture
def fake(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> Fake:
    f = Fake(tmp_path)
    monkeypatch.setattr(rc, "BENCH", f.bench)
    monkeypatch.setattr(rc, "INSTANCES", f.bench / "instances")
    monkeypatch.setattr(rc, "wait_for_idle", lambda max_busy: None)
    return f


# ── The arms ──


def test_the_builds_of_a_direction_stay_together() -> None:
    for i in range(len(rc.REPS)):
        names = [a.name for a in rc.order(ma.ARMS, i)]
        assert sorted(names) == sorted(ma.NAMES)
        directions = [n.rsplit("_", 1)[0] for n in names]
        assert directions[::2] == directions[1::2]
        # The two builds swap each repetition, and the directions shift by one.
        assert names[0].endswith("_vec") == (i % 2 == 1)
        assert directions[0] == list(ma.DIRECTIONS)[i % 3]


def test_the_tables_read_the_modes_the_arms_write() -> None:
    # run_benchmarks.sh ends the mode of a --threads 1 row in -t1.
    arms = [a for group in ma.ARMS for a in group]
    assert [a.name + ("-t1" if "--threads" in a.args else "") for a in arms] == ABLATION_MODES


def test_one_thread_arms_are_pinned_to_one_cpu(fake: Fake) -> None:
    assert fake.run("rcspp-ng16", "--cpus", "4,5") == 0
    calls = fake.calls()
    assert len(calls) == 6 * 4
    nosimd = str(fake.out / "builds" / "bench" / "bgspprc-solve-nosimd")
    for _rep, arm, prefix, solver, *args in calls:
        one = not arm.startswith("para_bidir")
        assert prefix == ("taskset_-c_4" if one else "-")
        assert ("--threads" in args) == one
        assert solver == nosimd
        assert args[args.index("--mode") + 1] == arm


# ── A job ──


def test_a_job_runs_once(fake: Fake, capsys: pytest.CaptureFixture[str]) -> None:
    assert fake.run("smoke", "--minutes", "0") == 3
    assert fake.calls() == []
    assert fake.run("smoke") == 0
    assert "costs: 96 solved rows of smoke" in capsys.readouterr().out
    assert len(fake.calls()) == 3 * 6 * 4  # 3 cells, 6 arms, 4 runs
    assert fake.run("smoke") == 0
    assert fake.calls() == []


def test_a_cost_off_the_reference_fails(fake: Fake, capsys: pytest.CaptureFixture[str]) -> None:
    fake.plan(**{"rep2/bidir_base/C201": -2.5})
    assert fake.run("smoke") == 1
    err = capsys.readouterr().err
    assert "bidir_base C201 ng16 16: -2.5, the reference is -1.5" in err
    assert "C201 ng16 16: bidir_base -2.5, others" in err


def test_arms_that_differ_fail_without_a_reference(
    fake: Fake, capsys: pytest.CaptureFixture[str]
) -> None:
    (fake.bench / "instances" / "rcspp" / "ng16" / "optimal-ng16.csv").write_text(
        "instance,optimal\nC201,\n"
    )
    fake.plan(**{"rep1/mono_vec/C201": -2.5})
    assert fake.run("smoke") == 1
    err = capsys.readouterr().err
    assert "the reference is" not in err
    assert "C201 ng16 16: mono_vec -2.5, others" in err


def test_the_ablation_stops_at_its_hours(fake: Fake, capsys: pytest.CaptureFixture[str]) -> None:
    (fake.out / "hours.csv").write_text(f"job,ended,hours\nroberti-ng8,t,{ma.STOP_HOURS}\n")
    assert fake.run("rcspp-ng16") == 1
    assert "ask first, then give --over" in capsys.readouterr().err
    assert fake.calls() == []
    assert fake.run("smoke") == 0  # not part of it
    assert fake.run("rcspp-ng16", "--over") == 0


def test_refuses_another_commit_than_the_built(
    fake: Fake, capsys: pytest.CaptureFixture[str]
) -> None:
    (fake.out / "commit.txt").write_text("0123\n")
    assert fake.run("smoke") == 1
    assert "the builds are of 0123" in capsys.readouterr().err


# ── The report ──


def test_a_killed_solve_is_a_row_the_report_lists(
    fake: Fake, capsys: pytest.CaptureFixture[str]
) -> None:
    fake.plan(**{"warmup/mono_base/C201": "ERROR(137)"})
    assert fake.run("smoke") == 0
    assert not any(c[0] != "warmup" and c[1] == "mono_base" and "C201" in c for c in fake.calls())
    capsys.readouterr()
    assert fake.run("report") == 0
    out = capsys.readouterr().out
    assert "Memory limit (none): 1 rows\n  mono_base C201 ng16 16" in out
    assert "| rcspp | 16 | 2 | 1 | 2 | 2 | 2 | 2 | 2 |" in out  # solved
    with open(fake.out / "results" / "smoke" / "bgspprc.csv") as f:
        assert len(list(csv.DictReader(f))) == 4 * 6


def row(name: str, seconds: float | None, cost: str = "-1.5") -> Row:
    solved = seconds is not None
    return {
        "instance": name,
        "set": "ng16",
        "ng": "16",
        "cost": cost if solved else "",
        "time_s": str(seconds) if solved else "",
        "peak_kib": "2048",
        "status": "OK" if solved else "TIMEOUT",
        "mode": "para_bidir_vec",
    }


def test_tables_compare_what_both_arms_solve() -> None:
    rows = {n: [row("a", 1.0), row("b", 2.0)] for n in ma.NAMES}
    rows["mono_base"] = [row("a", 4.0), row("b", None)]
    out = ma.tables(rows)
    # mono_base / mono_vec on `a` alone; every other pair on both, at 1.
    assert "| rcspp | 16 | 2 | 4.00 (4.00-4.00; 1) | 1.00 (1.00-1.00; 2) |" in out
    # `b` counts as 120 s for mono_base: 120.01 / 2.01.
    assert "| rcspp | 16 | 2 | 59.7 | 1.0 | 1.0 | 1.0 | 1.0 | 1.0 |" in out


def test_drift_is_over_the_comparisons_par_rows(tmp_path: Path) -> None:
    where = tmp_path / "results" / "pull"
    where.mkdir(parents=True)

    def before(*rows: Row) -> None:
        with open(where / "bgspprc.csv", "w", newline="") as f:
            w = csv.DictWriter(f, fieldnames=list(rows[0]), lineterminator="\n")
            w.writeheader()
            w.writerows(rows)

    # Another mode, a row too short to time and one not solved are left out.
    other = {**row("a", 9.0), "mode": "para_bidir_vec_pull"}
    before(row("a", 1.0), other, row("b", 0.001), row("c", None))
    now = [row("a", 1.5), row("b", 0.002), row("c", 1.0)]
    assert "| rcspp | 16 | 1 | 1.500 | 1.50-1.50 |" in ma.drift(now, tmp_path)
    before(row("a", 1.0, cost="-9"))
    with pytest.raises(rc.JobError, match=r"a ng16 16: -9 there, -1\.5 here"):
        ma.drift(now, tmp_path)
