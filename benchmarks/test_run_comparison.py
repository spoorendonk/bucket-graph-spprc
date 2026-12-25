"""Tests for run_comparison.py: the order of the arms, what a job leaves and picks
up again, the time guard, and the reports, on fake run scripts."""

import csv
import json
import sys
from pathlib import Path

import pytest
import run_comparison as rc
from compute_means import Row

# Stands in for both run scripts: a row per instance in the CSV the driver
# names, replacing the one before, with the status `plan.json` has for
# "REP/ARM/INSTANCE" (else OK). A call goes to calls.txt as "REP ARM NG NAMES".
# With capacity first a solve takes twice as long, and `plan.json`'s `cost`.
FAKE_SCRIPT = """#!{python}
import csv, json, os, sys
from pathlib import Path

here = Path(__file__).parent
args = sys.argv[1:]
ng = args[args.index("--ng") + 1]
files = [Path(a) for a in args[args.index("--timeout") + 2 :]]
bg = Path(__file__).name == "run_benchmarks.sh"
out = Path(os.environ["BGSPPRC_CSV" if bg else "PATHWYSE_CSV"])
plan = json.loads((here / "plan.json").read_text())
with open(here / "calls.txt", "a") as f:
    print(out.parent.name, out.stem, ng, *(p.stem for p in files), file=f)
if plan.get("exit"):
    sys.exit(plan["exit"])
if bg:
    columns = (
        "instance,set,ng,mode,cost,paths,time_s,timestamp,status,solve_s,wall_s,peak_kib"
        ",first_resource"
    )
else:
    columns = (
        "instance,set,ng,algo,parallel,status,cost,time_s,cost_scale,timestamp,wall_s,peak_kib"
        ",setup_solve_s,first_resource"
    )
order = args[args.index("--first-resource") + 1]
capacity = order == "capacity"
assert bg or Path(os.environ["PATHWYSE_CONVERTED_DIR"]).name == f"converted-{{order}}"
rows = list(csv.DictReader(open(out))) if out.exists() else []
for p in files:
    status = plan.get(f"{{out.parent.name}}/{{out.stem}}/{{p.stem}}", "OK")
    ok = status == "OK"
    row = dict.fromkeys(columns.split(","), "")
    row.update(instance=p.stem, set=p.parent.name, ng=ng, status=status, timestamp="t")
    row.update(wall_s="0.5", peak_kib="2048")
    row.update(first_resource=order if p.suffix == ".graph" else "")
    if bg:
        row.update(mode=args[args.index("--mode") + 1])
    else:
        row.update(algo=args[args.index("--algo") + 1], parallel="1", cost_scale="1")
    if ok:
        cost = plan.get("cost", "-1.5") if capacity else "-1.5"
        row.update(cost=cost, time_s="0.5" if capacity else "0.25")
        setup = "0.6" if capacity else "0.3"
        row.update({{"paths": "1", "solve_s": "0.2"}} if bg else {{"setup_solve_s": setup}})
    rows = [r for r in rows if (r["instance"], r["set"], r["ng"]) != (p.stem, p.parent.name, ng)]
    rows.append(row)
out.parent.mkdir(parents=True, exist_ok=True)
with open(out, "w", newline="") as f:
    w = csv.DictWriter(f, fieldnames=columns.split(","), lineterminator="\\n")
    w.writeheader()
    w.writerows(rows)
"""


class Fake:
    """A benchmarks directory with fake run scripts and empty instances, and a
    run directory whose builds are of the commit checked out."""

    def __init__(self, tmp_path: Path) -> None:
        self.bench = tmp_path / "benchmarks"
        self.out = tmp_path / "out"
        self.bench.mkdir()
        self.out.mkdir()
        for name in ("run_benchmarks.sh", "run_pathwyse.sh"):
            (self.bench / name).write_text(FAKE_SCRIPT.format(python=sys.executable))
            (self.bench / name).chmod(0o755)
        real = Path(rc.__file__).parent
        for name in ("compute_means.py", "bgspprc.csv"):
            (self.bench / name).symlink_to(real / name)
        tables = (rc.BUILD_ROWS, rc.SMOKE_ROWS, rc.CAPACITY_ROWS, {("rcspp", "16"): "R101"})
        for (family, ng), names in ((c, n) for t in tables for c, n in t.items()):
            where, suffix = {
                "spprclib": ("spprclib", ".sppcc"),
                "roberti": ("roberti", ".vrp"),
                "rcspp": (f"rcspp/ng{ng}", ".graph"),
            }[family]
            (self.bench / "instances" / where).mkdir(parents=True, exist_ok=True)
            for n in names.split():
                (self.bench / "instances" / where / f"{n}{suffix}").touch()
        (self.out / "commit.txt").write_text(rc.head() + "\n")
        self.plan()

    def plan(self, **statuses: str | int) -> None:
        (self.bench / "plan.json").write_text(json.dumps(statuses))

    def calls(self) -> list[list[str]]:
        """The calls made since the last time this was asked."""
        path = self.bench / "calls.txt"
        lines = path.read_text().splitlines() if path.exists() else []
        path.unlink(missing_ok=True)
        return [line.split() for line in lines]

    def run(self, job: str, *options: str) -> int:
        return rc.main([job, "--out", str(self.out), "--memory", "none", *options])


@pytest.fixture
def fake(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> Fake:
    f = Fake(tmp_path)
    monkeypatch.setattr(rc, "BENCH", f.bench)
    monkeypatch.setattr(rc, "INSTANCES", f.bench / "instances")
    monkeypatch.setattr(rc, "check_pinning", lambda cpus: None)
    monkeypatch.setattr(rc, "wait_for_idle", lambda max_busy: None)
    return f


# ── What runs, in which order ──


def test_each_arm_leads_one_run() -> None:
    orders = [[a.name for a in rc.order(rc.FOUR, i)] for i in range(len(rc.REPS))]
    assert orders[0] == ["par", "t2", "PWDefault", "PWBucket"]
    assert orders[1] == ["t2", "PWDefault", "PWBucket", "par"]
    assert len({o[0] for o in orders}) == 4


def test_builds_shift_within_their_solver() -> None:
    orders = [[a.name for a in rc.order(rc.BUILDS, i)] for i in range(len(rc.REPS))]
    assert all(sorted(o) == sorted(orders[0]) for o in orders)
    for algo in ("PWDefault", "PWBucket"):
        # A solver's builds stay together, and each comes first in some run.
        firsts = set()
        for o in orders:
            at = [i for i, name in enumerate(o) if name.startswith(algo)]
            assert at == list(range(at[0], at[0] + 3))
            firsts.add(o[at[0]])
        assert len(firsts) == 3


def test_calls_hold_five_solves_of_one_ng() -> None:
    solves = [(Path(f"spprclib/{i}.sppcc"), "8" if i % 2 else "24") for i in range(13)]
    groups = rc.calls(solves)
    assert [len(g) for g in groups] == [5, 2, 5, 1]
    assert all(len({ng for _, ng in g}) == 1 for g in groups)
    assert sorted(s for g in groups for s in g) == sorted(solves)


def test_spread_balances_the_published_times(monkeypatch: pytest.MonkeyPatch) -> None:
    times = {"a": 90.0, "b": 50.0, "c": 40.0, "d": 10.0}
    monkeypatch.setattr(
        rc, "published_times", lambda: {(n, "roberti", "24"): t for n, t in times.items()}
    )
    solves = [(Path(f"roberti/{n}.vrp"), "24") for n in "dcba"]
    parts = [[s[0].stem for s in part] for part in rc.spread(solves, 2)]
    # 90 s and 100 s, each in the order given; a row without a time goes anywhere.
    assert parts == [["d", "a"], ["c", "b"]]
    assert sum(map(len, rc.spread([*solves, (Path("roberti/new.vrp"), "24")], 2))) == 5


def test_published_times_count_every_run_with_its_setup(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    (tmp_path / "bgspprc.csv").write_text(
        "instance,set,ng,cost,time_s\nP,roberti,24,-1,1.0\nQ,roberti,24,,\n"
    )
    (tmp_path / "pathwyse.csv").write_text(
        "instance,set,ng,cost,time_s,setup_solve_s\nP,roberti,24,-1,2.0,2.5\nQ,roberti,24,-1,3.0,\n"
    )
    monkeypatch.setattr(rc, "PW11_DIR", tmp_path)
    # Four runs of each solved row, one of a timeout; without `setup_solve_s`, `time_s`.
    assert rc.published_times() == {
        ("P", "roberti", "24"): 4 * 1.0 + 4 * 2.5,
        ("Q", "roberti", "24"): 120.0 + 4 * 3.0,
    }


def test_the_fixed_rows_are_48() -> None:
    assert [len(names.split()) for names in rc.BUILD_ROWS.values()] == [8] * 6


def test_jobs_in_the_order_to_run_them(fake: Fake, capsys: pytest.CaptureFixture[str]) -> None:
    assert fake.run("status") == 0
    lines = [line.split() for line in capsys.readouterr().out.splitlines()]
    assert [line[0] for line in lines] == [
        "build",
        "checks",
        "patch",
        "builds-1",
        "builds-2",
        "spprclib-ng8",
        "spprclib-ng24-1",
        "spprclib-ng24-2",
        "roberti-ng8",
        "roberti-ng24-1",
        "roberti-ng24-2",
        "roberti-ng24-3",
        "rcspp-ng8",
        "rcspp-ng24-1",
        "rcspp-ng24-2",
        "rcspp-ng24-3",
        "rcspp-ng16",
        "rcspp-capacity",
        "rcspp-theta",
        "rcspp-ng4",
        "smoke",
    ]
    # 11 rows, 4 arms, 4 runs.
    assert lines[-1][1] == str(11 * 4 * 4)
    # 24 rows, 3 arms, 4 runs.
    assert next(n for job, n, *_ in lines if job == "rcspp-capacity") == str(24 * 3 * 4)


# ── A job, stopped and picked up ──


def test_a_job_runs_once(fake: Fake) -> None:
    assert fake.run("smoke") == 0
    calls = fake.calls()
    assert [c[:2] for c in calls[:4]] == [
        ["warmup", a] for a in ("par", "t2", "PWDefault", "PWBucket")
    ]
    assert sum(len(c) - 3 for c in calls) == 11 * 4 * 4
    assert fake.run("smoke") == 0
    assert fake.calls() == []


def test_the_time_guard_leaves_a_continuation(fake: Fake) -> None:
    assert fake.run("smoke", "--minutes", "0") == 3
    assert fake.calls() == []
    assert fake.run("smoke") == 0


def test_a_warmup_failure_is_not_repeated(fake: Fake, capsys: pytest.CaptureFixture[str]) -> None:
    fake.plan(**{"warmup/PWBucket/R202": "TIMEOUT", "rep2/t2/C201": "TIMEOUT"})
    assert fake.run("smoke") == 0
    runs = [(c[0], c[1]) for c in fake.calls() if "R202" in c]
    assert [r for r in runs if r[1] == "PWBucket"] == [("warmup", "PWBucket")]
    assert len(runs) == 1 + 3 * 4
    assert fake.run("report") == 0
    with open(fake.out / "results" / "smoke" / "pathwyse.csv") as f:
        status = {(r["instance"], r["algo"]): r["status"] for r in csv.DictReader(f)}
    assert status["R202", "PWBucket"] == "TIMEOUT"
    assert status["R202", "PWDefault"] == "OK"
    # One repetition of three that did not finish leaves the row solved.
    with open(fake.out / "results" / "smoke" / "bgspprc.csv") as f:
        assert {r["status"] for r in csv.DictReader(f)} == {"OK"}
    assert "patch: " in capsys.readouterr().out  # what is left is named


def test_a_script_failure_stops_the_job_and_is_run_again(
    fake: Fake, capsys: pytest.CaptureFixture[str]
) -> None:
    fake.plan(**{"rep1/t2/R202": "ERROR(143)"})
    assert fake.run("smoke") == 1
    assert "rep1 t2 ng8 has no result: R202 ERROR(143)" in capsys.readouterr().err
    assert fake.calls()[-1][:2] == ["rep1", "t2"]
    fake.plan()
    assert fake.run("smoke") == 0
    # Only the row that failed, then the rest.
    assert fake.calls()[0] == ["rep1", "t2", "8", "R202"]


def test_a_call_that_fails_stops_the_job(fake: Fake, capsys: pytest.CaptureFixture[str]) -> None:
    fake.plan(exit=7)
    assert fake.run("smoke") == 1
    assert "a call exited with 7" in capsys.readouterr().err
    assert len(fake.calls()) == 1


def test_refuses_another_commit_than_the_built(
    fake: Fake, capsys: pytest.CaptureFixture[str]
) -> None:
    (fake.out / "commit.txt").write_text("0123\n")
    assert fake.run("smoke") == 1
    assert "the builds are of 0123" in capsys.readouterr().err
    (fake.out / "commit.txt").unlink()
    assert fake.run("smoke") == 1
    assert fake.calls() == []


def test_the_comparison_stops_at_8_hours(fake: Fake, capsys: pytest.CaptureFixture[str]) -> None:
    (fake.out / "hours.csv").write_text(
        "job,ended,hours\nspprclib-ng8,t,5.0\nroberti-ng8,t,3.1\nbuilds-1,t,1.0\n"
    )
    assert fake.run("rcspp-ng8") == 1
    assert "has taken 8.1 h" in capsys.readouterr().err
    assert fake.calls() == []
    assert fake.run("smoke") == 0  # not part of it
    assert fake.run("rcspp-ng8", "--over-8h") == 0


def test_a_job_under_way_stops_at_8_hours(fake: Fake, monkeypatch: pytest.MonkeyPatch) -> None:
    # 3.6 s before the stop, on a clock that a call moves by 2 s.
    (fake.out / "hours.csv").write_text("job,ended,hours\nspprclib-ng8,t,7.999\n")
    now = [0.0]
    monkeypatch.setattr("time.monotonic", lambda: now[0])
    call = rc.Run.call

    def slow_call(run: rc.Run, job: str, command: list[str]) -> None:
        call(run, job, command)
        now[0] += 2

    monkeypatch.setattr(rc.Run, "call", slow_call)
    assert fake.run("rcspp-ng8") == 3
    assert len(fake.calls()) == 2
    assert fake.run("rcspp-ng8") == 1  # its hours are counted now
    assert fake.run("rcspp-ng8", "--over-8h") == 0


def test_capacity_first_is_reported_apart(fake: Fake, capsys: pytest.CaptureFixture[str]) -> None:
    (fake.out / "hours.csv").write_text("job,ended,hours\nspprclib-ng8,t,8.1\n")
    fake.plan(**{"warmup/t2/R101": "TIMEOUT"})
    assert fake.run("rcspp-capacity") == 0  # not part of the 8 h
    assert {c[1] for c in fake.calls()} == {"t2", "PWDefault", "PWBucket"}
    assert fake.run("report") == 0
    assert "Capacity first" not in capsys.readouterr().out  # nothing to set it against
    fake.plan()
    for job in rc.MAIN_PARTS:
        name = "-ng".join(job)
        parts = rc.MAIN_PARTS[job]
        for part in [name] if parts == 1 else [f"{name}-{i + 1}" for i in range(parts)]:
            assert fake.run(part, "--over-8h") == 0
    capsys.readouterr()
    assert fake.run("report") == 0
    out = capsys.readouterr().out
    table = out[out.index("Capacity first on rcspp") :]
    rows = [line for line in table.splitlines() if line.startswith("| ng")]
    assert len(rows) == 24 * 3
    assert "| ng8 | C101 | t2 | 0.25 | 0.5 | 2.00 |" in rows
    assert "| ng24 | RC204 | PWBucket | 0.3 | 0.6 | 2.00 |" in rows
    assert "| ng8 | R101 | t2 | 0.25 | TIMEOUT | 480.00 |" in rows
    assert "| all | geometric mean | PWDefault | | | 2.00 |" in table
    assert "Costs: t2 equal in both orders on 22 of 22 rows both solve" in table
    for experiment, order in (("main", "time"), ("capacity", "capacity")):
        with open(fake.out / "results" / experiment / "pathwyse.csv") as f:
            assert {r["first_resource"] for r in csv.DictReader(f)} - {""} == {order}


# ── The machine ──


def test_cpu_list() -> None:
    assert rc.cpu_list("0-2,8\n") == {0, 1, 2, 8}
    assert rc.cpu_list("4,5") == {4, 5}


def test_pinning_takes_two_cores(tmp_path: Path) -> None:
    for cpu, siblings in {2: "2-3", 3: "2-3", 4: "4-5", 5: "4-5"}.items():
        (tmp_path / f"cpu{cpu}").mkdir()
        (tmp_path / f"cpu{cpu}" / "thread_siblings_list").write_text(siblings + "\n")
    topology = str(tmp_path / "cpu{}")
    rc.check_pinning("2,4", topology)
    with pytest.raises(rc.JobError, match="one core"):
        rc.check_pinning("4,5", topology)
    with pytest.raises(rc.JobError, match="two CPUs"):
        rc.check_pinning("2-4", topology)


# ── Reports ──


def _rows(*times: float | None, cost: str = "-1.0") -> list[Row]:
    return [
        {
            "instance": f"i{i}",
            "set": "spprclib",
            "ng": "8",
            "cost": "" if t is None else cost,
            "time_s": "" if t is None else str(t),
        }
        for i, t in enumerate(times)
    ]


def _builds(patched: float) -> dict[str, list[Row]]:
    rows = {"bg-bench": _rows(1.0, 0.001, 4.0), "bg-plain": _rows(1.5, 0.9, None)}
    for algo in ("PWDefault", "PWBucket"):
        rows[f"{algo}-flags"] = _rows(1.0, 1.0)
        rows[f"{algo}-patched"] = _rows(patched, patched)
        rows[f"{algo}-released"] = _rows(2.0, 2.0)
    return rows


def test_builds_report() -> None:
    table, ok = rc.builds_report(_builds(1.015))
    assert ok
    # Two rows solved by both, one of them too short for the mean.
    assert "| bgspprc plain / bench | all | 2 | 1 | 1.500 | 1.50-1.50 |" in table
    assert "| PWBucket released / flags | spprclib ng8 | 2 | 2 | 2.000 | 2.00-2.00 |" in table


@pytest.mark.parametrize("patched", [0.97, 1.03])
def test_a_patch_that_moves_the_time_fails(patched: float) -> None:
    assert not rc.builds_report(_builds(patched))[1]


def test_cost_differences() -> None:
    rows = {"a": _rows(1.0, 1.0, None), "b": _rows(1.0, 1.0, 1.0)}
    assert rc.cost_differences(rows, "a", "b") == (2, [])
    rows["b"][1]["cost"] = "-1.002"
    n, bad = rc.cost_differences(rows, "a", "b")
    assert n == 2
    assert bad == ["i1 spprclib ng8: -1.0 and -1.002"]


def test_capacity_report_names_other_costs_and_orders() -> None:
    def rows(order: str, cost: str) -> dict[str, list[Row]]:
        return {"t2": [{**r, "set": "ng8", "first_resource": order} for r in _rows(1.0, cost=cost)]}

    table, ok = rc.capacity_report(rows("time", "-1.0"), rows("capacity", "-1.002"))
    assert not ok and "  i0 ng8 ng8: -1.0 and -1.002" in table
    with pytest.raises(rc.JobError, match="not a row of each resource order"):
        rc.capacity_report(rows("time", "-1.0"), rows("time", "-1.0"))


@pytest.mark.parametrize(
    ("cost", "paths", "optimal", "match"),
    [
        ("-1.000", "3", -1.0, True),
        ("-1.002", "3", -1.0, False),
        # bgspprc's row of no path, against the cheapest path's cost (rcspp-dataset#6).
        ("0.000", "0", 0.0, True),
        ("0.000", "0", 0.005, True),
        ("0.000", "0", -1.0, False),
        ("0.000", "0", float("-0.000"), True),
        # PathWyse's rows have no paths column, and report the cheapest path.
        ("0.005", None, 0.005, True),
        ("0.000", None, 0.005, False),
    ],
)
def test_matches_reference(cost: str, paths: str | None, optimal: float, match: bool) -> None:
    row: Row = {"cost": cost} if paths is None else {"cost": cost, "paths": paths}
    assert rc.matches_reference(row, optimal) is match
