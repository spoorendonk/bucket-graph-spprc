"""Tests for run_prize_collecting.py: what each solver's output counts as, which
solves are due, and the whole job list on stand-in solvers."""

import csv
import json
import re
import sys
from collections.abc import Callable
from pathlib import Path

import compute_means as cm
import pytest
import run_comparison as rc
import run_prize_collecting as rpc
from pathwyse_to_sppg import parse_pathwyse, to_sppg, write_sppg

FIXTURE = rc.REPO / "tests" / "fixtures" / "pathwyse" / "synthetic-pc-8"
TOUR = "0 2 3 4 5 8"  # the fixture's elementary optimum, which costs -3776
OPTIMUM = -3776
INSTANCE = to_sppg(parse_pathwyse(FIXTURE.read_text(), "x"))

# bgspprc-solve's output on a prize-collecting instance, some columns left out.
BGSPPRC = """\
bgspprc 0.3.0 (v0.2.0-343-gd486378) [ng set: 2 words]
name,type,n_verts,cost,n_paths,ms,n_buckets,solve_ms,ng_rounds,ng_entries_added,ng_status
{name},sppg,51,{cost:.3f},1,87.9,5100,79.225,2,1,{ng_status}
"""
# A capped solve exits 0 and may say `elementary` of the path it has.
CAPPED = (
    "x.sppg: warning: the label cap cut the solve: the result is not exact"
    " (--max-scc-labels sets the cap)\n"
)
MEMORY_CAP = (
    "x.sppg: warning: the memory limit stopped the solve: the result is not exact"
    " (--max-label-mib sets the cap)\n"
)
CYCLE = (
    "x.sppg: warning: --dynamic-ng stopped (time-limit) with a cycle on the best path:"
    " its cost is a lower bound on the elementary optimum\n"
)

# PathWyse 1.1.0's, with the timer patch.
PATHWYSE = """\
[ PathWyse ver. 1.1]
--------------------------------------------
Warning: Duplicating depot node. Destination is now: 8
[ Optimization ]
  Active algorithms               : 1
  Problem Status                  : Feasible
  PWBucket Status                 : {ended}
  PWBucket Time                   : 0.032705
--------------------------------------------
  Setup and solve time            : 0.032750
[ Solution ]
  Solution Status                 : {solution}
  Obj                             : {cost:.6f}
  Tour Length                     : 6
  Tour                            : {tour} \n\
  Consumption                     : 24 26 8 1016 \n\
--------------------------------------------
"""


def bgspprc_out(ng_status: str = "elementary", after: str = "") -> str:
    return BGSPPRC.format(name="x", cost=OPTIMUM, ng_status=ng_status) + after


def pathwyse_out(
    solution: str = "Optimal",
    ended: str = "Optimization complete",
    cost: float = OPTIMUM,
    tour: str = TOUR,
) -> str:
    return PATHWYSE.format(solution=solution, ended=ended, cost=cost, tour=tour)


# ── What a solver's output says ──


def test_a_bgspprc_proof_has_its_cost_times_and_rounds() -> None:
    assert rpc.read_bgspprc(0, bgspprc_out()) == {
        "status": "OK",
        "cost": "-3776.000",
        "time_s": "0.087900",
        "solve_s": "0.079225",
        "rounds": "2",
    }


@pytest.mark.parametrize(
    ("code", "out", "status"),
    [
        (0, bgspprc_out(after=CAPPED), "CAPPED"),
        (0, bgspprc_out(after=MEMORY_CAP), "CAPPED"),
        (0, bgspprc_out("time-limit", CAPPED), "CAPPED"),
        (0, bgspprc_out("time-limit", CYCLE), "CYCLIC"),
        (0, bgspprc_out("no-path"), "NO_PATH"),
        (124, "", "TIMEOUT"),
        (124, bgspprc_out(), "TIMEOUT"),
        (137, "", "MEMORY"),
        (139, "", "ERROR(139)"),
        (0, "", "UNPARSED"),
        (0, "name,cost\n", "UNPARSED"),
        (0, "name,cost\nx,-1\n", "UNPARSED"),
    ],
)
def test_a_bgspprc_run_without_a_proof_has_no_cost(code: int, out: str, status: str) -> None:
    row = rpc.read_bgspprc(code, out)
    assert row["status"] == status
    assert not {"cost", "time_s", "solve_s"} & row.keys()


def test_a_pathwyse_proof_has_its_cost_times_and_tour() -> None:
    assert rpc.read_pathwyse(0, pathwyse_out(), INSTANCE) == {
        "status": "OK",
        "cost": "-3776.000",
        "time_s": "0.032750",
        "solve_s": "0.032705",
        "tour": TOUR,
    }


@pytest.mark.parametrize(
    ("code", "out", "status"),
    [
        # Its own time limit, exit 0: a cyclic tour, whose cost is a bound.
        (0, pathwyse_out("Super optimal", "Timelimit reached", -9999, "0 2 3 2 3 8"), "BOUND"),
        (0, pathwyse_out("Super optimal"), "BOUND"),
        (0, pathwyse_out(ended="Timelimit reached"), "NO_PATH"),
        (0, pathwyse_out("Infeasible"), "NO_PATH"),
        (124, "", "TIMEOUT"),
        (137, "", "MEMORY"),
        (136, "", "ERROR(136)"),
        (0, "", "UNPARSED"),
        # Without the timer patch.
        (0, pathwyse_out().replace("Setup and solve", "Some"), "UNPARSED"),
    ],
)
def test_a_pathwyse_run_without_a_proof_has_no_cost(code: int, out: str, status: str) -> None:
    row = rpc.read_pathwyse(code, out, INSTANCE)
    assert row == {"status": status}


@pytest.mark.parametrize(
    ("cost", "tour", "said"),
    [(-3777, TOUR, "costs -3776, not"), (OPTIMUM, "0 2 3 2 8", "0 2 3 2 8")],
)
def test_an_optimal_tour_that_does_not_reprice_stops_the_job(
    cost: float, tour: str, said: str
) -> None:
    with pytest.raises(rc.JobError, match=said):
        rpc.read_pathwyse(0, pathwyse_out(cost=cost, tour=tour), INSTANCE)


def test_what_is_no_result() -> None:
    for status in ("OK", "TIMEOUT", "MEMORY", "CAPPED", "CYCLIC", "BOUND", "ERROR(136)"):
        assert not rpc.no_result(status)
    # A missing binary, bad arguments, an interrupt.
    for status in ("UNPARSED", "ERROR(127)", "ERROR(1)", "ERROR(130)", "ERROR(143)"):
        assert rpc.no_result(status)


def test_settings_change_only_their_keys() -> None:
    record = "".join(f"{k} = record\n" for k in rpc.SETTINGS) + "\n# x\nalgo_active   = 1,0,0\n"
    lines = rpc.settings(record).splitlines()
    assert lines == [
        *(f"{k} = {v}" for k, v in rpc.SETTINGS.items()),
        "",
        "# x",
        "algo_active   = 1,0,0",
    ]
    with pytest.raises(rc.JobError, match=r"no output/write"):
        rpc.settings(record.replace("output/write", "output/other"))


# ── The job list ──

# Both stand-ins take their run's outcome from plan.json, {"ARM NAME": [exit
# code, output]} with a proof by default, and write a line to calls.txt.
FAKE = """#!{python}
import json, sys
from pathlib import Path

root = Path({root!r})
name = Path(sys.argv[-1]).name.removesuffix(".sppg")
arm = {arm}
settings = Path("pathwyse.set")
with open(root / "calls.txt", "a") as f:
    print(arm, name, settings.read_text().count("bucket_node") if settings.exists() else "", file=f)
code, out = json.loads((root / "plan.json").read_text()).get(f"{{arm}} {{name}}", (0, {proof!r}))
print(out, end="")
sys.exit(code)
"""
SMALL, HARD, OTHER = (
    rpc.EASY,
    f"{rpc.SMOKE_BASE}-n50-c40-nl18-tw0",
    "Loggi-n501-k24.vrp-n50-c25-nl8-tw0",
)
ARMS = tuple(a.name for a in rpc.ARMS)


class Fake:
    """Three instances of the family's names, all the fixture, and a run
    directory built at the commit checked out."""

    def __init__(self, tmp_path: Path) -> None:
        self.root = tmp_path
        self.out = tmp_path / "out"
        self.instances = tmp_path / "instances"
        data = self.instances / rpc.FAMILY
        for where in ("pathwyse", "sppg"):
            (data / where).mkdir(parents=True)
        text = FIXTURE.read_text()
        for name in (SMALL, HARD, OTHER):
            (data / "pathwyse" / name).write_text(text)
            sppg = write_sppg(to_sppg(parse_pathwyse(text, name), "binding"))
            (data / "sppg" / f"{name}.sppg").write_text(sppg)
        (data / ".record").write_text(f"{rpc.STAMP}\n")
        self.data = data
        self.record(SMALL, HARD, OTHER)
        lines = [*(f"{k} = record" for k in rpc.SETTINGS), "verbosity = 2"]
        (data / "pathwyse.set").write_text("\n".join(lines) + "\n")
        self.plan({})
        builds = self.out / "builds"
        self.executable(
            builds / "bench" / "bgspprc-solve",
            FAKE.format(
                python=sys.executable,
                root=str(tmp_path),
                arm='"t2" if "--threads" in sys.argv else "par"',
                proof=bgspprc_out(),
            ),
        )
        self.executable(
            builds / rpc.PWBUCKET.build / "bin" / "pathwyse",
            FAKE.format(
                python=sys.executable, root=str(tmp_path), arm='"PWBucket"', proof=pathwyse_out()
            ),
        )
        # macOS has neither; what they do is not under test.
        self.path = tmp_path / "path"
        self.executable(self.path / "taskset", '#!/bin/sh\nshift 2\nexec "$@"\n')
        self.executable(self.path / "timeout", '#!/bin/sh\nshift\nexec "$@"\n')
        for name in ("bgspprc", "pathwyse"):
            (self.out / f"{name}.build.txt").write_text("benchmark flags: yes\n")
        (self.out / "commit.txt").write_text(rc.head() + "\n")

    def executable(self, path: Path, text: str) -> None:
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(text)
        path.chmod(0o755)

    def record(self, *names: str) -> None:
        rows = [f"{n},OptimizationComplete,Optimal,{OPTIMUM},{TOUR}" for n in names]
        head = "instance,PWBucket_status,solution_status,objective,tour"
        (self.data / "PC_results.csv").write_text("\n".join([head, *rows]) + "\n")

    def plan(self, outcomes: dict[str, tuple[int, str]]) -> None:
        (self.root / "plan.json").write_text(json.dumps(outcomes))

    def calls(self) -> list[tuple[str, str]]:
        """(arm, instance) of each solve since the last call."""
        path = self.root / "calls.txt"
        lines = path.read_text().splitlines() if path.exists() else []
        path.unlink(missing_ok=True)
        for line in lines:  # PathWyse reads the changed settings
            assert line.split()[2:] == (["1"] if line.startswith("PWBucket") else [])
        return [(line.split()[0], line.split()[1]) for line in lines]

    def run(self, job: str, *options: str) -> int:
        common = ["--out", str(self.out), "--instances", str(self.instances), "--memory", "none"]
        return rpc.main([job, *common, *options])

    def rows(self, *where: str) -> dict[str, cm.Row]:
        with open(self.out.joinpath(*where), newline="") as f:
            return {r["instance"]: r for r in csv.DictReader(f)}


@pytest.fixture
def fake(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> Fake:
    f = Fake(tmp_path)
    monkeypatch.setenv("PATH", str(f.path), prepend=":")
    monkeypatch.setattr(rc, "wait_for_idle", lambda max_busy: None)
    monkeypatch.setattr(rc, "check_memory", lambda: "stubbed")
    monkeypatch.setattr(rc, "check_pinning", lambda cpus: None)
    monkeypatch.setattr(cm, "PC_INSTANCES", 3)
    return f


def test_the_whole_job_list(fake: Fake, capsys: pytest.CaptureFixture[str]) -> None:
    timeout = (124, "")
    fake.plan({f"PWBucket {HARD}": timeout, f"t2 {HARD}": (0, bgspprc_out(after=CAPPED))})
    assert fake.run("warmup") == 1  # before the checks
    assert "run the job `checks` first" in capsys.readouterr().err
    assert fake.run("checks") == 0
    assert fake.calls() == [(a, SMALL) for a in ARMS]
    assert fake.run("main") == 1  # before the warm-up
    assert "warmup has 9 solves left" in capsys.readouterr().err

    assert fake.run("warmup") == 0
    assert len(fake.calls()) == 9
    assert fake.run("main") == 0
    calls = fake.calls()
    # Three repetitions of a proven row, one more run of the others.
    assert {c: calls.count(c) for c in calls} == {
        (a, n): 1 if n == HARD and a != "par" else 3 for a in ARMS for n in (SMALL, HARD, OTHER)
    }
    # The arms take turns at going first.
    assert [c[0] for c in calls[:3]] != [c[0] for c in calls[-3:]]

    # The long pass has the two arms' unproven rows; PathWyse proves its one.
    fake.plan({f"t2 {HARD}": timeout})
    capsys.readouterr()
    assert fake.run("status") == 0
    assert "long     2 solves left" in capsys.readouterr().out
    assert fake.run("long") == 0
    assert sorted(fake.calls()) == [("PWBucket", HARD), ("t2", HARD)]
    capsys.readouterr()
    assert fake.run("report") == 0
    out = capsys.readouterr().out
    assert "3 instances proven, 3 at the known optimum" in out
    main_rows = fake.rows("results", "main", "PWBucket.csv")
    assert main_rows[HARD]["status"] == "TIMEOUT" and not main_rows[HARD]["cost"]
    assert main_rows[SMALL]["cost"] == "-3776.000" and main_rows[SMALL]["tour"] == TOUR
    assert main_rows[SMALL]["limit_s"] == "120" and main_rows[SMALL]["wall_s"]
    assert fake.rows("results", "main", "t2.csv")[HARD]["status"] == "CAPPED"
    assert fake.rows("results", "main", "t2.csv")[SMALL]["rounds"] == "2"
    long_rows = fake.rows("results", "long", "PWBucket.csv")
    assert long_rows[HARD]["status"] == "OK" and long_rows[HARD]["limit_s"] == "600"


def test_the_smoke_takes_one_base_and_its_own_report(
    fake: Fake, capsys: pytest.CaptureFixture[str]
) -> None:
    assert fake.run("report", "--smoke") == 1
    assert "smoke has 6 solves left" in capsys.readouterr().err
    assert fake.run("smoke") == 0  # without the checks
    assert sorted(set(fake.calls())) == sorted((a, n) for a in ARMS for n in (SMALL, HARD))
    assert fake.run("report", "--smoke") == 0
    assert "2 instances proven" in capsys.readouterr().out
    assert not (fake.out / "results").exists()


def test_a_stopped_job_goes_on_where_it_was(fake: Fake, capsys: pytest.CaptureFixture[str]) -> None:
    assert fake.run("smoke", "--minutes", "0") == 3
    assert "6 solves left" in capsys.readouterr().out
    # An interrupt is no row: the job stops there, and the next one goes on.
    fake.plan({f"par {HARD}": (143, "")})
    assert fake.run("smoke") == 1
    assert "ERROR(143) is no result" in capsys.readouterr().err
    done = fake.calls()
    fake.plan({})
    assert fake.run("smoke") == 0
    assert len(fake.calls()) == 6 - len(done) + 1
    assert fake.run("smoke") == 0
    assert fake.calls() == []


def test_the_main_pass_stops_at_8_hours(fake: Fake, capsys: pytest.CaptureFixture[str]) -> None:
    assert fake.run("checks") == 0
    with open(fake.out / "hours.csv", "a") as f:
        f.write("warmup,t,5.0\nlong,t,9.0\nmain,t,3.0\n")
    assert fake.run("warmup") == 1
    assert "its stop is at 8 h" in capsys.readouterr().err
    assert fake.run("warmup", "--over-8h") == 0


def test_a_report_with_another_cost_fails(fake: Fake, capsys: pytest.CaptureFixture[str]) -> None:
    text = (fake.data / "PC_results.csv").read_text()
    (fake.data / "PC_results.csv").write_text(text.replace(f"{OPTIMUM}", "-3777", 1))
    assert fake.run("checks") == 1
    assert "the optimum is -3777" in capsys.readouterr().err
    assert fake.run("smoke") == 0
    assert fake.run("report", "--smoke") == 1
    assert "1 DIFFER" in capsys.readouterr().out


@pytest.mark.parametrize(
    ("spoil", "said"),
    [
        (lambda f: (f.data / ".record").write_text("22097942 main=cap\n"), "main=binding"),
        (lambda f: (f.data / "sppg" / f"{OTHER}.sppg").unlink(), "2 instances, not 3"),
        (lambda f: (f.data / "sppg" / f"{OTHER}.sppg").write_text("p\n"), "fetch again"),
        (lambda f: f.plan({f"par {SMALL}": (124, "")}), "par .*: TIMEOUT"),
        (
            lambda f: (f.out / "pathwyse.build.txt").write_text("benchmark flags: no\n"),
            "pathwyse's build record",
        ),
        (lambda f: (f.out / "commit.txt").write_text("0123\n"), "the builds are of 0123"),
    ],
)
def test_checks_refuse(
    fake: Fake,
    capsys: pytest.CaptureFixture[str],
    spoil: Callable[[Fake], object],
    said: str,
) -> None:
    spoil(fake)
    assert fake.run("checks") == 1
    assert re.search(said, capsys.readouterr().err)
    assert not (fake.out / "checks.txt").exists()
